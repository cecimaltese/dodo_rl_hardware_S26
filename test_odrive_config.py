"""
test_odrive_config.py — tools/odrive_config.py's logic, without a bus: which settings a clone
writes, which it keeps, the duplicate-node refusal, and that the key names match the real
drives (setup/odrive_config/: the ankles, backed up from the robot 2026-11-13, fw 0.6.11).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))
import odrive_config as oc          # noqa: E402

import fleet_config                 # noqa: E402

KNEE = {
    oc.NODE_KEY: 7,
    "axis0.config.motor.current_soft_max": 10.0,
    "axis0.commutation_mapper.config.use_index_gpio": False,
    "axis0.config.motor.phase_resistance": 0.166,
    "axis0.config.motor.direction": 1.0,
    "axis0.controller.config.vel_limit": 100.0,
    "axis0.config.commutation_encoder_bandwidth": math.nan,
    "spi_encoder0.config.biss_c_bits": 18,           # 0.6.11 only
}
NEW = {
    oc.NODE_KEY: 7,
    "axis0.config.motor.current_soft_max": 3.0,
    "axis0.commutation_mapper.config.use_index_gpio": True,
    "axis0.config.motor.phase_resistance": 0.196,
    "axis0.config.motor.direction": -1.0,
    "axis0.controller.config.vel_limit": 100.0000001,  # equal as float32
    "axis0.config.commutation_encoder_bandwidth": math.nan,
    "config.led_brightness": 255,                    # 0.6.12 only
}


def test_clone_writes_the_differing_settings_and_the_node_id_last():
    plan = oc.plan_clone(KNEE, NEW, node_id=3)
    assert plan["writes"] == {"axis0.config.motor.current_soft_max": 10.0,
                              "axis0.commutation_mapper.config.use_index_gpio": False,
                              oc.NODE_KEY: 3}
    assert list(plan["writes"])[-1] == oc.NODE_KEY   # it takes effect at once


def test_clone_keeps_the_targets_own_calibration():
    plan = oc.plan_clone(KNEE, NEW, node_id=3)
    assert plan["kept"] == {"axis0.config.motor.phase_resistance": (0.196, 0.166),
                            "axis0.config.motor.direction": (-1.0, 1.0)}
    assert not set(plan["writes"]) & set(oc.CALIBRATION_KEYS)


def test_clone_skips_settings_the_target_firmware_lacks():
    plan = oc.plan_clone(KNEE, NEW, node_id=3)
    assert plan["missing"] == ["spi_encoder0.config.biss_c_bits"]
    assert "config.led_brightness" not in plan["writes"]


def test_clone_onto_an_identical_drive_only_moves_the_node_id():
    assert oc.plan_clone(KNEE, dict(KNEE), node_id=3)["writes"] == {oc.NODE_KEY: 3}
    assert oc.plan_clone(KNEE, dict(KNEE), node_id=7)["writes"] == {}


def test_same_is_float32_and_nan_aware():
    assert oc.same(math.nan, math.nan)
    assert oc.same(0.02, 0.019999999552965164)
    assert oc.same(10, 10.0)
    assert not oc.same(True, False) and not oc.same(1.0, -1.0)


def test_a_node_id_another_drive_has_is_refused():
    drives = {"NEW": 7, "KNEE_R": 7, "ANKLE": 4}
    assert oc.node_owner(drives, 7, except_serial="NEW") == "KNEE_R"
    assert oc.node_owner(drives, 3, except_serial="NEW") is None
    assert oc.node_owner({"NEW": 3}, 3, except_serial="NEW") is None   # already its own


BACKUPS = sorted(oc.CONFIG_DIR.glob("*.json"))


@pytest.mark.skipif(not BACKUPS, reason="no fleet backups in setup/odrive_config/")
@pytest.mark.parametrize("path", BACKUPS, ids=lambda p: p.stem)
def test_the_key_names_match_the_real_drives(path):
    d = json.loads(path.read_text())
    cfg = d["config"]
    for k in (oc.NODE_KEY, *oc.CALIBRATION_KEYS, *oc.SPOT_CHECK):
        assert k in cfg, k
    assert cfg[oc.NODE_KEY] == d["node_id"]
    assert path.stem.startswith(oc.joint_of(d["node_id"]))
    assert d["node_id"] in {c.node_id for c in fleet_config.OD_JOINTS}


ANKLES = [p for p in BACKUPS if p.stem.startswith("foot_")]


@pytest.mark.skipif(not ANKLES, reason="no ankle backups in setup/odrive_config/")
def test_the_ankle_settings_that_matter():
    """What the 2026-11-13 ankle backups say, which the service and the docs rely on: CAN
    Simple at 1 Mbit, no encoder index, vel_limit 100 (no velocity cap that binds), and
    the current limits (4.9 Nm at a knee / 5.5 Nm at an ankle; HANDOFF 2026-11-13). The
    right knee differed until 2026-11-26 (3 A, vel_limit 18; it keeps its index search):
    HANDOFF log 2026-11-26 (f)."""
    for path in ANKLES:
        cfg = json.loads(path.read_text())["config"]
        assert cfg["can.config.protocol"] == 1 and cfg["can.config.baud_rate"] == 1_000_000
        assert cfg["axis0.commutation_mapper.config.use_index_gpio"] is False
        assert cfg["axis0.controller.config.vel_limit"] == 100.0
        assert cfg["axis0.config.motor.current_soft_max"] == 10.0
        assert cfg["config.inverter0.current_soft_max"] == 7.0


# ── limits: copy only the torque/current/voltage/velocity limits ──

# The right knee as read 2026-11-13 (HANDOFF): 3 A / 4.4 A, DC +2.5 A, trips 20-25 V,
# vel_limit 18, index search on. The left knee (= the ankles' settings) as reference.
LEFT_KNEE = {
    oc.NODE_KEY: 3,
    "axis0.config.motor.current_soft_max": 10.0, "axis0.config.motor.current_hard_max": 18.0,
    "config.inverter0.current_soft_max": 7.0, "config.inverter0.current_hard_max": 7.9,
    "config.dc_max_positive_current": 2000.0, "config.dc_max_negative_current": -2000.0,
    "config.dc_bus_overvoltage_trip_level": 30.0, "config.dc_bus_undervoltage_trip_level": 6.0,
    "axis0.controller.config.vel_limit": 100.0,
    "axis0.config.torque_soft_max": math.inf,
    "axis0.config.motor.torque_constant": 0.0276,
    "axis0.config.motor.phase_resistance": 0.166,
    "axis0.commutation_mapper.config.use_index_gpio": False,
    "axis0.controller.config.pos_gain": 60.0,
}
RIGHT_KNEE = {
    **LEFT_KNEE,
    oc.NODE_KEY: 7,
    "axis0.config.motor.current_soft_max": 3.0, "axis0.config.motor.current_hard_max": 4.4,
    "config.dc_max_positive_current": 2.5,
    "config.dc_bus_overvoltage_trip_level": 25.0, "config.dc_bus_undervoltage_trip_level": 20.0,
    "axis0.controller.config.vel_limit": 18.0,
    "axis0.config.motor.phase_resistance": 0.2,
    "axis0.commutation_mapper.config.use_index_gpio": True,
    "axis0.controller.config.pos_gain": 100.0,
}


def test_limits_writes_only_the_differing_limits():
    plan = oc.plan_limits(LEFT_KNEE, RIGHT_KNEE)
    assert plan["writes"] == {
        "axis0.config.motor.current_soft_max": 10.0, "axis0.config.motor.current_hard_max": 18.0,
        "config.dc_max_positive_current": 2000.0,
        "config.dc_bus_overvoltage_trip_level": 30.0, "config.dc_bus_undervoltage_trip_level": 6.0,
        "axis0.controller.config.vel_limit": 100.0,
    }
    assert set(plan["writes"]) <= set(oc.LIMIT_KEYS)


def test_limits_never_touches_the_id_calibration_index_or_gains():
    plan = oc.plan_limits(LEFT_KNEE, RIGHT_KNEE)
    assert not {oc.NODE_KEY, *oc.CALIBRATION_KEYS} & set(plan["writes"])
    assert not {oc.NODE_KEY, *oc.CALIBRATION_KEYS} & set(oc.LIMIT_KEYS)
    assert not any("index" in k or "gain" in k or ".can." in k for k in oc.LIMIT_KEYS)
    # Other differences are shown, not written; the id and calibration aren't even shown.
    assert plan["other"] == {"axis0.commutation_mapper.config.use_index_gpio": (True, False),
                             "axis0.controller.config.pos_gain": (100.0, 60.0)}


def test_limits_skips_keys_a_firmware_lacks_and_matches_float32():
    ref = {**LEFT_KNEE, "axis0.config.motor.current_soft_max": 10.0000001}
    tgt = {k: v for k, v in LEFT_KNEE.items() if k != "config.dc_max_negative_current"}
    plan = oc.plan_limits(ref, tgt)
    assert plan["writes"] == {}
    assert "config.dc_max_negative_current" in plan["missing"]


def test_joint_torque_caps_match_the_handoff_numbers():
    """HANDOFF 2026-11-13: 4.9 Nm at a knee, 5.5 at an ankle; the right knee 2.1 Nm by
    current and 3.5 Nm by its vel_limit 18 at kd 0.8."""
    left = oc.joint_torque_limits(LEFT_KNEE, 25.6, kd=0.8)
    assert left["current"] == pytest.approx(4.95, abs=0.01)
    assert left["torque"] == math.inf and left["vel_loop"] > 19
    right = oc.joint_torque_limits(RIGHT_KNEE, 25.6, kd=0.8)
    assert right["current"] == pytest.approx(2.12, abs=0.01)
    assert right["vel_loop"] == pytest.approx(3.53, abs=0.01)
    after = oc.joint_torque_limits({**RIGHT_KNEE, **oc.plan_limits(LEFT_KNEE, RIGHT_KNEE)
                                    ["writes"]}, 25.6, kd=0.8)
    assert min(after.values()) == pytest.approx(min(left.values()))


@pytest.mark.skipif(not ANKLES, reason="no ankle backups in setup/odrive_config/")
def test_the_limit_keys_exist_on_the_real_drives():
    for path in ANKLES:
        cfg = json.loads(path.read_text())["config"]
        assert [k for k in oc.LIMIT_KEYS if k not in cfg] == []
        lim = oc.joint_torque_limits(cfg, fleet_config.GEAR_RATIO["foot_left"], kd=0.8)
        assert lim["current"] == pytest.approx(5.5, abs=0.02)        # 7 A at an ankle
