"""tools/damiao_probe.py without hardware: a fake DaMiaoController in place of
damiao_motor's. The fake motors can only answer register reads, so any write, store,
enable or command from the probe would fail these tests (it must stay read only)."""
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))

import damiao_probe as dp  # noqa: E402
import fleet_config as fc  # noqa: E402

# Gr, NPP, Rs, Ls as the DM-J4340P manual gives them (40:1, 14, 880 mOhm, 360 uH); the
# others made up (the manual has no rotor inertia, damping, torque constant, efficiency).
REGS = {10: 1, 12: 2.0e-5, 20: 40.0, 11: 0.001, 1: 0.0911, 30: 0.9, 16: 14,
        17: 0.88, 18: 0.00036}


class FakeMotor:
    def __init__(self, regs):
        self.regs = regs
        self.asked = []

    def get_register(self, rid, timeout=1.0):
        self.asked.append(rid)
        if rid not in self.regs:
            raise TimeoutError(f"Register {rid} not received within {timeout}s")
        return self.regs[rid]


@pytest.fixture
def bus(monkeypatch):
    """motor_id -> registers the motor answers (missing id: a silent motor)."""
    answering = {c.motor_id: dict(REGS) for c in fc.DM_JOINTS}
    made = {"motors": {}, "shutdown": False}

    class FakeController:
        def __init__(self, channel, bustype):
            assert channel == fc.DM_CHANNEL

        def add_motor(self, motor_id, feedback_id, motor_type):
            m = FakeMotor(answering.get(motor_id, {}))
            made["motors"][motor_id] = m
            return m

        def shutdown(self):
            made["shutdown"] = True

    mod = types.ModuleType("damiao_motor")
    mod.DaMiaoController = FakeController
    monkeypatch.setitem(sys.modules, "damiao_motor", mod)
    return answering, made


def test_reflected_inertia_is_rotor_inertia_times_gear_ratio_squared():
    assert dp.reflected_inertia({"Inertia": 2.0e-5, "Gr": 40.0}) == pytest.approx(0.032)
    assert dp.reflected_inertia({"Inertia": None, "Gr": 40.0}) is None
    assert dp.reflected_inertia({"Gr": 40.0}) is None


def test_default_asks_each_motor_only_its_control_mode(bus, capsys):
    _, made = bus
    assert dp.main([]) == 0
    out = capsys.readouterr().out
    for c in fc.DM_JOINTS:
        assert made["motors"][c.motor_id].asked == [10]
        assert f"{c.name:16s} id 0x{c.motor_id:02X}" in out
    assert "control mode 1 (MIT)" in out and "Inertia" not in out
    assert made["shutdown"]


def test_params_print_each_motors_constants_and_its_armature(bus, capsys):
    _, made = bus
    assert dp.main(["--params"]) == 0
    out = capsys.readouterr().out
    assert out.count("Inertia=2e-05 Gr=40 -> Inertia x Gr^2 = 0.032 (kg m^2") == 4
    assert out.count("Damp=0.001 KT_Value=0.0911 GREF=0.9 NPP=14 Rs=0.88 Ls=0.00036") == 4
    for c in fc.DM_JOINTS:
        assert sorted(made["motors"][c.motor_id].asked) == sorted(
            [10] + [rid for rid, _ in dp.PARAMS])


def test_a_silent_motor_and_an_unanswered_register(bus, capsys):
    answering, made = bus
    silent, partial = fc.DM_JOINTS[0], fc.DM_JOINTS[1]
    del answering[silent.motor_id]
    del answering[partial.motor_id][12]
    assert dp.main(["--params"]) == 1                    # a motor is missing
    out = capsys.readouterr().out
    assert f"{silent.name:16s} id 0x{silent.motor_id:02X} (feedback " \
           f"0x{silent.feedback_id:02X}): NO REPLY" in out
    assert made["motors"][silent.motor_id].asked == [10]  # no params from a silent one
    assert "Inertia=n/a Gr=40 -> Inertia x Gr^2 = n/a\n" in out
    assert out.count("Inertia x Gr^2 = 0.032") == 2
    assert made["shutdown"]
