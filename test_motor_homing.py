"""
test_motor_homing.py — motor_service's ctl `home`: the knees' and ankles' zero from their
hard stops (HANDOFF log 2026-12-08 (k)).

No hardware: the REAL MotorService on python-can's virtual bus against
test_motor_watchdog's FakeFleet with its motion on. Its drives follow their setpoints
(first order, speed-capped) up to hard stops placed at TEST_CAL's angles in a "true"
frame (TRUE_ZERO, unknown to the service), report the torque their PD would ask capped
by their current limit, and record every Set_Limits and Set_Input_Pos. Homing waits
and moves are shortened (`fast`); the logic is the robot's.
"""
from __future__ import annotations

import time

import pytest

import calibrate_joints
import fleet_config
import motor_service as ms
import real2sim
from odrive_can_joint import AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE
from test_motor_watchdog import (TEST_CAL, fleet, isolated_ports, service,  # noqa: F401
                                 status)

pytestmark = pytest.mark.filterwarnings("ignore::DeprecationWarning")  # damiao: bustype=

OD = list(fleet_config.HOMING_STOPS)       # foot_left, lower_leg_left, foot_right, ...
TRUE_ZERO = {"foot_left": 1.7, "lower_leg_left": -3.2,    # raw turns at the true q = 0
             "foot_right": 0.4, "lower_leg_right": 5.1}
SAVED = (100.0, 10.0)                       # fleet_config.OD_JOINTS: vel_limit, current


def true_cal(j: str) -> real2sim.JointCal:
    return real2sim.JointCal(j, j, TEST_CAL[j][0], TRUE_ZERO[j], real2sim.gear_ratio(j), True)


def stop_q(j: str) -> float:
    """The homing stop's angle (the service's measured stops: TEST_CAL)."""
    lo, hi = TEST_CAL[j][2]
    return lo if fleet_config.HOMING_STOPS[j] == "lo" else hi


def far_q(j: str) -> float:
    """The other stop's angle."""
    lo, hi = TEST_CAL[j][2]
    return hi if fleet_config.HOMING_STOPS[j] == "lo" else lo


def span(j: str) -> float:
    lo, hi = TEST_CAL[j][2]
    return hi - lo


def away(j: str) -> float:
    """+1 if moving away from the homing stop increases the angle."""
    return 1.0 if fleet_config.HOMING_STOPS[j] == "lo" else -1.0


def place(fleet, j: str, q: float) -> None:
    fleet.od_pos[fleet.od_id[j]] = true_cal(j).to_raw(q)


def true_q(fleet, j: str) -> float:
    return true_cal(j).to_sim(fleet.od_pos[fleet.od_id[j]])


def with_stops(fleet, start_off: float = 0.3) -> None:
    """Motion on, hard stops at TEST_CAL's angles (true frame), each joint start_off rad
    short of its homing stop."""
    fleet.od_move = True
    for j in OD:
        c, (lo, hi) = true_cal(j), TEST_CAL[j][2]
        fleet.od_stops[fleet.od_id[j]] = tuple(sorted((c.to_raw(lo), c.to_raw(hi))))
        place(fleet, j, stop_q(j) + away(j) * start_off)
    settle()


def settle() -> None:
    """Let the fake's next encoder frames reach the service after a `place`: a real
    joint can't jump, and the service presets each setpoint at the newest reading."""
    time.sleep(0.1)


@pytest.fixture
def fast(monkeypatch):
    for name, v in {"HOMING_MAX_SPEED_RAD_S": 5.0, "HOMING_STALL_S": 0.1,
                    "HOMING_DWELL_S": 0.1, "HOMING_BACKOFF_S": 0.1,
                    "HOMING_MIN_PARK_S": 0.2, "HOMING_PARK_SPEED_RAD_S": 3.0,
                    "HOMING_OVERSPEED_RAD_S": 8.0, "HOMING_SETTLE_S": 0.1}.items():
        monkeypatch.setattr(ms, name, v)


@pytest.fixture
def zero_mode(monkeypatch):
    """As once the homing stops are re-measured: `home` sets the zeros."""
    monkeypatch.setattr(ms, "HOMING_SETS_ZERO", True)


def wait_homing(ctl, timeout_s: float = 20.0, on_status=None) -> dict:
    """Poll status until the homing run is over; returns that status."""
    t_end = time.monotonic() + timeout_s
    st = None
    while time.monotonic() < t_end:
        st = status(ctl)
        if on_status is not None:
            on_status(st)
        if st["homing"] and not st["homing"]["active"]:
            return st
        time.sleep(0.03)
    raise AssertionError(f"homing still running after {timeout_s}s: {st and st['homing']}")


def wait_phase(ctl, joint: str, phase_start: str, timeout_s: float = 10.0) -> dict:
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        h = status(ctl)["homing"]
        if h["joint"] == joint and h["phase"].startswith(phase_start):
            return h
        assert h["active"], h
        time.sleep(0.01)
    raise AssertionError(f"never saw {joint}: {phase_start}...")


def limits_back(fleet, joints) -> None:
    for j in joints:
        assert fleet.od_limits[fleet.od_id[j]] == pytest.approx(SAVED), j


# ── a full run ───────────────────────────────────────────────────────────────────
def test_home_zeros_each_joint_at_its_stop_then_parks_the_legs(service, fleet, fast,
                                                               zero_mode):
    """Feet first, each knee with its foot held tucked; every drive capped before it
    moves; each zero is the TRUE one (the stop reads its measured angle); each joint's
    other stop found too, the two becoming the session's limits; the legs end straight
    and limp with the saved limits back; the robot enables after; and `calibrate`
    gives joint_calib.py's limits back."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    tucked = []                                 # while a knee homes: its foot's state

    phases = []                                 # while a knee homes: its phases

    def watch(st):
        h = st["homing"]
        if (h and h["active"] and h["joint"] in fleet_config.HOMING_AFTER
                and h["phase"].startswith("to its")):
            phases.append(h["phase"])
            foot = fleet_config.HOMING_AFTER[h["joint"]]
            tucked.append((foot, fleet.od_state[fleet.od_id[foot]], true_q(fleet, foot)))

    rep = ctl.request("home", speed=3.0)
    assert rep["ok"], rep
    assert rep["started"] == OD and rep["mode"] == "zero" and rep["far"]
    cap = {j: 1.5 * fleet_config.ODRIVE_TORQUE_CONSTANT * real2sim.gear_ratio(j) for j in OD}
    assert rep["push_nm"] == pytest.approx(cap, abs=0.01)
    assert 1.0 < min(cap.values()) and max(cap.values()) < 1.2      # ~1 Nm at the joint

    st = wait_homing(ctl, 40.0, watch)
    h = st["homing"]
    assert h["error"] is None, h
    assert st["all_calibrated"] and not st["estopped"], st["estop_reason"]

    m = fleet_config.STOP_MARGIN_RAD
    assert {f for f, _, _ in tucked} == {"foot_left", "foot_right"}, tucked
    knees_far = [p for p in phases if p.startswith("to its far")]
    assert knees_far, phases                   # the knees' far approach was watched too
    for foot, state, q in tucked:              # held in closed loop, just off its stop
        assert state == AXIS_STATE_CLOSED_LOOP_CONTROL, foot
        assert q == pytest.approx(stop_q(foot) + away(foot) * m, abs=0.01), foot

    first_input = {}
    for t, node, _ in fleet.od_input_log:
        first_input.setdefault(node, t)
    assert sorted(OD, key=lambda j: first_input[fleet.od_id[j]]) == OD   # one at a time
    for j in OD:
        node, r = fleet.od_id[j], h["results"][j]
        assert r["calibrated"] and r["stop_rad"] == pytest.approx(stop_q(j)), j
        assert r["travel_rad"] == pytest.approx(0.3, abs=0.02), j
        assert r["push_nm"] == pytest.approx(cap[j], rel=0.1), j           # at the cap
        assert "prev_frame_rad" not in r          # it had no frame before
        # the other stop, in the true frame, and the range between them
        assert r["far_rad"] == pytest.approx(far_q(j), abs=2e-3), j
        assert r["range_rad"] == pytest.approx(span(j), abs=2e-3), j
        lo, hi = TEST_CAL[j][2]
        sj = st["joints"][j]                      # both: this session's limits
        assert sj["stops_from"] == "homing" and sj["stops_rad"] == pytest.approx(
            [lo, hi], abs=2e-3), j
        assert sj["band_rad"] == pytest.approx([lo + m, hi - m], abs=2e-3), j
        # The service's frame is the true one, and the leg hangs `straight`, limp.
        assert st["joints"][j]["pos_rad"] == pytest.approx(true_q(fleet, j), abs=2e-3), j
        assert true_q(fleet, j) == pytest.approx(0.0, abs=0.02), j
        assert fleet.od_state[node] == AXIS_STATE_IDLE, j
        log = fleet.od_limits_log[node]       # capped before its first setpoint, then back
        assert log[0][1:] == pytest.approx((100.0, 1.5)) and log[0][0] <= first_input[node]
        assert log[-1][1:] == pytest.approx(SAVED), j

    rep = ctl.request("enable")
    assert rep["ok"], rep
    assert not rep["unparking"], "parked straight: inside every band"
    ctl.request("disable")
    time.sleep(0.1)
    assert ctl.request("calibrate", pose="straight")["ok"]   # a new frame: the file's
    for j in OD:
        assert status(ctl)["joints"][j]["stops_from"] == "joint_calib", j


def test_measure_mode_keeps_the_frame_and_reports_each_stop_in_it(service, fleet, fast,
                                                                  monkeypatch):
    """zero=false, how the stops' angles are (re-)measured: a careful `straight` gives
    the frame, homing reads each stop in it and keeps it. It is the default while
    fleet_config.HOMING_SETS_ZERO is False (before any stops are adopted)."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    monkeypatch.setattr(ms, "HOMING_SETS_ZERO", False)
    with_stops(fleet)
    eye = {"foot_left": 0.05, "lower_leg_left": -0.12, "foot_right": 0.0,
           "lower_leg_right": 0.2}                # where `straight` by eye really is
    for j in OD:
        place(fleet, j, eye[j])
    settle()
    rep = ctl.request("home", speed=1.0, zero=False)
    assert not rep["ok"] and "calibrate pose=straight" in rep["error"], rep
    assert ctl.request("calibrate", pose="straight")["ok"]
    rep = ctl.request("home", zero=True)
    assert not rep["ok"] and "HOMING_SETS_ZERO" in rep["error"], rep
    for j in OD:                                  # folded near the stops by hand
        place(fleet, j, stop_q(j) + away(j) * 0.3)
    settle()
    rep = ctl.request("home", speed=3.0)
    assert rep["ok"] and rep["mode"] == "measure", rep

    st = wait_homing(ctl, 40.0)
    h = st["homing"]
    assert h["error"] is None, h
    assert st["all_calibrated"] and not st["estopped"]
    for j in OD:
        r = h["results"][j]
        assert r["prev_frame_rad"] == pytest.approx(stop_q(j) - eye[j], abs=2e-3), j
        assert r["prev_frame_off_rad"] == pytest.approx(-eye[j], abs=2e-3), j
        # both stops read in that frame: the values to adopt, and the session's limits
        assert r["stop_rad"] == pytest.approx(stop_q(j) - eye[j], abs=2e-3), j
        assert r["far_rad"] == pytest.approx(far_q(j) - eye[j], abs=2e-3), j
        lo, hi = TEST_CAL[j][2]
        assert st["joints"][j]["stops_rad"] == pytest.approx(
            [lo - eye[j], hi - eye[j]], abs=2e-3), j
        # the by-eye frame stayed, and the leg is back at its `straight`
        assert st["joints"][j]["pos_rad"] == pytest.approx(true_q(fleet, j) - eye[j],
                                                           abs=2e-3), j
        assert true_q(fleet, j) == pytest.approx(eye[j], abs=0.02), j
    limits_back(fleet, OD)


# ── aborts: e-stop, the drives limp, their limits back, the unparked leg uncalibrated ──
def test_no_stop_within_the_range_aborts(service, fleet, fast, zero_mode):
    """The left knee's transmission slips (no stop): homing gives up past its range."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    fleet.od_stops[fleet.od_id["lower_leg_left"]] = None
    assert ctl.request("home", speed=3.0)["ok"]
    st = wait_homing(ctl)
    assert st["estopped"], st
    assert "lower_leg_left" in st["estop_reason"] and "no stop" in st["estop_reason"]
    h = st["homing"]
    assert "no stop" in h["error"] and h["results"]["foot_left"]["stop_rad"]
    for j in ("foot_left", "lower_leg_left"):     # the left leg never got parked
        assert not st["joints"][j]["calibrated"], j
    limits_back(fleet, ["foot_left", "lower_leg_left"])
    assert all(s == AXIS_STATE_IDLE for s in fleet.od_state.values())
    assert fleet.od_limits[fleet.od_id["foot_right"]] is None   # never touched


def test_a_joint_moving_away_from_its_stop_aborts(service, fleet, fast, zero_mode):
    """A commutation fault (or a wrong sign): the motor turns the wrong way."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    node = fleet.od_id["foot_left"]
    fleet.od_inverted[node], fleet.od_vmax[node] = True, 1.0
    assert ctl.request("home", speed=1.0)["ok"]
    st = wait_homing(ctl)
    assert st["estopped"] and "AWAY" in st["estop_reason"], st["estop_reason"]
    assert "foot_left" in st["estop_reason"]
    assert not st["joints"]["foot_left"]["calibrated"]
    limits_back(fleet, ["foot_left"])
    assert fleet.od_state[node] == AXIS_STATE_IDLE


def test_a_drive_fault_mid_homing_aborts(service, fleet, fast, zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet, start_off=0.6)
    assert ctl.request("home", speed=3.0)["ok"]
    wait_phase(ctl, "lower_leg_left", "to its")
    fleet.od_err[fleet.od_id["lower_leg_left"]] = 0x1000      # CURRENT_LIMIT_VIOLATION
    st = wait_homing(ctl)
    assert st["estopped"], st
    assert "lower_leg_left" in st["estop_reason"]
    assert "CURRENT_LIMIT_VIOLATION" in st["estop_reason"]
    limits_back(fleet, ["foot_left", "lower_leg_left"])
    assert not st["joints"]["foot_left"]["calibrated"]


def test_without_odrive_calibrate_the_loop_wont_close(service, fleet, fast, zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    fleet.od_drive_cal[fleet.od_id["foot_left"]] = False      # power-up: NOT_CALIBRATED
    assert ctl.request("home")["ok"]
    st = wait_homing(ctl, 5.0)
    assert st["estopped"] and "foot_left" in st["estop_reason"]
    assert "odrive_calibrate" in st["estop_reason"]
    limits_back(fleet, ["foot_left"])


def test_a_false_far_stop_aborts(service, fleet, fast, zero_mode):
    """Something stops the right knee 1 rad short of its far stop (a cable, friction):
    the range comes out short. The left leg, parked before, keeps its homing."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_right"
    c, (lo, hi) = true_cal(j), TEST_CAL[j][2]
    fleet.od_stops[fleet.od_id[j]] = tuple(sorted((c.to_raw(lo), c.to_raw(hi - 1.0))))
    assert ctl.request("home", speed=3.0)["ok"]
    st = wait_homing(ctl, 40.0)
    assert st["estopped"] and "apart" in st["estop_reason"] and j in st["estop_reason"]
    r = st["homing"]["results"][j]
    assert r["range_rad"] == pytest.approx(span(j) - 1.0, abs=2e-3)
    for k in ("foot_right", j):
        assert not st["joints"][k]["calibrated"], k
    for k in ("foot_left", "lower_leg_left"):
        assert st["joints"][k]["calibrated"] and st["joints"][k]["stops_from"] == "homing"
    limits_back(fleet, OD)


def test_without_the_far_stops_the_limits_stay_joint_calibs(service, fleet, fast,
                                                             zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    rep = ctl.request("home", speed=3.0, far=False)
    assert rep["ok"] and not rep["far"], rep
    st = wait_homing(ctl)
    assert st["homing"]["error"] is None and st["all_calibrated"]
    for j in OD:
        assert "far_rad" not in st["homing"]["results"][j], j
        assert st["joints"][j]["stops_from"] == "joint_calib", j
        assert st["joints"][j]["pos_rad"] == pytest.approx(true_q(fleet, j), abs=2e-3), j


# ── control ──────────────────────────────────────────────────────────────────────
def test_disable_cancels_homing_without_an_estop(service, fleet, fast, zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet, start_off=0.8)
    assert ctl.request("home", speed=1.0)["ok"]
    wait_phase(ctl, "foot_left", "to its")
    assert ctl.request("disable")["ok"]
    st = status(ctl)
    assert not st["estopped"]
    assert not st["homing"]["active"] and "cancelled" in st["homing"]["error"]
    assert not st["joints"]["foot_left"]["calibrated"]
    limits_back(fleet, ["foot_left"])
    time.sleep(0.05)
    assert fleet.od_state[fleet.od_id["foot_left"]] == AXIS_STATE_IDLE


def test_home_refusals(service, fleet, fast, zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet, start_off=0.8)
    for args, why in (({"joints": ["lower_leg_left"]}, "together"),
                      ({"joints": ["hip_left"]}, "no homing stop"),
                      ({"current": 5.0}, "current"),
                      ({"speed": 0.0}, "speed"),
                      ({"zero": "yes"}, "true or false"),
                      ({"far": "yes"}, "true or false")):
        rep = ctl.request("home", **args)
        assert not rep["ok"] and why in rep["error"], (args, rep)

    assert ctl.request("home", speed=1.0)["ok"]
    for cmd, kw, why in (("home", {}, "already homing"),
                         ("enable", {}, "homing"),
                         ("calibrate", {"pose": "straight"}, "homing"),
                         ("odrive_calibrate", {}, "homing")):
        rep = ctl.request(cmd, **kw)
        assert not rep["ok"] and why in rep["error"], (cmd, rep)
    assert ctl.request("disable")["ok"]
    time.sleep(0.1)                     # the drives' heartbeats say IDLE again

    assert ctl.request("calibrate", pose="straight")["ok"]
    assert ctl.request("enable")["ok"]
    rep = ctl.request("home")
    assert not rep["ok"] and "disable first" in rep["error"]
    ctl.request("disable")


def test_enable_sets_the_saved_limits_back(service, fleet):
    """A homing cut short (service killed) leaves a drive's current capped in RAM:
    `enable` always sends the saved limits."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    assert ctl.request("calibrate", pose="straight")["ok"]
    assert all(v is None for v in fleet.od_limits.values())
    assert ctl.request("enable")["ok"]
    time.sleep(0.05)
    limits_back(fleet, OD)
    ctl.request("disable")


# ── the pieces around it ─────────────────────────────────────────────────────────
def test_homing_config():
    odrives = {c.name for c in fleet_config.OD_JOINTS}
    assert set(fleet_config.HOMING_STOPS) == odrives
    assert set(fleet_config.HOMING_STOPS.values()) <= {"lo", "hi"}
    order = list(fleet_config.HOMING_STOPS)
    for j, first in fleet_config.HOMING_AFTER.items():   # a foot before its own knee
        assert order.index(first) < order.index(j) and j.split("_")[-1] == first.split("_")[-1]
    park = fleet_config.REFERENCE_POSES[fleet_config.HOMING_PARK_POSE]
    for c in fleet_config.OD_JOINTS:
        assert c.vel_limit and c.current_limit, c.name   # what homing sets back
        assert fleet_config.HOMING_CURRENT_A < c.current_limit
        cap = (fleet_config.HOMING_CURRENT_A * fleet_config.ODRIVE_TORQUE_CONSTANT
               * real2sim.gear_ratio(c.name))
        assert cap < 0.5 * fleet_config.DRIVE_TORQUE_LIMIT_NM[c.name], c.name
        band = real2sim.command_band(c.name)
        assert band[0] <= park[c.name] <= band[1], c.name


def test_set_stop_writes_one_stop_and_keeps_the_rest(tmp_path):
    path = tmp_path / "joint_calib.py"
    path.write_text(real2sim.CALIB_PATH.read_text())
    before = real2sim.read_calib(path)
    assert calibrate_joints.set_stop("lower_leg_right", "lo", -3.05, path) == 0
    after = real2sim.read_calib(path)
    e, e0 = after["lower_leg_right"], before["lower_leg_right"]
    assert e["sim_lo"] == pytest.approx(-3.05)
    assert e["raw_lo"] == pytest.approx(calibrate_joints.sim_to_raw(e0, -3.05), abs=1e-5)
    assert set(after) == set(before)
    for j in before:                        # everything else exactly as it was
        for k, v in before[j].items():
            if (j, k) not in {("lower_leg_right", "sim_lo"), ("lower_leg_right", "raw_lo")}:
                assert after[j][k] == (pytest.approx(v) if isinstance(v, float) else v), (j, k)
    assert calibrate_joints.set_stop("lower_leg_right", "lo", +2.0, path) == 1   # > hi
    assert calibrate_joints.set_stop("nope", "lo", 0.0, path) == 1
    # sign -1 (foot_left): raw_lo/raw_hi stay the two stops' raw readings, sorted
    assert calibrate_joints.set_stop("foot_left", "lo", -1.25, path) == 0
    e = real2sim.read_calib(path)["foot_left"]
    assert e["sign"] == -1 and e["raw_lo"] < e["raw_hi"]
    assert [e["raw_lo"], e["raw_hi"]] == pytest.approx(sorted(
        calibrate_joints.sim_to_raw(e, q) for q in (e["sim_lo"], e["sim_hi"])), abs=1e-5)
