"""
test_motor_homing.py — motor_service's ctl `home`: the knees' and ankles' zero from their
hard stops (HANDOFF log 2026-12-08 (k)).

No hardware: the REAL MotorService on python-can's virtual bus against
test_motor_watchdog's FakeFleet with its motion on. Its drives follow their setpoints
(first order, speed-capped) up to hard stops placed at TEST_CAL's angles in a "true"
frame (TRUE_ZERO, unknown to the service), report the torque their PD would ask capped
by their current limit, and record every Set_Limits and Set_Input_Pos. Homing waits
and moves are shortened (`fast`); the logic is the robot's. Both legs home at once
unless a test asks parallel=false (one joint at a time).
"""
from __future__ import annotations

import importlib.util
import time
from pathlib import Path

import pytest

import calibrate_joints
import fleet_config
import motor_service as ms
import real2sim
from odrive_can_joint import AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE
from test_motor_watchdog import (TEST_CAL, fleet, isolated_ports, service,  # noqa: F401
                                 status)

pytestmark = pytest.mark.filterwarnings("ignore::DeprecationWarning")  # damiao: bustype=

_spec = importlib.util.spec_from_file_location(   # tools/dodo_startup.py: what dodo_ctl
    "dodo_startup", Path(__file__).resolve().parent / "tools" / "dodo_startup.py")
ds = importlib.util.module_from_spec(_spec)       # home prints after the run
_spec.loader.exec_module(ds)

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
    short of its homing stop. The fake drives' speed capped below the service's own
    over-speed e-stop (5.4 rad/s at the joint; 20 turns/s = 4.9 at a knee, 4.4 at an
    ankle): they have no inertia, and when the test machine stalls the service's loop,
    a timed move's setpoint jumps ahead and they chase it at their cap (30 turns/s =
    7.4 rad/s tripped it, 2026-12-09)."""
    fleet.od_move = True
    for j in OD:
        c, (lo, hi) = true_cal(j), TEST_CAL[j][2]
        fleet.od_stops[fleet.od_id[j]] = tuple(sorted((c.to_raw(lo), c.to_raw(hi))))
        fleet.od_vmax[fleet.od_id[j]] = 20.0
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
                    "HOMING_OVERSPEED_RAD_S": 8.0, "HOMING_SETTLE_S": 0.1,
                    "HOMING_REACH_S": 0.3}.items():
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
        if h["phases"].get(joint, "").startswith(phase_start):
            return h
        assert h["active"], h
        time.sleep(0.01)
    raise AssertionError(f"never saw {joint}: {phase_start}...")


def limits_back(fleet, joints) -> None:
    for j in joints:
        assert fleet.od_limits[fleet.od_id[j]] == pytest.approx(SAVED), j


def first_inputs(fleet) -> dict:
    """joint -> monotonic time of its first Set_Input_Pos (when homing took it)."""
    t = {}
    for when, node, _ in fleet.od_input_log:
        t.setdefault(node, when)
    return {j: t[fleet.od_id[j]] for j in OD if fleet.od_id[j] in t}


def held_after_park(fleet, j: str) -> float:
    """Seconds the park held the joint after its move: from its last Set_Input_Pos
    (the move's end) to the IDLE request that let it go limp."""
    node = fleet.od_id[j]
    t_move = max(t for t, n, _ in fleet.od_input_log if n == node)
    return min(t for t, n, s in fleet.od_state_log
               if n == node and s == AXIS_STATE_IDLE and t > t_move) - t_move


def cap_nm(j: str, amps: float = 1.5) -> float:
    """The most a current cap (homing's default 1.5 A) lets the joint push [joint Nm]."""
    return amps * fleet_config.ODRIVE_TORQUE_CONSTANT * real2sim.gear_ratio(j)


def park_cap_nm(j: str) -> float:
    """... in the park, with fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT's current."""
    return cap_nm(j, max(1.5, ms.HOMING_PARK_CURRENT_A_BY_JOINT.get(j, 0.0)))


FEET = [j for j in OD if j not in fleet_config.HOMING_AFTER]
KNEES = [j for j in OD if j in fleet_config.HOMING_AFTER]


# ── a full run ───────────────────────────────────────────────────────────────────
def test_home_zeros_each_joint_at_its_stop_then_parks_the_legs(service, fleet, fast,
                                                               zero_mode):
    """Both legs at once, in lockstep: both feet, then both knees, each knee with BOTH
    feet held tucked; every drive capped before it moves; each zero is the TRUE one
    (the stop reads its measured angle); each joint's other stop found too, the two
    becoming the session's limits; the legs end straight and limp with the saved
    limits back; the robot enables after; and `calibrate` gives joint_calib.py's limits
    back."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    start_off = {j: 0.3 for j in OD}
    start_off["foot_right"] = 1.5               # the right foot takes longer: the knees
    place(fleet, "foot_right", stop_q("foot_right") + away("foot_right") * 1.5)  # wait
    settle()
    tucked = []                                 # while a knee homes: each foot's state
    phases = []                                 # while a knee homes: its phases
    lines = []                                  # status `phase` while both feet move
    mixed = []                                  # a foot and a knee at once, not parking

    def watch(st):
        h = st["homing"]
        if not (h and h["active"]):
            return
        for j, p in h["phases"].items():
            if j in fleet_config.HOMING_AFTER and p.startswith("to its"):
                phases.append(p)
                for foot in FEET:
                    tucked.append((foot, fleet.od_state[fleet.od_id[foot]],
                                   true_q(fleet, foot)))
        if set(h["phases"]) == set(FEET):
            lines.append((dict(h["phases"]), h["phase"], h["joint"]))
        if (set(h["phases"]) & set(FEET) and set(h["phases"]) & set(KNEES)
                and not all(p.startswith("to the") for p in h["phases"].values())):
            mixed.append(dict(h["phases"]))

    rep = ctl.request("home", speed=3.0)
    assert rep["ok"], rep
    assert rep["started"] == OD and rep["mode"] == "zero" and rep["far"]
    assert rep["parallel"] is True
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

    t0 = first_inputs(fleet)                   # lockstep: the feet side by side, then
    assert max(t0[f] for f in FEET) < min(t0[k] for k in KNEES)        # the knees
    assert max(t0[f] for f in FEET) - min(t0[f] for f in FEET) < 0.05
    assert max(t0[k] for k in KNEES) - min(t0[k] for k in KNEES) < 0.05
    assert not mixed, mixed[:3]                # no knee before BOTH feet are done
    assert lines, "never saw both feet moving at once"
    for ph, line, joint in lines:              # the status line names them, grouped
        assert joint == ", ".join(ph)
        if len(set(ph.values())) == 1:
            assert line == f"{', '.join(ph)}: {next(iter(ph.values()))}", line
        else:
            assert all(f"{j}: {p}" in line for j, p in ph.items()), line
    first_input = {fleet.od_id[j]: t for j, t in t0.items()}
    for j in OD:
        node, r = fleet.od_id[j], h["results"][j]
        assert r["calibrated"] and r["stop_rad"] == pytest.approx(stop_q(j)), j
        assert r["travel_rad"] == pytest.approx(start_off[j], abs=0.02), j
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
        assert r["park_reached"] is True and "park_push_nm" not in r, j     # got there,
        assert r["park_rad"] == pytest.approx(true_q(fleet, j), abs=0.02), j
        assert held_after_park(fleet, j) < ms.HOMING_SETTLE_S + 0.5 * ms.HOMING_REACH_S, j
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


def test_parallel_false_homes_one_joint_at_a_time(service, fleet, fast, zero_mode):
    """parallel=false: HOMING_STOPS' order, one joint at a time, the left leg parked
    (limp) before the right foot moves; the same zeros and limits."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    rep = ctl.request("home", speed=3.0, parallel=False)
    assert rep["ok"] and rep["parallel"] is False, rep
    st = wait_homing(ctl, 40.0)
    h = st["homing"]
    assert h["error"] is None and not h["parallel"], h
    assert st["all_calibrated"] and not st["estopped"], st["estop_reason"]
    t0 = first_inputs(fleet)
    assert sorted(OD, key=t0.get) == OD                                  # one at a time
    for j in ("foot_left", "lower_leg_left"):     # the left leg done: parked, its limits
        node = fleet.od_id[j]                      # back, before the right foot moves
        assert max(t for t, n, _ in fleet.od_input_log if n == node) < t0["foot_right"], j
        t_back, *lim = fleet.od_limits_log[node][-1]
        assert t_back < t0["foot_right"] and lim == pytest.approx(SAVED), j
    for j in OD:
        r = h["results"][j]
        assert r["calibrated"] and r["stop_rad"] == pytest.approx(stop_q(j)), j
        assert r["far_rad"] == pytest.approx(far_q(j), abs=2e-3), j
        assert true_q(fleet, j) == pytest.approx(0.0, abs=0.02), j      # straight
    limits_back(fleet, OD)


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


# ── aborts: e-stop, the drives limp, their limits back, the unparked legs uncalibrated ──
def test_no_stop_within_the_range_aborts(service, fleet, fast, zero_mode):
    """The left knee's transmission slips (no stop): homing gives up past its range.
    The right leg, homing alongside and not parked yet, is lost with it."""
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
    assert h["results"]["foot_right"]["stop_rad"]   # homed alongside, ...
    for j in OD:                                     # ... but no leg got parked
        assert not st["joints"][j]["calibrated"], j
    limits_back(fleet, OD)
    assert all(s == AXIS_STATE_IDLE for s in fleet.od_state.values())
    assert not h["phases"] and h["phase"] == "failed"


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
    limits_back(fleet, OD)
    for j in OD:
        assert not st["joints"][j]["calibrated"], j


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


@pytest.mark.parametrize("parallel", [True, False])
def test_a_false_far_stop_aborts(service, fleet, fast, zero_mode, parallel):
    """Something stops the right knee 1 rad short of its far stop (a cable, friction):
    the range comes out short. One joint at a time, the left leg, parked before, keeps
    its homing; side by side it isn't parked yet, and is lost too."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_right"
    c, (lo, hi) = true_cal(j), TEST_CAL[j][2]
    fleet.od_stops[fleet.od_id[j]] = tuple(sorted((c.to_raw(lo), c.to_raw(hi - 1.0))))
    assert ctl.request("home", speed=3.0, parallel=parallel)["ok"]
    st = wait_homing(ctl, 40.0)
    assert st["estopped"] and "apart" in st["estop_reason"] and j in st["estop_reason"]
    r = st["homing"]["results"][j]
    assert r["range_rad"] == pytest.approx(span(j) - 1.0, abs=2e-3)
    for k in ("foot_right", j):
        assert not st["joints"][k]["calibrated"], k
    for k in ("foot_left", "lower_leg_left"):
        assert st["joints"][k]["calibrated"] is not parallel, k
        assert st["joints"][k]["stops_from"] == ("joint_calib" if parallel else "homing")
    limits_back(fleet, OD)


@pytest.mark.parametrize("short, passes", [(0.3, True), (0.6, False)])
def test_a_joint_with_its_own_range_tolerance(service, fleet, fast, zero_mode,
                                               monkeypatch, short, passes):
    """fleet_config.HOMING_RANGE_TOL_BY_JOINT (the left knee's dragging bearing,
    2026-12-09): a joint with 0.5 of its own may come out 0.3 short, not 0.6. The short
    far stop then is its session limit; the other joints keep the default."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_right"
    monkeypatch.setattr(ms, "HOMING_RANGE_TOL_BY_JOINT", {j: 0.5})
    c, (lo, hi) = true_cal(j), TEST_CAL[j][2]
    fleet.od_stops[fleet.od_id[j]] = tuple(sorted((c.to_raw(lo), c.to_raw(hi - short))))
    assert ctl.request("home", speed=3.0)["ok"]
    st = wait_homing(ctl, 40.0)
    r = st["homing"]["results"][j]
    assert r["range_rad"] == pytest.approx(span(j) - short, abs=2e-3)
    assert r["range_tol_rad"] == 0.5
    assert st["homing"]["results"]["foot_left"]["range_tol_rad"] == ms.HOMING_RANGE_TOL_RAD
    if passes:
        assert st["homing"]["error"] is None and st["all_calibrated"], st["estop_reason"]
        assert st["joints"][j]["stops_rad"] == pytest.approx([lo, hi - short], abs=2e-3)
    else:
        assert st["estopped"] and "apart" in st["estop_reason"], st["estop_reason"]
        assert "at most 0.50 less" in st["estop_reason"]
    limits_back(fleet, OD)


def test_a_joint_stuck_at_its_stop_aborts_as_stuck(service, fleet, fast, zero_mode):
    """The robot, 2026-12-09: the left knee folded into its stop and couldn't come off
    it (backed off 0.03 of 0.1 rad). That used to read as its far stop at once (the
    far approach's setpoint already led it): "stops only 0.03 rad apart". Now: stuck."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_left"
    node, fold = fleet.od_id[j], true_cal(j).to_raw(stop_q(j))
    fleet.od_sticky[node] = min(fleet.od_stops[node], key=lambda r: abs(r - fold))
    assert ctl.request("home", speed=3.0)["ok"]
    st = wait_homing(ctl, 40.0)
    reason = st["estop_reason"]
    assert st["estopped"] and j in reason, reason
    assert "didn't come off its lo stop" in reason and "apart" not in reason, reason
    r = st["homing"]["results"][j]
    assert r["stop_rad"] == pytest.approx(stop_q(j)) and "far_rad" not in r
    for k in OD:
        assert not st["joints"][k]["calibrated"], k
    limits_back(fleet, OD)
    assert all(s == AXIS_STATE_IDLE for s in fleet.od_state.values())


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


# ── the park ─────────────────────────────────────────────────────────────────────
def test_a_joint_short_of_straight_is_reported_and_not_trusted(
        service, fleet, fast, zero_mode, capsys):
    """The robot, 2026-12-09 15:31: on its way to `straight` the left knee stopped dead,
    its drive pushing at the cap; the park went limp there without a word, and the
    CHECK hint blamed joint_calib's stop angle. Caught on the way, or its commutation
    off by about a quarter turn (lost encoder counts, 2026-12-10): the two look alike.
    Now it is pushed on HOMING_REACH_S more, then reported and left uncalibrated, so
    `enable` refuses it; the other joints are homed."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_left"
    node = fleet.od_id[j]
    assert ctl.request("home", speed=3.0)["ok"]
    wait_phase(ctl, j, "to the", 40.0)        # the park began, from +1.5: caught at +0.7
    fleet.od_catch[node] = {"raw": true_cal(j).to_raw(0.7), "hold_s": float("inf")}
    st = wait_homing(ctl, 40.0)
    h = st["homing"]
    assert h["error"] is None and not st["estopped"], st["estop_reason"]
    r = h["results"][j]
    assert r["park_reached"] is False and r["calibrated"] is False
    assert r["park_rad"] == pytest.approx(0.7, abs=0.01)      # its frame: the true one
    assert r["park_off_rad"] == pytest.approx(0.7, abs=0.01)
    assert r["park_push_nm"] == pytest.approx(park_cap_nm(j), rel=0.05)    # at its
    assert r["park_cap_nm"] == pytest.approx(park_cap_nm(j), abs=0.01)     # park cap
    assert true_q(fleet, j) == pytest.approx(0.7, abs=0.01)   # left there, limp
    assert held_after_park(fleet, j) >= ms.HOMING_SETTLE_S + ms.HOMING_REACH_S - 0.02
    assert not st["all_calibrated"] and not st["joints"][j]["calibrated"]
    assert st["joints"][j]["stops_from"] == "joint_calib"     # not its session's stops
    for k in OD:
        if k != j:
            assert h["results"][k]["park_reached"] is True, k
            assert st["joints"][k]["calibrated"], k
            assert true_q(fleet, k) == pytest.approx(0.0, abs=0.02), k
        assert fleet.od_state[fleet.od_id[k]] == AXIS_STATE_IDLE, k
    limits_back(fleet, OD)
    rep = ctl.request("enable")
    assert not rep["ok"] and "short of `straight`: not trusted" in rep["error"], rep
    assert "odrive_calibrate, then home again" in rep["error"]

    capsys.readouterr()                       # what `dodo_ctl home` prints at the end
    assert ds.wait_for_homing(ctl)["results"][j]["park_reached"] is False
    out = capsys.readouterr().out
    rows = {line.split()[0]: line for line in out.splitlines()
            if line.split() and line.split()[0] in OD}
    assert "parked at +0.70" in rows[j] and "NOT trusted" in rows[j], rows[j]
    assert not any("parked" in rows[k] for k in OD if k != j), rows
    assert f"({j} aside: below)" in out and f"NOT at `straight`: {j}" in out, out
    assert "odrive_calibrate, then home again" in out, out


def test_a_higher_park_current_applies_only_in_the_park(service, fleet, fast, zero_mode,
                                                        monkeypatch):
    """fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT (the left knee, 2026-12-10): its drive
    gets the higher cap once its stops are done, which are still pushed at the homing
    current (the zero stays as joint_calib's angles were measured), and its saved limits
    back after the park; the other joints never leave the homing current. A value above
    HOMING_MAX_CURRENT_A is refused."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_right"
    monkeypatch.setattr(ms, "HOMING_PARK_CURRENT_A_BY_JOINT", {j: ms.HOMING_MAX_CURRENT_A + 1})
    rep = ctl.request("home", speed=3.0)
    assert not rep["ok"] and "HOMING_PARK_CURRENT_A_BY_JOINT" in rep["error"], rep
    monkeypatch.setattr(ms, "HOMING_PARK_CURRENT_A_BY_JOINT", {j: 2.5})
    rep = ctl.request("home", speed=3.0)
    assert rep["ok"] and rep["park_current_a"] == {j: 2.5}, rep
    st = wait_homing(ctl, 40.0)
    assert st["homing"]["error"] is None and st["all_calibrated"], st["estop_reason"]
    for k in OD:
        r = st["homing"]["results"][k]
        amps = [a for _, _, a in fleet.od_limits_log[fleet.od_id[k]]]
        assert amps == pytest.approx([1.5, 2.5, 10.0] if k == j else [1.5, 10.0]), (k, amps)
        assert r["push_nm"] == pytest.approx(cap_nm(k), rel=0.1), k    # its stops: 1.5 A
        assert r["stop_rad"] == pytest.approx(stop_q(k)) and r["park_reached"], k
    limits_back(fleet, OD)


def test_a_joint_running_away_from_straight_aborts(service, fleet, fast, zero_mode):
    """The robot, 2026-12-10: halfway to `straight` the left knee's encoder lost counts,
    and its drive, pushing toward `straight` at the cap, drove it back into its far
    stop (a broken commutation). Moving away from the pose while pushed toward it
    aborts the run: e-stop, every leg not parked uncalibrated, the drives limp."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet)
    j = "lower_leg_left"
    node = fleet.od_id[j]
    assert ctl.request("home", speed=3.0)["ok"]
    wait_phase(ctl, j, "to the", 40.0)
    t_end = time.monotonic() + 5.0            # on its way, past +1.0: the counts go
    while true_q(fleet, j) > 1.0 and time.monotonic() < t_end:
        time.sleep(0.002)
    fleet.od_inverted[node] = True
    st = wait_homing(ctl, 40.0)
    reason = st["estop_reason"]
    assert st["estopped"] and j in reason and "AWAY" in reason, reason
    assert "commutation" in reason and "odrive_calibrate" in reason, reason
    assert "park_reached" not in st["homing"]["results"][j]
    for k in OD:
        assert not st["joints"][k]["calibrated"], k
        assert fleet.od_state[fleet.od_id[k]] == AXIS_STATE_IDLE, k
    limits_back(fleet, OD)


def test_a_joint_late_to_straight_is_pushed_on_until_it_gets_there(
        service, fleet, fast, zero_mode, monkeypatch):
    """Caught for 0.5 s on its way to `straight`: still short after the settle, it is
    pushed on and gets there within HOMING_REACH_S. Nothing is reported, and the legs go
    limp once it is there, not at the deadline."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    monkeypatch.setattr(ms, "HOMING_REACH_S", 1.5)
    with_stops(fleet)
    j = "lower_leg_left"
    node = fleet.od_id[j]
    assert ctl.request("home", speed=3.0)["ok"]
    wait_phase(ctl, j, "to the", 40.0)
    fleet.od_catch[node] = {"raw": true_cal(j).to_raw(0.3), "hold_s": 0.5}
    st = wait_homing(ctl, 40.0)
    h = st["homing"]
    assert h["error"] is None and st["all_calibrated"], st["estop_reason"]
    assert fleet.od_catch[node] is None                      # it was caught, then let go
    for k in OD:
        r = h["results"][k]
        assert r["park_reached"] is True and "park_push_nm" not in r, k
        assert true_q(fleet, k) == pytest.approx(0.0, abs=0.02), k
    held = held_after_park(fleet, j)          # past the settle: it waited for the knee
    assert ms.HOMING_SETTLE_S + 0.1 < held < ms.HOMING_SETTLE_S + ms.HOMING_REACH_S - 0.3
    limits_back(fleet, OD)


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
    for j in FEET:                                  # both were moving
        assert not st["joints"][j]["calibrated"], j
    limits_back(fleet, FEET)
    time.sleep(0.05)
    for j in FEET:
        assert fleet.od_state[fleet.od_id[j]] == AXIS_STATE_IDLE, j


def test_home_refusals(service, fleet, fast, zero_mode):
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet, start_off=0.8)
    for args, why in (({"joints": ["lower_leg_left"]}, "together"),
                      ({"joints": ["hip_left"]}, "no homing stop"),
                      ({"current": 5.0}, "current"),
                      ({"speed": 0.0}, "speed"),
                      ({"zero": "yes"}, "true or false"),
                      ({"far": "yes"}, "true or false"),
                      ({"parallel": "yes"}, "true or false")):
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
    assert isinstance(fleet_config.HOMING_PARALLEL, bool)
    for j, tol in fleet_config.HOMING_RANGE_TOL_BY_JOINT.items():   # a homed joint,
        lo, hi = real2sim.stops()[j]                                  # well inside its
        assert j in fleet_config.HOMING_STOPS and 0 < tol < 0.25 * (hi - lo), j   # range
    od = {c.name: c for c in fleet_config.OD_JOINTS}
    for j, amps in fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT.items():   # a homed joint,
        assert j in fleet_config.HOMING_STOPS, j                          # a higher cap in
        assert fleet_config.HOMING_CURRENT_A < amps <= ms.HOMING_MAX_CURRENT_A, j   # the
        assert amps < od[j].current_limit, j                              # park, within the
        cap = amps * fleet_config.ODRIVE_TORQUE_CONSTANT * real2sim.gear_ratio(j)  # ceiling
        assert cap < 0.5 * fleet_config.DRIVE_TORQUE_LIMIT_NM[j], j


def plan(names, parallel):
    return ms._Homing(None, names, 1.5, 0.3, True, True, parallel)._plan()


def test_the_plan_side_by_side_and_one_at_a_time():
    """Side by side: by rank (a knee after its foot), the stages in lockstep, then one
    park; one at a time: HOMING_STOPS' order, each leg parked after its last joint."""
    fl, kl, fr, kr = OD
    assert plan(OD, True) == [("home", [fl, fr]), ("home", [kl, kr]),
                              ("park", [fl, kl, fr, kr])]
    assert plan(OD, False) == [("home", [fl]), ("home", [kl]), ("park", [fl, kl]),
                               ("home", [fr]), ("home", [kr]), ("park", [fr, kr])]
    assert plan([fl, kl, fr], True) == [("home", [fl, fr]), ("home", [kl]),
                                        ("park", [fl, kl, fr])]
    assert plan([fr, kr], True) == [("home", [fr]), ("home", [kr]), ("park", [fr, kr])]
    assert plan([fl, fr], True) == [("home", [fl, fr]), ("park", [fl, fr])]


def test_the_status_line_groups_the_joints_by_phase():
    h = ms._Homing(None, OD, 1.5, 0.3, True, True)
    assert h.report()["phase"] == "starting" and h.report()["joint"] is None
    h.phases.update({"foot_left": "to its hi stop", "foot_right": "to its hi stop"})
    rep = h.report()
    assert rep["phase"] == "foot_left, foot_right: to its hi stop"
    assert rep["joint"] == "foot_left, foot_right" and rep["parallel"] is True
    h.phases["foot_right"] = "at its hi stop"
    assert h.report()["phase"] == "foot_left: to its hi stop; foot_right: at its hi stop"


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
