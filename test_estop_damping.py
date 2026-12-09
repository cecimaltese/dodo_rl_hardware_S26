"""
test_estop_damping.py — an e-stop while enabled brakes the robot before it goes limp.

2026-12-09 (user): an e-stop disabled every motor at once, and the robot dropped
limp: hard falls. Now, while enabled, every drive still in its loop becomes a PD
with kp 0 and its kd for motor_service.ESTOP_DAMP_S, then the fleet goes limp as
before. A joint the damping doesn't brake (a runaway, still too fast, silent,
faulted) makes it limp at once.

No hardware: the REAL MotorService on test_motor_watchdog's FakeFleet, whose
Damiaos record every MIT frame (pos, kp, kd) and whose ODrives record their gains
and axis state.
"""
from __future__ import annotations

import time

import pytest

import fleet_config
import motor_service as ms
import real2sim
from odrive_can_joint import AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE
from test_motor_homing import (fast, wait_homing, wait_phase, with_stops,  # noqa: F401
                               zero_mode)
from test_motor_watchdog import (enabled, fleet, isolated_ports, service,  # noqa: F401
                                 status, wait_for)

DAMP_S = 1.0     # ms.ESTOP_DAMP_S in these tests (3 s on the robot)


@pytest.fixture(autouse=True)
def short_damping(monkeypatch):
    monkeypatch.setattr(ms, "ESTOP_DAMP_S", DAMP_S)


def overspeed(fleet, joint: str, rad_s: float) -> None:
    """An ODrive joint reports this speed (its encoder estimate, motor turns/s)."""
    fleet.od_vel[fleet.od_id[joint]] = rad_s / real2sim.rad_per_native(joint)


def estopped(ctl, timeout_s: float = 1.0) -> dict:
    return wait_for(lambda: (s := status(ctl))["estopped"] and s, timeout_s, "the e-stop")


def damping_gains(joint: str) -> list:
    """What an ODrive is told for the damping: pos_gain 0, its full kd, no integrator."""
    kd = fleet_config.JOINT_KD[fleet_config.joint_group(joint)]
    return list(real2sim.odrive_gains(joint, 0.0, kd))


def test_estop_while_enabled_damps_then_goes_limp(service, fleet):
    _, ctl = service
    enabled(ctl, fleet)
    overspeed(fleet, "foot_right", 7.0)                  # over the 5.4 rad/s e-stop
    st = estopped(ctl)
    t_estop = time.monotonic()
    overspeed(fleet, "foot_right", 0.0)                  # ... and braked
    assert "foot_right velocity" in st["estop_reason"]
    assert not st["enabled"]
    assert st["estop_damping"] is not None
    assert sorted(st["estop_damping"]["joints"]) == sorted(st["joints"])

    time.sleep(0.2)
    for c in fleet_config.DM_JOINTS:
        assert fleet.dm_enabled[c.motor_id], c.name      # still in its loop ...
        _, kp, kd = fleet.dm_cmd[c.motor_id]             # ... damping, no stiffness
        assert kp == 0.0, (c.name, kp)
        assert kd == pytest.approx(fleet_config.JOINT_KD[fleet_config.joint_group(c.name)],
                                   abs=3e-3), c.name
    for c in fleet_config.OD_JOINTS:
        assert fleet.od_state[c.node_id] == AXIS_STATE_CLOSED_LOOP_CONTROL, c.name
        assert fleet.od_gains[c.node_id] == pytest.approx(damping_gains(c.name)), c.name

    st = wait_for(lambda: (s := status(ctl))["estop_damping"] is None and s,
                  DAMP_S + 0.5, "the end of the damping")
    assert time.monotonic() - t_estop > DAMP_S - 0.25, "the damping ended early"
    assert st["estopped"] and "foot_right velocity" in st["estop_reason"]   # latched
    time.sleep(0.1)
    assert not any(fleet.dm_enabled.values()), "the Damiaos must be disabled after it"
    for c in fleet_config.OD_JOINTS:
        assert fleet.od_state[c.node_id] == AXIS_STATE_IDLE, c.name
        # back at the PD's gains in the drive's RAM: nothing finds it left at kp 0
        g = fleet_config.joint_group(c.name)
        assert fleet.od_gains[c.node_id] == pytest.approx(list(real2sim.odrive_gains(
            c.name, fleet_config.JOINT_KP[g], fleet_config.JOINT_KD[g]))), c.name


def test_estop_while_disabled_is_limp_at_once(service, fleet):
    """Disabled (idle, homing) there's no robot to brake: no drive is told anything
    but IDLE, none is enabled for it."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    assert ctl.request("calibrate", pose="straight")["ok"]
    fleet.od_alive[fleet.od_id["lower_leg_left"]] = False
    st = estopped(ctl, ms.FB_WATCHDOG_S + 1.0)
    assert st["estop_damping"] is None
    time.sleep(0.2)
    assert not any(fleet.dm_enabled.values())
    assert not fleet.dm_cmd, "no MIT frame (damping or else) to a disabled fleet"
    assert all(g[0] != 0.0 for g in fleet.od_gains.values()), fleet.od_gains


def test_a_runaway_goes_limp_at_once(service, fleet):
    """Over 2 x the e-stop speed the joint isn't braked (a slipped encoder or wrong
    commutation, which damping would feed): limp at once, no damping."""
    _, ctl = service
    enabled(ctl, fleet)
    overspeed(fleet, "lower_leg_left", 2.2 * ms.SAFETY_FACTOR * ms.JOINT_VEL_LIMIT_RAD)
    st = estopped(ctl)
    st = wait_for(lambda: (s := status(ctl))["estop_damping"] is None and s, 0.3,
                  "limp at once")
    time.sleep(0.1)
    assert not any(fleet.dm_enabled.values())
    assert all(fleet.od_state[c.node_id] == AXIS_STATE_IDLE for c in fleet_config.OD_JOINTS)


def test_a_joint_not_slowing_down_ends_the_damping(service, fleet):
    _, ctl = service
    enabled(ctl, fleet)
    overspeed(fleet, "lower_leg_right", 7.0)            # and it stays that fast
    estopped(ctl)
    t0 = time.monotonic()
    wait_for(lambda: status(ctl)["estop_damping"] is None, DAMP_S, "the damping to give up")
    took = time.monotonic() - t0
    assert ms.ESTOP_DAMP_SLOW_S - 0.15 < took < DAMP_S - 0.1, took
    time.sleep(0.1)
    assert all(fleet.od_state[c.node_id] == AXIS_STATE_IDLE for c in fleet_config.OD_JOINTS)


def test_a_faulted_drive_is_disabled_the_others_damped(service, fleet):
    _, ctl = service
    enabled(ctl, fleet)
    bad = fleet.od_id["foot_left"]
    fleet.od_err[bad] = 0x1000                           # CURRENT_LIMIT_VIOLATION
    st = estopped(ctl)
    assert "foot_left reported fault" in st["estop_reason"]
    assert "foot_left" not in st["estop_damping"]["joints"]
    assert len(st["estop_damping"]["joints"]) == len(st["joints"]) - 1
    time.sleep(0.2)
    assert fleet.od_state[bad] == AXIS_STATE_IDLE
    other = fleet.od_id["foot_right"]
    assert fleet.od_state[other] == AXIS_STATE_CLOSED_LOOP_CONTROL
    assert fleet.od_gains[other] == pytest.approx(damping_gains("foot_right"))


def test_disable_and_estop_reset_end_the_damping_now(service, fleet):
    _, ctl = service
    enabled(ctl, fleet)
    overspeed(fleet, "foot_right", 7.0)
    estopped(ctl)
    overspeed(fleet, "foot_right", 0.0)
    rep = ctl.request("calibrate", pose="straight")
    assert not rep["ok"] and "damps" in rep["error"]
    assert ctl.request("disable")["ok"]
    st = status(ctl)
    assert st["estop_damping"] is None and st["estopped"]
    time.sleep(0.1)
    assert not any(fleet.dm_enabled.values())
    assert all(fleet.od_state[c.node_id] == AXIS_STATE_IDLE for c in fleet_config.OD_JOINTS)

    assert ctl.request("estop_reset")["ok"]               # the other way out
    time.sleep(ms.STARTUP_GRACE_S + 0.1)
    enabled(ctl, fleet, settle_s=0.0)
    overspeed(fleet, "foot_right", 7.0)
    estopped(ctl, ms.STARTUP_GRACE_S + 1.0)
    overspeed(fleet, "foot_right", 0.0)
    assert status(ctl)["estop_damping"] is not None
    assert ctl.request("estop_reset")["ok"]
    st = status(ctl)
    assert st["estop_damping"] is None and not st["estopped"]
    time.sleep(0.1)
    assert not any(fleet.dm_enabled.values())


def test_an_estop_during_homing_is_limp_at_once(service, fleet, fast, zero_mode, caplog):
    """Homing runs with the fleet disabled, its joints in closed loop under a current
    cap: an abort there (a runaway, a false stop) isn't a falling robot. No damping:
    every drive IDLE, its limits back, as before."""
    _, ctl = service
    time.sleep(ms.STARTUP_GRACE_S)
    with_stops(fleet, start_off=0.6)
    assert ctl.request("home", speed=3.0)["ok"]
    wait_phase(ctl, "lower_leg_left", "to its")
    fleet.od_err[fleet.od_id["lower_leg_left"]] = 0x1000      # CURRENT_LIMIT_VIOLATION
    st = wait_homing(ctl)
    assert st["estopped"] and st["estop_damping"] is None, st["estop_damping"]
    time.sleep(0.1)
    assert all(fleet.od_state[c.node_id] == AXIS_STATE_IDLE for c in fleet_config.OD_JOINTS)
    assert all(g[0] != 0.0 for g in fleet.od_gains.values()), fleet.od_gains
    # (damping started there would end itself within a tick, as homing idles its
    # drives: the log is what shows it never started)
    assert "E-STOP: homing" in caplog.text and "Disabling all motors" in caplog.text
    assert "Damping" not in caplog.text, caplog.text


def test_a_policy_run_ending_on_the_estop_leaves_the_damping_alone(service, fleet):
    """run_policy / sim2sim close their ZmqEnv when the e-stop stops them, a few ms in.
    Its disable-on-close would end the damping at once (the robot limp): after an
    e-stop it isn't sent; the service disables the motors itself when the damping is
    over. Without an e-stop it still is (the clean end of a session)."""
    import dodo_ipc as ipc
    from zmq_env import ZmqEnv

    def closing_env(global_flags: int) -> ZmqEnv:
        env = ZmqEnv.__new__(ZmqEnv)                  # just what close() uses
        env._loop = ipc.RateLoop(50.0, name="test")
        env.disable_on_close = True
        env._states = ipc.MotorStates(pos=[0.0] * ipc.N_JOINTS, vel=[0.0] * ipc.N_JOINTS,
                                      torque=[0.0] * ipc.N_JOINTS,
                                      joint_flags=[0] * ipc.N_JOINTS,
                                      global_flags=global_flags)
        env._state_sub = env._imu_sub = env._cmd_pub = None   # (close() skips them)
        return env

    _, ctl = service
    enabled(ctl, fleet)
    overspeed(fleet, "foot_right", 7.0)
    estopped(ctl)
    overspeed(fleet, "foot_right", 0.0)
    closing_env(ipc.GF_ESTOPPED | ipc.GF_ALL_CALIBRATED).close()
    time.sleep(0.1)
    assert status(ctl)["estop_damping"] is not None, "closing the env ended the damping"
    assert all(fleet.dm_enabled.values())

    assert ctl.request("estop_reset")["ok"]
    time.sleep(ms.STARTUP_GRACE_S + 0.1)
    enabled(ctl, fleet, settle_s=0.0)
    closing_env(ipc.GF_ENABLED | ipc.GF_ALL_CALIBRATED).close()
    st = wait_for(lambda: (s := status(ctl)) and not s["enabled"] and s, 1.0,
                  "the clean end's disable")
    assert not st["estopped"]
