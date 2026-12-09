"""
zmq_env.py — ZmqEnv(Env): the deployment backend over ZMQ.

Same Env interface as SimEnv, so the identical policy runner deploys unchanged:

    SUB  motor_states   latest-value   joint pos/vel [rad] + flags
    SUB  imu            latest-value   gyro + accel (+ quat / sim lin_vel)
    PUB  motor_commands @ 1/control_dt absolute position targets [rad]

Crucially, ZmqEnv does not know (or care) whether the other end is
motor_service.py + imu_service.py on the real robot or sim_service.py running
MuJoCo — same topics, same schemas, same timing. That is the whole point.

Refuses to run (loudly) when:
  * no motor_states / imu traffic within the reset timeout,
  * the service is not enabled (run tools/dodo_ctl.py enable first),
  * joints are not calibrated (ODrive homing; pass allow_uncalibrated=True to
    override on the bench),
  * the service e-stops mid-run,
  * the obs layout needs base_lin_vel but the stream doesn't provide it
    (hardware never does; only sim_service publishes ground-truth lin_vel),
  * the start pose lies outside a joint's command band (the service would clamp
    it and bend the pose),
  * the policy carries its PD gains (mjlab) and the service applies others (e.g.
    motor_service still at the bring-up's --gain-scale 0.3).

All policy knowledge (joint order, default pose, action scaling, obs assembly)
lives in the shared Env base (its PolicyContract) — this file only supplies raw
signals in policy order and publishes resolved position targets in wire order.

The start is tools/dodo_startup.py's: from the targets the service holds (not the
measured angles: under load a PD-held joint sags below its target, and commanding
the sagged angle drops the preload holding the robot up), a smoothstep ramp to the
policy's default pose at the control rate, a short settle, then the policy. For an
mjlab policy that pose is `home`, i.e. `dodo_startup.py --pose home --ramp 5`
with the policy taking over where dodo_startup would hold.

`start_pose` ramps to and holds another pose instead (a dodo_assets keyframe such as
`stand`, for a policy whose default pose can't stand under PD), and `takeover_s` then
blends the policy in: for its first takeover_s seconds the targets sent are the held
ones + smoothstep(t / takeover_s) * (the policy's - the held ones), so its first
targets don't jump the joints from the held pose to its own (HANDOFF log 2026-12-08).
The policy runs and observes throughout.
"""

from __future__ import annotations

import logging
import time
from typing import Dict, Mapping, Optional, Union

import numpy as np

import dodo_ipc as ipc
import real2sim
from rl_env import Env, ObsCfg, OBS_STAND, PolicyContract, projected_gravity_from_quat

log = logging.getLogger("zmq_env")


def takeover_targets(held: np.ndarray, policy: np.ndarray, k: int, n: int) -> np.ndarray:
    """The soft takeover's k-th target (k = 1..n): `held` (the targets held before the
    policy) + smoothstep(k / n) * (`policy` - `held`); from k = n on, the policy's."""
    s = min(1.0, max(0.0, k / n))
    return held + (3.0 * s * s - 2.0 * s * s * s) * (policy - held)


class ZmqEnv(Env):
    def __init__(self, obs_cfg: Union[ObsCfg, PolicyContract] = OBS_STAND,
                 command=(0.0, 0.0, 0.0),
                 control_dt: float = 0.02,
                 allow_uncalibrated: bool = False,
                 max_state_age_s: float = 0.25,
                 startup_ramp_s: float = 0.0,
                 disable_on_close: bool = True,
                 start_pose: Optional[Mapping[str, float]] = None,
                 takeover_s: float = 0.0):
        super().__init__(obs_cfg, command=command, control_dt=control_dt)
        self.allow_uncalibrated = allow_uncalibrated
        self.max_state_age_s = max_state_age_s
        # Pre-start routine: reset() slowly ramps the joints from wherever they
        # ARE (on the real robot: unparked just inside the safety band after the
        # boot pose) to the start pose (the policy's default pose unless
        # start_pose), publishing at the control rate the whole way — same
        # commander process, so the service's command watchdog stays fed and the
        # policy takes over with zero discontinuity (from another pose than its
        # own: blended in over takeover_s). 0 disables (sim tests; robot already
        # posed). run_policy defaults it ON for --backend zmq.
        self.startup_ramp_s = startup_ramp_s
        self.disable_on_close = disable_on_close

        # policy index -> wire index, by NAME: the S26 policies use the wire order
        # (identity), an mjlab policy dodo_assets' MJCF order (right leg first).
        unknown = [j for j in self.joint_order if j not in ipc.JOINT_INDEX]
        if unknown or len(self.joint_order) != ipc.N_JOINTS:
            raise ValueError(f"policy joints {self.joint_order} don't match the wire's "
                             f"{ipc.JOINT_ORDER}")
        self._wire_idx = np.array([ipc.JOINT_INDEX[j] for j in self.joint_order])
        # The pose the startup ramp goes to and hold_start_pose holds (wire order): the
        # policy's default pose, or start_pose ({joint: rad}, every joint).
        self._start_wire = np.full(ipc.N_JOINTS, ipc.NO_COMMAND, dtype=np.float32)
        self._start_wire[self._wire_idx] = self.default_pos
        if start_pose is not None:
            if set(start_pose) != set(ipc.JOINT_ORDER):
                raise ValueError(f"start_pose has joints {sorted(start_pose)}, the wire "
                                 f"{sorted(ipc.JOINT_ORDER)}")
            for j, q in start_pose.items():
                self._start_wire[ipc.JOINT_INDEX[j]] = float(q)
        if takeover_s < 0.0:
            raise ValueError(f"takeover_s {takeover_s} < 0")
        self.takeover_s = takeover_s
        self._held: Optional[np.ndarray] = None       # wire targets last sent before the policy
        self._takeover = None                         # (held, k, n) while blending
        # Peak |joint velocity| and |torque| per joint since the policy took over (the
        # end of reset): what motor_service's over-speed e-stop and torque idle see.
        self.stats: Dict[str, Dict[str, float]] = {}

        self._state_sub = ipc.Subscriber(ipc.TOPIC_MOTOR_STATES, conflate=True)
        self._imu_sub = ipc.Subscriber(ipc.TOPIC_IMU, conflate=True)
        self._cmd_pub = ipc.Publisher(ipc.TOPIC_MOTOR_COMMANDS)

        self._states: Optional[ipc.MotorStates] = None
        self._imu: Optional[ipc.ImuSample] = None
        # Arrival stamps on OUR clock (works cross-host, unlike msg.t_mono_ns).
        self._states_t = 0.0
        self._imu_t = 0.0

        self._loop = ipc.RateLoop(1.0 / control_dt, name="zmq_env")

    # ---- plumbing ----
    def _poll(self) -> None:
        m = self._state_sub.latest()
        if m is not None:
            self._states = m
            self._states_t = time.monotonic()
        m = self._imu_sub.latest()
        if m is not None:
            self._imu = m
            self._imu_t = time.monotonic()

    def _check_health(self) -> None:
        # NOTE: staleness is measured at drain time (arrival stamps are taken
        # when latest() is called), so one message parked in the conflated
        # queue can defer dead-stream detection by exactly one control step —
        # under continuous 50 Hz stepping that's 20 ms, which is fine.
        now = time.monotonic()
        if self._states is None or now - self._states_t > self.max_state_age_s:
            age = float("inf") if self._states is None else now - self._states_t
            raise RuntimeError(
                f"motor_states stale ({age:.2f}s > {self.max_state_age_s}s) — "
                f"is motor_service/sim_service still running?")
        if self._states.estopped:
            raise RuntimeError(
                "motor service is E-STOPPED — check its log for the reason, fix "
                "the cause, then tools/dodo_ctl.py estop_reset + enable")
        if self._imu is None or now - self._imu_t > self.max_state_age_s:
            age = float("inf") if self._imu is None else now - self._imu_t
            raise RuntimeError(
                f"imu stale ({age:.2f}s > {self.max_state_age_s}s) — "
                f"is imu_service/sim_service still running?")

    # ---- Env backend hooks ----
    def _read_signals(self) -> Dict[str, np.ndarray]:
        self._poll()
        self._check_health()
        st, imu = self._states, self._imu

        pos_wire = np.asarray(st.pos, dtype=np.float32)
        vel_wire = np.asarray(st.vel, dtype=np.float32)
        joint_pos = pos_wire[self._wire_idx]
        joint_vel = vel_wire[self._wire_idx]

        if imu.quat_valid:
            proj_g = projected_gravity_from_quat(imu.quat)
        else:
            a = np.asarray(imu.accel, dtype=np.float32)
            n = float(np.linalg.norm(a))
            # quasi-static fallback: gravity direction from the accelerometer
            proj_g = (-a / n) if n > 1e-3 else np.array([0, 0, -1], dtype=np.float32)

        lin_vel = (np.asarray(imu.lin_vel, dtype=np.float32) if imu.lin_vel_valid
                   else np.zeros(3, dtype=np.float32))

        self._update_stats(np.asarray(st.vel, dtype=np.float64),
                           np.asarray(st.torque, dtype=np.float64))

        return {
            "base_lin_vel": lin_vel,
            "base_ang_vel": np.asarray(imu.gyro, dtype=np.float32),
            "projected_gravity": proj_g.astype(np.float32),
            "joint_pos": joint_pos.astype(np.float32),
            "joint_vel": joint_vel.astype(np.float32),
        }

    def _update_stats(self, vel_wire: np.ndarray, tau_wire: np.ndarray) -> None:
        if not self.stats:
            return
        for k, j in enumerate(ipc.JOINT_ORDER):
            for key, v in (("max_abs_vel", vel_wire[k]), ("max_abs_torque", tau_wire[k])):
                if np.isfinite(v):
                    self.stats[key][j] = max(self.stats[key][j], abs(float(v)))

    def _reset_stats(self) -> None:
        self.stats = {key: {j: 0.0 for j in ipc.JOINT_ORDER}
                      for key in ("max_abs_vel", "max_abs_torque")}

    def _apply_and_advance(self, targets: np.ndarray) -> None:
        if self._takeover is not None:
            held, k, n = self._takeover
            targets = takeover_targets(held, np.asarray(targets, dtype=np.float32), k, n)
            self._takeover = (held, k + 1, n) if k < n else None
        wire = np.full(ipc.N_JOINTS, ipc.NO_COMMAND, dtype=np.float32)
        wire[self._wire_idx] = targets
        self._cmd_pub.send(ipc.MotorCommands(target_pos=[float(x) for x in wire]))
        self._loop.sleep()          # absolute-deadline pacing at 1/control_dt

    def _reset_backend(self) -> None:
        # Wait for live streams so the first observation is real.
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            self._poll()
            if self._states is not None and self._imu is not None:
                break
            time.sleep(0.05)
        if self._states is None:
            raise RuntimeError("no motor_states within 5s — start motor_service "
                               "or sim_service first")
        if self._imu is None:
            raise RuntimeError("no imu within 5s — start imu_service or "
                               "sim_service first")

        # Settle briefly and re-poll so the flag checks below act on a message
        # published AFTER any just-issued ctl command (enable/disable both
        # propagate through the state stream, not the ctl reply).
        time.sleep(0.1)
        self._poll()

        if self._states.estopped:
            raise RuntimeError("service is e-stopped — tools/dodo_ctl.py "
                               "estop_reset, then enable")
        if not self._states.enabled:
            raise RuntimeError("motors not enabled — tools/dodo_ctl.py enable "
                               "(after set_zero if needed)")
        if not self._states.all_calibrated:
            if self.allow_uncalibrated:
                log.warning("running UNCALIBRATED (positions may be wrong) — "
                            "bench only!")
            else:
                raise RuntimeError(
                    "joints not calibrated (ODrive zeros unset). Put the knees and "
                    "ankles in a reference pose (legs hanging straight), then "
                    "tools/dodo_ctl.py calibrate --pose straight, then enable. "
                    "(allow_uncalibrated=True to override on the bench.)")
        if self.contract.needs_lin_vel and not self._imu.lin_vel_valid:
            raise RuntimeError(
                "this obs layout needs base_lin_vel, which only sim_service "
                "provides — a 'flat' policy cannot run on the real robot "
                "(use --task stand).")

        # The service's status (held targets, gains, bands), when anything needs it.
        need = (self.startup_ramp_s > 0.0 or self.takeover_s > 0.0
                or self.contract.stiffness is not None)
        joints = self._service_status().get("joints", {}) if need else {}
        self._check_gains(joints)
        self._held = None
        if self.startup_ramp_s > 0.0:
            self._startup_ramp(joints)
        self._policy_starts(joints)

    def _check_gains(self, joints: dict) -> None:
        """Refuse a policy that carries its PD gains (an mjlab contract) when the service
        reports others (status kp/kd per joint): it was trained with its own."""
        c = self.contract
        if c.stiffness is None or c.damping is None:
            return
        bad = []
        for j, kp, kd in zip(self.joint_order, c.stiffness, c.damping):
            s = joints.get(j, {})
            if s.get("kp") is None or s.get("kd") is None:
                continue
            if abs(s["kp"] - kp) > 0.02 * kp + 0.01 or abs(s["kd"] - kd) > 0.02 * kd + 0.002:
                bad.append(f"{j} kp {s['kp']:g} / kd {s['kd']:g} (policy {kp:g} / {kd:g})")
        if bad:
            raise RuntimeError(
                "the service's PD gains aren't the policy's: " + "; ".join(bad)
                + ". On the robot: tools/dodo_ctl.py gains --arg scale=1.0 (motor_service "
                "at fleet_config's gains, its default --gain-scale 1)")

    def _service_targets(self, joints: dict) -> np.ndarray:
        """Wire order: each joint's held target (status `target_rad`), else its measured
        angle. Not the measured angles alone: under load a PD-held joint sags below its
        target, and commanding the sagged angle drops the preload holding the robot up."""
        q = np.asarray(self._states.pos, dtype=np.float32).copy()
        for i, name in enumerate(ipc.JOINT_ORDER):
            t = joints.get(name, {}).get("target_rad")
            if t is not None:
                q[i] = float(t)
        return q

    def _policy_starts(self, joints: Optional[dict] = None) -> None:
        """The policy takes over from here: its stats start, and with takeover_s its
        targets are blended in from the ones held now (the last sent, else the
        service's)."""
        self._reset_stats()
        self._takeover = None
        if self.takeover_s > 0.0:
            held = self._held
            if held is None:
                if joints is None:
                    joints = self._service_status().get("joints", {})
                held = self._service_targets(joints)
            n = max(1, int(round(self.takeover_s / self.control_dt)))
            self._takeover = (held[self._wire_idx].astype(np.float32), 1, n)

    def _service_status(self) -> dict:
        """ctl `status`, or {} if the service doesn't answer (old services, tests)."""
        try:
            ctl = ipc.CtlClient()
            try:
                return ctl.request("status", timeout_s=1.0)
            finally:
                ctl.close()
        except Exception as e:
            log.warning("no ctl status (%s): starting from the measured angles, gains "
                        "unchecked", e)
            return {}

    def _startup_ramp(self, joints: dict) -> None:
        """Pre-start routine (tools/dodo_startup.py's ramp): smoothstep every joint
        from the target the service holds (else its measured angle) to the start pose
        (the policy's default pose unless start_pose) over startup_ramp_s, then settle.
        Refused before anything moves if that pose leaves a joint's command band.
        Health-checked each step, so an e-stop mid-ramp aborts loudly."""
        q0 = self._service_targets(joints)
        q1 = self._start_wire.copy()
        bad = []
        for i, name in enumerate(ipc.JOINT_ORDER):
            band = joints.get(name, {}).get("band_rad") or real2sim.command_band(name)
            if band is not None and not band[0] <= q1[i] <= band[1]:
                bad.append(f"{name} {q1[i]:+.3f} rad, band [{band[0]:+.3f}, {band[1]:+.3f}]")
        if bad:
            raise RuntimeError("the start pose leaves the command band (the service "
                               "would clamp it); nothing moved: " + "; ".join(bad))
        n = max(1, int(round(self.startup_ramp_s / self.control_dt)))
        settle = max(1, int(round(0.3 / self.control_dt)))
        log.info("startup ramp: %.1fs to the start pose (max travel %.2f rad)",
                 self.startup_ramp_s, float(np.max(np.abs(q1 - q0))))
        for k in range(n + settle + 1):
            s = min(1.0, k / n)
            alpha = 3.0 * s * s - 2.0 * s * s * s
            wire = q0 + alpha * (q1 - q0)
            self._cmd_pub.send(ipc.MotorCommands(target_pos=[float(x) for x in wire]))
            self._held = wire
            self._loop.sleep()
            self._poll()
            self._check_health()
        err = np.abs(np.asarray(self._states.pos, dtype=np.float32) - q1)
        log.info("startup ramp done (max tracking error %.3f rad)", float(np.max(err)))

    def hold_start_pose(self, seconds: float = float("inf"), on_tick=None,
                        until=None) -> None:
        """tools/dodo_startup.py's `hold`: keep commanding the start pose (the policy's
        default pose unless start_pose) at the control rate (the service's command
        watchdog stays fed), e.g. after reset() while the gantry lowers the robot.
        Ends after `seconds` or once until() returns True; on_tick(k) is called every
        tick. Call before the first step(): the policy's clock, stats and takeover
        start after it."""
        wire = self._start_wire.copy()
        k = 0
        while k * self.control_dt < seconds - 1e-9:
            self._cmd_pub.send(ipc.MotorCommands(target_pos=[float(x) for x in wire]))
            self._held = wire
            if on_tick is not None:
                on_tick(k)
            self._loop.sleep()
            self._poll()
            self._check_health()
            k += 1
            if until is not None and until():
                break
        self._policy_starts()

    def close(self) -> None:
        log.info(self._loop.stats_str())
        if self.disable_on_close and self._states is not None and self._states.estopped:
            # After an e-stop the service owns the motors: it damps the joints
            # (motor_service.ESTOP_DAMP_S), then disables them itself. A disable here,
            # a few ms after the e-stop, would end that damping and drop the robot limp.
            log.info("service e-stopped: not disabling (it damps the joints, then "
                     "disables them itself)")
        elif self.disable_on_close:
            # The commander is going away; without this the service's command
            # watchdog would e-stop 0.5 s later. An explicit disable is the
            # clean end of a session (motors limp — catch the robot).
            try:
                ctl = ipc.CtlClient()
                ctl.request("disable", timeout_s=0.5)
                ctl.close()
                log.info("motors disabled (session over)")
            except Exception as e:
                log.warning("could not disable on close (%s) — the service's "
                            "watchdog will e-stop instead", e)
        for s in (self._state_sub, self._imu_sub, self._cmd_pub):
            try:
                s.close()
            except Exception:
                pass
