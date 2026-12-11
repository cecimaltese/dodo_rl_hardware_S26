"""
motor_service.py — the dodo motor fleet as a pure-ZMQ service.

Owns the WHOLE motor fleet (Damiao + ODrive) behind one motor-type-agnostic
interface:

    PUB  motor_states    @ rate_hz (200 Hz)  pos/vel/torque [rad, rad/s, Nm]
                                             + per-joint & global flags
    SUB  motor_commands  latest-value        absolute position targets [rad],
                                             NaN = leave that joint alone
    REP  ctl             on demand           status / calibrate / home / enable /
                                             disable / gains / estop_reset

This is a *pure* control service: it knows nothing about the policy (joint
order on the wire is dodo_ipc.JOINT_ORDER; default pose / action scaling live
in the Env layer). The wire is in JOINT units, the sim's: radians as in the
URDF, rad/s, joint Nm. Every joint goes through its MEASURED calibration
(real2sim.JointCal from joint_calib.py: sign, zero, gear ratio) into its motor's
native units (Damiao rad at the output, ODrive MOTOR turns), and nothing native
ever reaches the wire.

Design choices (all deliberate):
  * NO auto-enable at startup. Bring-up is explicit via tools/dodo_ctl.py:
        status → calibrate → enable            (normal startup, see below)
  * States keep publishing after an e-stop (with the ESTOPPED flag set) so
    consumers see WHY the robot stopped instead of a silent stream.
  * Per-joint `calibrated` flag on the wire: a Damiao keeps its measured zero
    (joint_calib.py) across power cycles → calibrated from boot; an ODrive's
    position is turns-since-boot → calibrated by ctl `calibrate` (below).
  * `enable` is BUMPLESS and fail-closed: it refuses unless every joint is
    calibrated, has measured stops and talks; sets the PD gains (Damiao: in
    every MIT frame; ODrive: over CAN); presets every setpoint to the measured
    position (so nothing jumps when the loops close), then slowly "unparks"
    joints outside the command band to its edge.
  * PD gains: fleet_config.JOINT_KP/JOINT_KD (the PD stand's, = dodo_assets'
    scene.xml), times --gain-scale / ctl `gains` (kp x s, kd x sqrt s).

ODrive drive calibration, once per power-up: the drives forget their motor/encoder
calibration when switched off and REFUSE closed loop until it's redone (heartbeat
procedure_result NOT_CALIBRATED). ctl `odrive_calibrate` runs it over CAN, legs
hanging free: each knee/ankle motor beeps, then turns a fraction of a turn and back
(measured 2026-11-05: ankles 8 deg; the right knee 16 deg, ending ~7 deg off, as its
encoder also searches its index). It voids the joint calibration below; redo that
after, legs straightened by hand. ~16 s.
`enable` checks every ODrive actually reaches closed loop, and an ODrive that leaves
it while enabled is an e-stop.

Joint calibration per session, two ways (the Damiaos keep their measured zeros):
  * a reference pose: put the knees and ankles in one (fleet_config.REFERENCE_POSES:
    `straight` = legs hanging straight on the gantry, by eye; `sit` = knees and
    ankles folded against their hard stops, refused for now:
    BLOCKED_REFERENCE_POSES), then ctl `calibrate pose=straight` maps each
    ODrive's current reading onto that angle. A pose's "lo"/"hi" is the joint's
    measured stop, the very value the clamps and the over-travel check use.
  * homing: ctl `home` drives each knee/ankle into its hard stop with the drive's
    current capped (fleet_config.HOMING_*), so the push can't exceed ~1 Nm whatever
    the setpoint, and takes its zero from there (the stop reads its measured angle);
    then into its other stop, the range checked, both stops becoming this session's
    limits; then parks the legs straight and limp (a joint short of `straight` is
    reported and left uncalibrated; one moving away from it, a broken commutation,
    aborts). Both legs at once (feet, then
    knees; fleet_config.HOMING_PARALLEL), or one joint at a time (parallel=false).
    Until the stops' angles are re-measured (fleet_config.HOMING_SETS_ZERO) it only
    measures them in the frame `calibrate` gave (zero=false). See _Homing.
  * both only while DISABLED. Check the result with visualize_hardware.py BEFORE
    starting the service, or `status` after.

Safety layer:
  * position commands clamped STOP_MARGIN_RAD inside the measured stops, in
    joint radians (real2sim.command_band)
  * |joint torque| > 0.8 × rated  → that ONE motor to IDLE (professor's spec;
    ODrive torque converted to the joint, fleet_config.ODRIVE_TORQUE_IS_MOTOR_SIDE)
  * motor fault / over-speed / measured over-travel / silent feedback /
    stalled command stream → full e-stop, latched until ctl estop_reset. While
    enabled, the joints are first DAMPED for ESTOP_DAMP_S (kp 0, their kd: a
    falling robot is braked, not dropped), then all motors disabled; a joint the
    damping doesn't brake (runaway, silent, faulted) disables them at once.
    Disabled (idle, homing): all motors disabled at once. ctl `disable` ends the
    damping at once, so clients don't send it after an e-stop (ZmqEnv.close,
    dodo_startup): the service disables the motors when the damping is over.
  * "feedback" always means FRESH feedback (younger than FEEDBACK_FRESH_S):
    both drivers cache their last frame forever, so a joint that stopped
    talking would otherwise look alive with frozen numbers. Silent means: an
    ODrive that has ever streamed (they stream whether enabled or not), or a
    Damiao while the fleet is enabled (they only answer the frames the loop
    sends every tick). A silent ODrive also loses its calibration — if it
    rebooted, its encoder re-zeroed.

Fleet, buses, gains and reference poses come from fleet_config.py, the measured
calibration and stops from joint_calib.py (through real2sim); nothing about the
robot is configured here.

CAN topology: two buses, one USB-CAN adapter each (Damiao on DM_CHANNEL, ODrive
on OD_CHANNEL; stable names from the udev rule, see fleet_config.py). Both types
can share one bus (pass the same channel twice) — then the Damiao socket gets
filtered, and the ODrive node ids must stay out of the Damiao id windows.
The buses come up at 1 Mbit when the adapters appear (setup/99-dodo-can.rules);
by hand:
    sudo ip link set can_dm up type can bitrate 1000000
    sudo ip link set can_od up type can bitrate 1000000

Run (robot):
    python3 motor_service.py                    # full 8-joint fleet
    python3 motor_service.py --gain-scale 0.3   # soft PD for first tests
    python3 motor_service.py --only hip_left,lower_leg_left   # bench subset
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import math
import threading
import time
from typing import Dict, List, Optional, Tuple, Union

import can
from damiao_motor import DaMiaoController

import dodo_ipc as ipc
import real2sim
from damiao_joint import DamiaoJoint
from odrive_can_joint import (AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE,
                              PROCEDURE_NOT_CALIBRATED,
                              PROCEDURE_PHASE_RESISTANCE_OUT_OF_RANGE, OdriveCanJoint,
                              axis_state_name, error_names, procedure_result_name)
from fleet_config import (DM_JOINTS, OD_JOINTS, DM_CHANNEL, OD_CHANNEL, BUSTYPE,
                          RATED_TORQUE_NM, JOINT_VEL_LIMIT_RAD, REFERENCE_POSES,
                          BLOCKED_REFERENCE_POSES,
                          FEEDBACK_FRESH_S, JOINT_KP, JOINT_KD, joint_group,
                          ODRIVE_TORQUE_IS_MOTOR_SIDE, ODRIVE_TORQUE_CONSTANT,
                          STOP_MARGIN_RAD, HOMING_STOPS, HOMING_AFTER,
                          HOMING_CURRENT_A, HOMING_SPEED_RAD_S, HOMING_PARK_POSE,
                          HOMING_SETS_ZERO, HOMING_FAR_STOPS, HOMING_PARALLEL,
                          HOMING_RANGE_TOL_BY_JOINT, HOMING_PARK_CURRENT_A_BY_JOINT)

log = logging.getLogger("motor_service")

DM_REGISTER_ID = 0x7FF  # Damiao register read/write reply arbitration id

# --- Safety factors / thresholds -----------------------------------------------
SAFETY_FACTOR = 0.9          # margin applied to the velocity limit
TORQUE_IDLE_FACTOR = 0.8     # |torque| > 0.8 * rated  ->  that motor goes to IDLE
CMD_WATCHDOG_S = 0.5         # once commands stream (while enabled), a gap -> e-stop
FB_WATCHDOG_S = 0.5          # a joint that should be reporting goes silent -> e-stop
POS_OVERTRAVEL_MARGIN = 0.10 # rad past a measured stop -> e-stop
STARTUP_GRACE_S = 1.0        # ignore safety trips for the first second
UNPARK_DURATION_S = 1.5      # slow move from outside the command band to its edge at enable
MAX_GAIN_SCALE = 1.0         # ctl `gains`: never stiffer than fleet_config's
CLOSED_LOOP_TIMEOUT_S = 1.0  # enable: every ODrive must REPORT closed loop by then
                             # (heartbeats are 10-100 Hz) or the fleet is disabled again
# E-stop while ENABLED (2026-12-09, user): the robot isn't dropped limp at once (hard
# falls) but braked: every drive still in its loop becomes a PD with kp 0 and its own
# kd (fleet_config's, full scale) for ESTOP_DAMP_S. It holds no position, so a falling
# robot comes down damped. Then the whole fleet goes limp, as an e-stop always did. A
# damped joint that isn't being braked ends the damping at once (limp): faster than
# ESTOP_RUNAWAY_FACTOR x its e-stop speed, or still over that speed ESTOP_DAMP_SLOW_S
# in (a runaway: slipped encoder counts, wrong commutation, which damping would feed),
# silent, faulted, or an ODrive out of closed loop. Disabled (idle, homing) an e-stop
# is limp at once; ctl `disable` / `estop_reset` and shutdown end the damping too.
ESTOP_DAMP_S = 3.0
ESTOP_RUNAWAY_FACTOR = 2.0
ESTOP_DAMP_SLOW_S = 0.5
ESTOP_DAMP_GAINS_EVERY_S = 0.1  # the ODrives' damping gains re-sent this often: a lost
                                # frame would leave a drive holding its last target
# The kernel's CAN transmit queue, per interface [frames]: `enable` sends ~24 frames to
# the ODrives at once, more than the 10 a freshly plugged adapter comes back with
# (2026-12-10: ENOBUFS mid-enable after a USB replug). setup/99-dodo-can.rules sets
# 1000 at plug-in; below this the service warns at startup and refuses `enable`.
MIN_TX_QUEUE = 100


def _send_retrying(send, what: str, tries: int = 25, wait_s: float = 0.002) -> bool:
    """send() until it goes out, at most `tries` times `wait_s` apart (a full transmit
    queue drains in ~1 ms per 8 frames; a dead bus never does). False, logged, if it
    never went out."""
    for _ in range(tries):
        try:
            send()
            return True
        except Exception as e:
            err = e
            time.sleep(wait_s)
    log.error("%s failed %d times: %s", what, tries, err)
    return False


def tx_queue_len(channel: str) -> Optional[int]:
    """A SocketCAN interface's transmit queue length [frames], from sysfs; None if no
    such interface exists (python-can's virtual bus in the tests)."""
    try:
        with open(f"/sys/class/net/{channel}/tx_queue_len") as f:
            return int(f.read())
    except (OSError, ValueError):
        return None

# --- Homing (ctl `home`; which stops, how hard, how fast: fleet_config.HOMING_*) ----
HOMING_STALL_LAG_RAD = 0.05    # the setpoint this far ahead of the joint (its PD then
                               # asks kp x 0.05 = 2.5 Nm: the capped current is all) ...
HOMING_STALL_VEL_RAD_S = 0.05  # ... while the joint stands (nearly) still ...
HOMING_STALL_S = 0.2           # ... this long: it is against something
HOMING_MAX_LAG_RAD = 0.10      # the setpoint never runs further ahead than this
HOMING_DWELL_S = 0.3           # then held pushing this long; the stop = the mean reading,
HOMING_SETTLED_RAD = 0.01      # whose spread may be at most this (else it is creeping:
                               # not a hard stop, or its transmission slipping)
HOMING_BACKOFF_S = 0.5         # off the stop by STOP_MARGIN_RAD (to the band's edge)
# After a move the next step builds on (off a stop; the foot back to tucked): the joint
# within this of its setpoint, at most this long after the move, else it is stuck (the
# left knee at its fold, 2026-12-09). Unchecked, a joint stuck at a stop read as its
# OTHER stop at once: its setpoint was already ahead of it. The park uses the same rule
# (after HOMING_SETTLE_S), but a joint that doesn't get there is reported and left
# uncalibrated instead of aborting the run (the left knee short of `straight`,
# 2026-12-09/10: its commutation broke; HANDOFF log 2026-12-10 (b)).
HOMING_REACH_TOL_RAD = 0.05
HOMING_REACH_S = 1.0
HOMING_PARK_SPEED_RAD_S = 1.0  # the leg to HOMING_PARK_POSE: at most this fast (peak)
HOMING_MIN_PARK_S = 2.0
HOMING_SETTLE_S = 0.3          # holding the park pose before going limp
HOMING_OVERSPEED_RAD_S = 2.0   # a homing joint faster than this: abort (a runaway)
HOMING_WRONG_WAY_RAD = 0.10    # pushed toward its stop but this far AWAY: abort
# Against joint_calib.py's range (hi - lo), homing's own since 2026-12-08 (o): the
# ankles' and the right knee's repeat to 0.001 rad. The left knee's back-swing stalls
# short (a dragging motor bearing, 2026-12-09): its own, wider tolerance is
# fleet_config.HOMING_RANGE_TOL_BY_JOINT.
HOMING_TRAVEL_MARGIN_RAD = 0.30   # no stop within the range + this: abort (no stop)
HOMING_RANGE_TOL_RAD = 0.15       # both stops closer than the range - this: abort
                                  # (a false stop: friction, a cable, a foot in the way)
HOMING_MAX_CURRENT_A = 3.0     # ctl `home current=` ceiling (2.1 Nm at a knee)
HOMING_MAX_SPEED_RAD_S = 0.6   # ctl `home speed=` ceiling
HOMING_OFF_WARN_RAD = 0.15     # the stop read in the joint's previous frame vs
                               # joint_calib.py: logged as a warning beyond this

DM_FAULT_STATUS = {
    "OVER_VOLTAGE", "UNDER_VOLTAGE", "OVER_CURRENT",
    "MOS_OVER_TEMP", "ROTOR_OVER_TEMP", "LOST_COMM", "OVERLOAD",
}

AnyJoint = Union[DamiaoJoint, OdriveCanJoint]


# ---------------------------------------------------------------------------
# Per-joint adapter: unifies units (rad <-> native) + safety limits + state.
# ---------------------------------------------------------------------------
class _JointAdapter:
    """One joint: JOINT units outside (sim radians, rad/s, joint Nm), the motor's
    native units inside (Damiao rad at the output, ODrive MOTOR turns), through its
    measured calibration (real2sim.JointCal: q = sign * (raw - zero) * scale).

    The drivers' own software zero stays 0: all mapping happens here, so the
    native values are the motors' raw readings."""

    def __init__(self, joint: AnyJoint, cal: real2sim.JointCal,
                 stops: Optional[Tuple[float, float]],
                 band: Optional[Tuple[float, float]]):
        self.joint = joint
        self.name = joint.cfg.name
        self.is_odrive = isinstance(joint, OdriveCanJoint)
        self.idled = False              # set True once this joint is IDLEd by safety
        # The setpoint this joint is being held at / moving to, joint rad (None while
        # disabled). Reported by `status` so a client can continue from the targets
        # instead of the measured angles: under load those sag below the targets, and
        # re-targeting there drops the preload (a standing robot tips over).
        self.target_rad: Optional[float] = None
        self.cal = cal
        # Sign and mapping measured (joint_calib.py)? Without, nothing is commanded.
        self.measured = cal.measured
        # A Damiao's measured zero holds across power cycles; an ODrive's doesn't:
        # its zero comes from ctl `calibrate` every session.
        self.calibrated = cal.measured and not self.is_odrive
        self.stops = stops              # measured hard stops [rad], None = unmeasured
        self.band = band                # where commands may go [rad]
        self.stops_file = stops         # joint_calib.py's; `stops` may be a session's
        self.vel_limit_rad = SAFETY_FACTOR * JOINT_VEL_LIMIT_RAD
        self.rated_torque = RATED_TORQUE_NM.get(
            self.name, getattr(joint.cfg, "rated_torque", None) or 9.0)
        self.torque_idle_limit = TORQUE_IDLE_FACTOR * self.rated_torque
        # Reported torque -> joint Nm: the sign, and an ODrive's motor-side Nm through
        # the gearing.
        self.torque_scale = cal.sign * (
            real2sim.gear_ratio(self.name)
            if self.is_odrive and ODRIVE_TORQUE_IS_MOTOR_SIDE else 1.0)
        self.kp = JOINT_KP[joint_group(self.name)]   # joint-side, before gain_scale
        self.kd = JOINT_KD[joint_group(self.name)]

    # ── units: joint rad <-> the motor's raw native reading ──
    def to_native(self, rad: float) -> float:
        return self.cal.to_raw(rad)

    def to_rad(self, native: float) -> float:
        return self.cal.to_sim(native)

    def clamp_rad(self, q: float) -> float:
        lo, hi = self.band
        return min(max(q, lo), hi)

    def calibrate_at(self, raw: float, q_ref: float) -> None:
        """The joint is physically at q_ref [rad] while its motor reads raw."""
        self.cal = self.cal.zeroed_at(raw, q_ref)
        self.calibrated = True

    def set_stops(self, stops: Optional[Tuple[float, float]]) -> None:
        """This session's stops [rad] (ctl `home` measured both), or None: joint_calib.py's
        again (a new frame: `calibrate`, `odrive_calibrate`). The command band and the
        over-travel check follow."""
        self.stops = self.stops_file if stops is None else (float(stops[0]), float(stops[1]))
        self.band = (None if self.stops is None
                     else (self.stops[0] + STOP_MARGIN_RAD, self.stops[1] - STOP_MARGIN_RAD))

    def apply_gains(self, scale: float) -> Tuple[float, float]:
        """Set this joint's PD to (kp x scale, kd x sqrt(scale)); returns them. Damiao:
        the gains of its own config copy, sent in every MIT frame. ODrive: over CAN
        (applies at once, also in closed loop)."""
        kp, kd = self.kp * scale, self.kd * math.sqrt(scale)
        if self.is_odrive:
            self.joint.set_gains(*real2sim.odrive_gains(self.name, kp, kd))
        else:
            self.joint.cfg.kp, self.joint.cfg.kd = kp, kd
        return kp, kd

    # ── the e-stop's damping (ESTOP_DAMP_S) ──
    def damping_gains(self) -> None:
        """ODrive: kp 0 with this joint's full kd (pos_gain 0, its vel_gain), over CAN,
        in closed loop. A Damiao gets them in every frame (send_damping); its config's
        kp/kd stay the PD's."""
        if self.is_odrive:
            self.joint.set_gains(*real2sim.odrive_gains(self.name, 0.0, self.kd))

    def send_damping(self) -> None:
        """One tick of damping: a Damiao's kp-0 MIT frame (it answers only frames, so
        this also keeps its feedback coming); an ODrive's setpoint moved to its reading
        (no force at pos_gain 0; were that gain frame lost, it holds where it is, not
        where it was told before)."""
        if self.is_odrive:
            self.joint.send_position(self.joint.get_position())
        else:
            self.joint.send_damping(self.kd)

    # ── normalized state read ─────────────────────────────────────
    def read_state(self) -> dict:
        st = self.joint.get_state() or {}
        pos_native = float(st.get("pos", 0.0))
        vel_native = float(st.get("vel", 0.0))
        torque_native = float(st.get("torque", st.get("torq", 0.0)))

        # FRESH feedback only. "Has ever reported" (what this used to check) stays
        # true forever after the first frame, which turned a dead joint, bus or
        # polling thread into frozen numbers that looked live and kept the
        # feedback watchdog from ever firing.
        fb_age = self.joint.feedback_age()
        has_fb = fb_age is not None and fb_age < FEEDBACK_FRESH_S

        fault = None
        if self.is_odrive:
            if st.get("axis_error"):
                err = int(st["axis_error"])
                fault = f"ODrive {error_names(err)} (axis_error 0x{err:X})"
                if self.joint.procedure_result == PROCEDURE_PHASE_RESISTANCE_OUT_OF_RANGE:
                    fault += (": its calibration measured no usable phase resistance, "
                              "i.e. no current flows: check this motor's phase wires / "
                              "connector")
                elif self.joint.procedure_result:
                    fault += f" after {procedure_result_name(self.joint.procedure_result)}"
        else:
            dm_status = (self.joint.motor.get_states() or {}).get("status")
            if dm_status in DM_FAULT_STATUS:
                fault = f"status '{dm_status}'"

        return {
            "pos_rad": self.to_rad(pos_native),
            "vel_rad": self.cal.vel_to_sim(vel_native),
            "pos_native": pos_native,
            "vel_native": vel_native,
            "torque": torque_native * self.torque_scale,     # joint Nm
            "fault": fault,
            "has_feedback": has_fb,
            "fb_age": fb_age,
        }


# ---------------------------------------------------------------------------
# Homing: the knees' and ankles' zero from their hard stops (ctl `home`).
# ---------------------------------------------------------------------------
class _HomingAbort(Exception):
    """A homing check tripped: the service e-stops."""


def _leg(joint: str) -> str:
    return joint.rsplit("_", 1)[1]


class _Homing:
    """One run of ctl `home`, stepped by the main loop once per tick: `_run` is a
    generator, and each `yield` waits for the next tick.

    Order (`_plan`): parallel (fleet_config.HOMING_PARALLEL), the legs in lockstep:
    each leg's first joint side by side (the feet), then the joints that come after
    those (the knees, HOMING_AFTER), each stage starting together and waiting for its
    slowest joint; then all legs park together. Not parallel: one joint at a time in
    HOMING_STOPS' order, each leg parked after its last joint. Joints run side by side
    by stepping their generators in turn every tick (`_together`).

    Per joint:
      1. Its drive's motor current is capped (Set_Limits, RAM only), the full PD gains
         go in, the setpoint is preset where the joint is, and the loop closes.
      2. Its homing stop (_to_stop): the setpoint moves toward it at `speed`, never
         more than HOMING_MAX_LAG_RAD ahead of the joint. At the stop the joint stays
         put while the setpoint gets ahead: once it leads by HOMING_STALL_LAG_RAD with
         the joint still for HOMING_STALL_S, the joint is against something, pushed
         with the capped current. It stays pushed for HOMING_DWELL_S; the mean reading
         is the stop (it must not creep). Aborts: moving the wrong way, no stop within
         the joint's range (+ margin), too fast, a drive fault or leaving closed loop.
      3. With zero=True that reading becomes the stop's angle in joint_calib.py
         (sim_lo/sim_hi); with zero=False the frame stays and the stop is read in it.
      4. It backs off by STOP_MARGIN_RAD, and must get there (`_reach`): a joint that
         can't come off its stop is stuck there (caught, binding), an abort.
      5. With far=True, its other stop the same way: the range between them must not be
         HOMING_RANGE_TOL_RAD shorter than joint_calib.py's (a false stop). Then off
         it, and back to the homing stop's edge if a later joint needs it there.
      6. Held there while the rest of its leg homes (a foot stays tucked while its
         knee folds and swings back).
    After a leg's last joint (parallel: after the last stage, all legs together), the
    leg moves to HOMING_PARK_POSE, goes limp, and its drives get their saved limits
    back. A joint not within HOMING_REACH_TOL_RAD of the pose after HOMING_SETTLE_S is
    pushed on (still capped) up to HOMING_REACH_S more; if it still isn't there, it is
    reported (results park_reached False, a warning) and NOT trusted: caught, or its
    commutation broken. One moving away from the pose aborts. Only then do its joints
    count as calibrated,
    with the stops this run found as the session's limits (band and over-travel check;
    with far=False the far one stays joint_calib.py's). On any abort or cancel: every
    drive it holds goes limp, the limits go back, and the joints of a leg not yet
    parked are uncalibrated (in parallel, until the end: every leg's)."""

    def __init__(self, svc: "MotorService", names: List[str], current_a: float,
                 speed: float, zero: bool, far: bool, parallel: bool = True):
        self.svc = svc
        self.names = names
        self.current_a = current_a
        self.speed = speed
        self.zero = zero
        self.far = far
        self.parallel = parallel
        self.active = True
        self.error: Optional[str] = None
        self.phase = "starting"               # the run's: starting, done, failed
        self.phases: Dict[str, str] = {}      # each joint it is moving now -> its phase
        self.t0 = time.monotonic()
        self.results: Dict[str, dict] = {n: {"stop": HOMING_STOPS[n]} for n in names}
        self._closed: Dict[str, float] = {}   # in closed loop under homing -> raw setpoint
        self._confirmed: set = set()          # ... and reported there by the drive
        self._capped: set = set()             # current lowered: restore when done
        self._pending: set = set()            # homing/homed, its leg not parked yet
        self._prev: Dict[str, real2sim.JointCal] = {}   # its frame before, if calibrated
        self._final: Dict[str, real2sim.JointCal] = {}  # the frame it ends in
        self._stops: Dict[str, Optional[Tuple[float, float]]] = {}  # its session limits
        self._gen = self._run()

    def cap_nm(self, name: str) -> float:
        """The most this run's current cap lets the joint push [joint Nm]."""
        return self.current_a * ODRIVE_TORQUE_CONSTANT * real2sim.gear_ratio(name)

    def park_current_a(self, name: str) -> float:
        """The joint's current cap in the park: fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT
        where that is higher than the run's."""
        return max(self.current_a, HOMING_PARK_CURRENT_A_BY_JOINT.get(name, 0.0))

    def park_cap_nm(self, name: str) -> float:
        return self.park_current_a(name) * ODRIVE_TORQUE_CONSTANT * real2sim.gear_ratio(name)

    def report(self) -> dict:
        """`phases`: each joint it is moving now -> its phase; `phase`: those as one
        line ("foot_left, foot_right: to its hi stop", or "foot_left: at its hi stop;
        foot_right: ..."), or the run's own state (starting, done, failed); `joint`:
        those joints, comma-separated."""
        phases = dict(self.phases)
        same: Dict[str, List[str]] = {}
        for n, p in phases.items():
            same.setdefault(p, []).append(n)
        return {"active": self.active,
                "phase": "; ".join(f"{', '.join(ns)}: {p}" for p, ns in same.items())
                         or self.phase,
                "phases": phases, "joint": ", ".join(phases) or None,
                "parallel": self.parallel,
                "mode": "zero" if self.zero else "measure", "far": self.far,
                "current_a": self.current_a, "speed_rad_s": self.speed,
                "park_pose": HOMING_PARK_POSE, "error": self.error,
                "elapsed_s": round(time.monotonic() - self.t0, 1),
                "results": self.results}

    # ── driven by the main loop ──
    def tick(self) -> None:
        if not self.active:
            return
        if self.svc._estopped:             # tripped elsewhere (safety layer, watchdog)
            self._finish(f"e-stop: {self.svc._estop_reason}")
            return
        try:
            self._check_closed()
            next(self._gen)
        except StopIteration:
            self._finish(None)
        except _HomingAbort as e:
            self.svc._estop(f"homing: {e}")    # every drive IDLE; finishes this run
        except Exception as e:                 # a bug or a bus error: stop alike
            log.exception("homing failed")
            self.svc._estop(f"homing failed: {e!r}")

    def cancel(self, why: str) -> None:
        """disable / shutdown: what it holds goes limp, the limits go back; no e-stop."""
        self._finish(why)

    def _finish(self, error: Optional[str]) -> None:
        if not self.active:
            return
        self.active = False
        self.error = error
        for n in self._closed:
            try:
                self.svc.adapters[n].joint.disable()
            except Exception as e:
                log.error("homing: %s: disable failed: %s", n, e)
        self._closed.clear()
        self._confirmed.clear()
        for n in sorted(self._capped):
            try:
                self.svc.adapters[n].joint.restore_limits()
            except Exception as e:
                log.error("homing: %s: restoring its limits failed: %s", n, e)
        self._capped.clear()
        for n in sorted(self._pending):    # its leg never got parked: not trusted
            self.svc.adapters[n].calibrated = False
            self.results[n]["calibrated"] = False
        self._pending.clear()
        self.phase = "done" if error is None else "failed"
        self.phases.clear()
        if error is None:
            log.info("homing done (%s): %s", "zeros from the stops" if self.zero
                     else "measured, frames kept", self.results)
        else:
            log.error("homing FAILED: %s. Results so far: %s", error, self.results)

    # ── checks ──
    @staticmethod
    def _state(a: _JointAdapter) -> dict:
        st = a.read_state()
        if not st["has_feedback"]:
            raise _HomingAbort(f"{a.name}: no fresh encoder feedback")
        if st["fault"]:
            raise _HomingAbort(f"{a.name}: {st['fault']}")
        return st

    def _check_closed(self) -> None:
        """Every drive it holds: fresh, no fault, still closed loop, not running away."""
        for n in sorted(self._confirmed):
            a = self.svc.adapters[n]
            st = self._state(a)
            if a.joint.axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL:
                r = a.joint.drive_report()
                raise _HomingAbort(f"{n} left closed loop ({r['state']}, "
                                   f"{r['procedure_result']}, disarm_reason "
                                   f"{r['disarm_reason']})")
            if abs(st["vel_rad"]) > HOMING_OVERSPEED_RAD_S:
                raise _HomingAbort(f"{n} at {abs(st['vel_rad']):.2f} rad/s (> "
                                   f"{HOMING_OVERSPEED_RAD_S}): a runaway (commutation, "
                                   f"lost encoder counts?)")

    # ── the run ──
    def _plan(self) -> List[Tuple[str, List[str]]]:
        """The run as steps: ("home", joints homed side by side) and ("park", joints
        parked together). Parallel: by rank, the joints that need no other first (the
        feet), then those that come after them (the knees, HOMING_AFTER), then all
        park. Otherwise one joint at a time, each leg parked after its last joint."""
        if not self.parallel:
            plan = []
            for i, n in enumerate(self.names):
                plan.append(("home", [n]))
                leg = _leg(n)
                if all(_leg(m) != leg for m in self.names[i + 1:]):
                    plan.append(("park", [m for m in self.names[:i + 1] if _leg(m) == leg]))
            return plan
        rank: Dict[str, int] = {}
        for n in self.names:          # HOMING_STOPS' order: a joint after the one it needs
            rank[n] = rank.get(HOMING_AFTER.get(n), -1) + 1
        stages = [[n for n in self.names if rank[n] == r]
                  for r in range(max(rank.values()) + 1)]
        return [("home", s) for s in stages] + [("park", list(self.names))]

    def _run(self):
        for step, names in self._plan():
            if step == "home":
                yield from self._together([self._home_one(n) for n in names])
            else:
                yield from self._park(names)

    @staticmethod
    def _together(gens):
        """Run these generators side by side: each one step per tick, until all are
        done. An abort in any one ends the whole run (the e-stop takes every drive)."""
        gens = list(gens)
        while gens:
            for g in list(gens):
                try:
                    next(g)
                except StopIteration:
                    gens.remove(g)
            if gens:
                yield

    def _reach(self, a: _JointAdapter, target: float, stuck: str):
        """After a move the next step builds on: wait until the joint is within
        HOMING_REACH_TOL_RAD of `target` (raw), at most HOMING_REACH_S; else abort,
        `stuck` saying where. Without it, a joint stuck at a stop would read as its
        other stop at once: the next approach's setpoint would already lead it."""
        t0 = time.monotonic()
        while True:
            off = abs(self._state(a)["pos_native"] - target) * a.cal.scale
            if off <= HOMING_REACH_TOL_RAD:
                return
            if time.monotonic() - t0 > HOMING_REACH_S:
                raise _HomingAbort(
                    f"{a.name} {stuck}: still {off:.3f} rad from its setpoint "
                    f"{HOMING_REACH_S:.1f} s after the move, pulled with up to "
                    f"{self.cap_nm(a.name):.2f} Nm (caught on something, or binding there)")
            yield

    def _move(self, paths: Dict[str, Tuple[float, float]], duration: float,
              check=None):
        """Smoothstep each joint's setpoint from raw r0 to raw r1 over `duration`;
        `check()` every tick, if given (it raises _HomingAbort to stop)."""
        t0 = time.monotonic()
        while True:
            s = min(1.0, (time.monotonic() - t0) / duration)
            k = s * s * (3.0 - 2.0 * s)
            for n, (r0, r1) in paths.items():
                sp = r0 + k * (r1 - r0)
                self.svc.adapters[n].joint.send_position(sp)
                self._closed[n] = sp
            if check is not None:
                check()
            if s >= 1.0:
                return
            yield

    def _to_stop(self, a: _JointAdapter, into: float, label: str, max_travel: float):
        """Push the joint (raw direction `into`) until a stop holds it, then on for
        HOMING_DWELL_S. Returns (the stop's raw reading: the mean while pushed, rad
        travelled, mean |torque| [Nm]). A generator: `... = yield from _to_stop(...)`."""
        j, name, scale = a.joint, a.name, a.cal.scale
        self.phases[name] = f"to its {label} stop"
        raw0 = self._state(a)["pos_native"]
        sp = self._closed[name]                      # on from the setpoint it is held at
        t_start = t_last = time.monotonic()
        t_end = t_start + max_travel / self.speed + 5.0
        still_since = None
        while True:
            now = time.monotonic()
            st = self._state(a)
            pos = st["pos_native"]
            gone = into * (pos - raw0) * scale            # rad travelled toward the stop
            if gone < -HOMING_WRONG_WAY_RAD:
                raise _HomingAbort(
                    f"{name} moved {-gone:.2f} rad AWAY from its {label} stop while pushed "
                    f"toward it: a commutation fault (lost encoder counts?), a wrong sign "
                    f"in joint_calib.py, or a hand on the leg")
            if gone > max_travel:
                raise _HomingAbort(
                    f"{name}: no stop after {gone:.2f} rad toward its {label} stop (at most "
                    f"{max_travel:.2f} expected): the transmission slipping, or the stop "
                    f"missing")
            if now > t_end:
                raise _HomingAbort(f"{name}: no {label} stop after {now - t_start:.0f} s "
                                   f"({gone:.2f} rad travelled)")
            lag = into * (sp - pos) * scale
            if lag >= HOMING_STALL_LAG_RAD and abs(st["vel_rad"]) <= HOMING_STALL_VEL_RAD_S:
                if still_since is None:
                    still_since = now
                if now - still_since >= HOMING_STALL_S:
                    break
            else:
                still_since = None
            dt = min(now - t_last, 2.0 / self.svc.rate_hz)
            t_last = now
            if lag < HOMING_MAX_LAG_RAD:
                sp += into * self.speed * dt / scale
                j.send_position(sp)
                self._closed[name] = sp
            yield

        self.phases[name] = f"at its {label} stop"
        pos_s, tq_s = [], []
        t1 = time.monotonic()
        while time.monotonic() - t1 < HOMING_DWELL_S or len(pos_s) < 3:
            st = self._state(a)
            pos_s.append(st["pos_native"])
            tq_s.append(abs(st["torque"]))
            yield
        spread = (max(pos_s) - min(pos_s)) * scale
        if spread > HOMING_SETTLED_RAD:
            raise _HomingAbort(
                f"{name} kept moving against its {label} stop ({spread:.3f} rad in "
                f"{HOMING_DWELL_S:.1f} s): not a hard stop, or its transmission slipping")
        raw_stop = sum(pos_s) / len(pos_s)
        return raw_stop, into * (raw_stop - raw0) * scale, sum(tq_s) / len(tq_s)

    def _home_one(self, name: str):
        a = self.svc.adapters[name]
        j = a.joint
        side = HOMING_STOPS[name]
        far_side = "hi" if side == "lo" else "lo"
        a.set_stops(None)          # joint_calib.py's: a session's belong to another frame
        lo, hi = a.stops
        stop_q, far_file, span = (lo if side == "lo" else hi), (hi if side == "lo" else lo), hi - lo
        scale = a.cal.scale                                    # joint rad per motor turn
        into = (-1.0 if side == "lo" else 1.0) * a.cal.sign   # raw direction of the stop
        margin = STOP_MARGIN_RAD / scale                       # the back-off, raw
        res = self.results[name]
        self.phases[name] = "closing the loop"
        if a.calibrated:
            self._prev[name] = a.cal
        a.calibrated = False     # unknown until the stop: no over-travel judging till then
        self._pending.add(name)

        # 1. Capped, held where it is, closed loop.
        raw0 = self._state(a)["pos_native"]
        j.set_limits(j.cfg.vel_limit, self.current_a)
        self._capped.add(name)
        j.set_gains(*real2sim.odrive_gains(name, a.kp, a.kd))   # full: the cap limits
        j.send_position(raw0)
        j.enable()
        self._closed[name] = raw0
        deadline = time.monotonic() + CLOSED_LOOP_TIMEOUT_S
        while j.axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL:
            if time.monotonic() > deadline:
                hint = (" NOT_CALIBRATED: the drive's own calibration is lost at every "
                        "power-up: odrive_calibrate first, legs hanging free."
                        if j.procedure_result == PROCEDURE_NOT_CALIBRATED else "")
                raise _HomingAbort(f"{name} didn't enter closed loop "
                                   f"({axis_state_name(j.axis_state)}, "
                                   f"{procedure_result_name(j.procedure_result)}).{hint}")
            yield
        self._confirmed.add(name)

        # 2-3. Its homing stop: the zero (zero=True), or read in the frame it keeps.
        raw_stop, travel, push = yield from self._to_stop(
            a, into, side, span + HOMING_TRAVEL_MARGIN_RAD)
        prev = self._prev.get(name)
        if self.zero:
            a.cal = a.cal.zeroed_at(raw_stop, stop_q)
        final = a.cal if self.zero else prev
        self._final[name] = final
        res.update(stop_rad=round(final.to_sim(raw_stop), 4),
                   stop_stored_rad=round(stop_q, 4), travel_rad=round(travel, 3),
                   push_nm=round(push, 2), cap_nm=round(self.cap_nm(name), 2))
        if prev is not None:
            q_prev = prev.to_sim(raw_stop)
            res["prev_frame_rad"] = round(q_prev, 4)
            res["prev_frame_off_rad"] = round(q_prev - stop_q, 4)
            if abs(q_prev - stop_q) > HOMING_OFF_WARN_RAD:
                log.warning("homing: %s's %s stop reads %+.3f rad in its previous frame, "
                            "but joint_calib.py has %+.3f (%+.3f rad)", name, side,
                            q_prev, stop_q, q_prev - stop_q)
        log.info("homing: %s against its %s stop after %.2f rad, pushing %.2f Nm (cap "
                 "%.2f)%s", name, side, res["travel_rad"], res["push_nm"], res["cap_nm"],
                 f"; previous frame {res['prev_frame_off_rad']:+.3f} rad off"
                 if prev is not None else "")

        # 4. Off it, to where the command band starts: really off it.
        self.phases[name] = f"off its {side} stop"
        hold = raw_stop - into * margin
        yield from self._move({name: (raw_stop, hold)}, HOMING_BACKOFF_S)
        yield from self._reach(a, hold, f"didn't come off its {side} stop")
        found = {side: final.to_sim(raw_stop), far_side: far_file}

        # 5. Its other stop: the range, and this session's far limit.
        if self.far:
            raw_far, _, _ = yield from self._to_stop(
                a, -into, f"far {far_side}", span + HOMING_TRAVEL_MARGIN_RAD)
            rng = abs(raw_far - raw_stop) * scale
            tol = HOMING_RANGE_TOL_BY_JOINT.get(name, HOMING_RANGE_TOL_RAD)
            found[far_side] = final.to_sim(raw_far)
            res.update(far=far_side, far_rad=round(found[far_side], 4),
                       far_stored_rad=round(far_file, 4), range_rad=round(rng, 4),
                       range_stored_rad=round(span, 4), range_tol_rad=tol)
            log.info("homing: %s's far %s stop at %+.3f rad (joint_calib %+.3f), range "
                     "%.3f rad (joint_calib %.3f)", name, far_side, found[far_side],
                     far_file, rng, span)
            if rng < span - tol:
                raise _HomingAbort(
                    f"{name}: its stops are only {rng:.2f} rad apart, joint_calib.py has "
                    f"{span:.2f} (at most {tol:.2f} less allowed): a false stop "
                    f"(friction, a cable, a foot in the way?)")
            if rng < span - HOMING_RANGE_TOL_RAD:
                log.warning("homing: %s's range is %.3f rad short of joint_calib.py's, "
                            "allowed by its own tolerance %.2f "
                            "(fleet_config.HOMING_RANGE_TOL_BY_JOINT)", name, span - rng, tol)
            self.phases[name] = f"off its far {far_side} stop"
            back = raw_far + into * margin
            yield from self._move({name: (raw_far, back)}, HOMING_BACKOFF_S)
            yield from self._reach(a, back, f"didn't come off its far {far_side} stop")
            if any(HOMING_AFTER.get(n) == name for n in self.names):
                # 6. A later joint needs it at its homing stop's edge (the foot tucked).
                self.phases[name] = f"back to its {side} stop's edge"
                yield from self._move({name: (back, hold)}, max(
                    HOMING_MIN_PARK_S,
                    1.5 * abs(hold - back) * scale / HOMING_PARK_SPEED_RAD_S))
                yield from self._reach(a, hold, f"didn't get back to its {side} stop's edge")
        if not found["lo"] < found["hi"]:
            raise _HomingAbort(f"{name}: stops at {found} rad: inconsistent")
        # The session's limits: the stops it found (the zero mode's homing stop is
        # joint_calib's by definition, so with far=False there is nothing new).
        self._stops[name] = (None if self.zero and not self.far
                             else (found["lo"], found["hi"]))
        res["limits_rad"] = [round(found["lo"], 4), round(found["hi"], 4)]
        self.phases.pop(name, None)       # done: held where it is (a foot: tucked)

    def _park(self, names: List[str]):
        """These joints (a leg, or all legs) to HOMING_PARK_POSE (their final frames),
        then limp, limits back. Where each one got to is in its results (park_rad,
        park_off_rad, park_reached). One moving AWAY from the pose while pushed toward
        it aborts the run: its commutation is off (lost encoder counts; the left knee,
        2026-12-10). One that doesn't get there is pushed on up to HOMING_REACH_S; still
        short, it is NOT trusted (left uncalibrated): caught on the way, or its
        commutation off by about a quarter turn, which look the same."""
        pose = real2sim.resolve_pose(
            {n: REFERENCE_POSES[HOMING_PARK_POSE][n] for n in names},
            {n: self.svc.adapters[n].stops for n in names})
        for n in names:
            self.phases[n] = f"to the {HOMING_PARK_POSE} pose"

        def off_pose() -> Dict[str, float]:       # each joint's reading - the pose [rad]
            return {n: self._final[n].to_sim(self._state(self.svc.adapters[n])
                                             ["pos_native"]) - pose[n] for n in names}

        closest = {n: abs(off) for n, off in off_pose().items()}

        def check_way() -> None:                  # every tick of the park
            for n, off in off_pose().items():
                closest[n] = min(closest[n], abs(off))
                if abs(off) - closest[n] > HOMING_WRONG_WAY_RAD:
                    raise _HomingAbort(
                        f"{n} moved {abs(off) - closest[n]:.2f} rad AWAY from "
                        f"`{HOMING_PARK_POSE}` while pushed toward it (now at "
                        f"{pose[n] + off:+.3f} rad): its drive's commutation is off "
                        f"(lost encoder counts?). Don't enable it: odrive_calibrate, "
                        f"then home again")

        def late_ones() -> List[str]:
            return [n for n, off in off_pose().items() if abs(off) > HOMING_REACH_TOL_RAD]

        def hold(seconds: float):
            t0 = time.monotonic()
            while time.monotonic() - t0 < seconds:
                check_way()
                yield

        for n in names:            # a higher park current: now, after its stops (the
            amps = self.park_current_a(n)                       # zero stays as pushed)
            if amps > self.current_a:
                j = self.svc.adapters[n].joint
                j.set_limits(j.cfg.vel_limit, amps)             # back after the park
        paths, dist = {}, 0.0
        for n in names:
            cal = self._final[n]
            paths[n] = (self._closed[n], cal.to_raw(pose[n]))
            dist = max(dist, abs(paths[n][1] - paths[n][0]) * cal.scale)
        yield from self._move(paths, max(HOMING_MIN_PARK_S,
                                         1.5 * dist / HOMING_PARK_SPEED_RAD_S), check_way)
        # Held there HOMING_SETTLE_S. A joint not there by then is pushed on (still at
        # the cap) until it is, at most HOMING_REACH_S more; there, it settles like the
        # others did.
        yield from hold(HOMING_SETTLE_S)
        late = late_ones()
        if late:
            t1 = time.monotonic()
            while late and time.monotonic() - t1 < HOMING_REACH_S:
                for n in names:
                    self.phases[n] = (f"short of the {HOMING_PARK_POSE} pose, pushing"
                                      if n in late else f"to the {HOMING_PARK_POSE} pose")
                check_way()
                yield
                late = late_ones()
            if not late:
                for n in names:
                    self.phases[n] = f"to the {HOMING_PARK_POSE} pose"
                yield from hold(HOMING_SETTLE_S)
        for n, off in off_pose().items():
            res = self.results[n]
            res.update(park_rad=round(pose[n] + off, 4), park_off_rad=round(off, 4),
                       park_reached=abs(off) <= HOMING_REACH_TOL_RAD)
            if not res["park_reached"]:
                push = abs(self._state(self.svc.adapters[n])["torque"])
                res["park_push_nm"] = round(push, 2)
                res["park_cap_nm"] = round(self.park_cap_nm(n), 2)
                log.warning("homing: %s didn't reach `%s`: stopped at %+.3f rad (%+.3f "
                            "off), pushing %.2f Nm (cap %.2f), %.1f s after the move. "
                            "Caught on the way, or its commutation is off (lost encoder "
                            "counts; HANDOFF log 2026-12-10 (b)): the two look alike. NOT "
                            "trusted: left uncalibrated, `enable` refuses it. "
                            "odrive_calibrate, then home again", n, HOMING_PARK_POSE,
                            pose[n] + off, off, push, self.park_cap_nm(n),
                            HOMING_SETTLE_S + HOMING_REACH_S)
        for n in names:
            self.svc.adapters[n].joint.disable()    # limp, hanging
            self._confirmed.discard(n)
        deadline = time.monotonic() + CLOSED_LOOP_TIMEOUT_S
        while any(self.svc.adapters[n].joint.axis_state != AXIS_STATE_IDLE for n in names):
            if time.monotonic() > deadline:         # (so `enable` won't find it busy)
                raise _HomingAbort(f"{names}: not IDLE {CLOSED_LOOP_TIMEOUT_S:.0f} s "
                                   f"after the park")
            yield
        for n in names:
            a = self.svc.adapters[n]
            trusted = self.results[n]["park_reached"]
            self._closed.pop(n, None)
            a.joint.restore_limits()
            self._capped.discard(n)
            a.cal, a.calibrated = self._final[n], trusted
            a.set_stops(self._stops.get(n) if trusted else None)   # the session's limits
            self._pending.discard(n)
            self.results[n]["calibrated"] = trusted
            self.phases.pop(n, None)
        short = [n for n in names if not self.results[n]["park_reached"]]
        log.info("homing: %s parked at `%s` and limp%s", names, HOMING_PARK_POSE,
                 f" ({', '.join(short)} short of it: NOT trusted, see above)"
                 if short else "")


class MotorService:
    """Pure ZMQ control service owning the whole motor fleet."""

    def __init__(self,
                 dm_channel: str = DM_CHANNEL,
                 od_channel: str = OD_CHANNEL,
                 bustype: str = BUSTYPE,
                 rate_hz: float = 200.0,
                 move_duration: float = 0.0,
                 only: Optional[List[str]] = None,
                 calib_path=real2sim.CALIB_PATH,
                 gain_scale: float = 1.0):
        self.rate_hz = rate_hz
        if not 0.0 < gain_scale <= MAX_GAIN_SCALE:
            raise ValueError(f"gain_scale {gain_scale}: must be in (0, {MAX_GAIN_SCALE}]")
        self.gain_scale = gain_scale
        # 0.0 = track streamed targets directly (policy @ 50 Hz); nonzero adds a
        # smooth ramp per command (useful for hand-typed bench moves).
        self.move_duration = move_duration

        dm_cfgs = [c for c in DM_JOINTS if only is None or c.name in only]
        od_cfgs = [c for c in OD_JOINTS if only is None or c.name in only]
        if only:
            unknown = set(only) - {c.name for c in (*dm_cfgs, *od_cfgs)}
            if unknown:
                raise ValueError(f"--only names not in the fleet: {sorted(unknown)}")
        if not dm_cfgs and not od_cfgs:
            raise ValueError("empty fleet")

        self._estopped = False
        self._estop_reason = ""
        # The e-stop's damping while it lasts: {"joints": [...], "t0", "gains_t"}
        self._damping: Optional[dict] = None
        self._enabled = False
        self._enabled_at = 0.0          # time.monotonic() of the last enable
        self._stop = threading.Event()
        # All watchdog/grace timing is on the monotonic clock (immune to NTP steps).
        self._start_time = time.monotonic()
        self._got_cmd = False
        self._last_cmd_time = 0.0
        self._last_cmd_seq: Optional[int] = None
        self._fault_logged: Dict[str, str] = {}   # disabled-time faults, logged once
        self._homing: Optional[_Homing] = None    # the last ctl `home` (its report stays)

        # Bind control before opening CAN, including when a legacy daemon is running.
        self.ctl = ipc.CtlServer()

        # ── Damiao: one controller/socket ─────────────────────────
        self.dm_controller: Optional[DaMiaoController] = None
        self.dm_joints: List[DamiaoJoint] = []
        if dm_cfgs:
            self.dm_controller = DaMiaoController(channel=dm_channel, bustype=bustype)
            # Own config copies: apply_gains() changes kp/kd, and DM_JOINTS are the
            # shared fleet_config objects.
            self.dm_joints = [DamiaoJoint(self.dm_controller, dataclasses.replace(c))
                              for c in dm_cfgs]

        # ── ODrive: a second (filtered) socket + reader thread ─────
        self.od_bus: Optional[can.BusABC] = None
        self.od_joints: List[OdriveCanJoint] = []
        self._od_by_node: Dict[int, OdriveCanJoint] = {}
        self._reader_thread: Optional[threading.Thread] = None
        if od_cfgs:
            od_filters = [{"can_id": c.node_id << 5, "can_mask": 0x7E0} for c in od_cfgs]
            self.od_bus = can.Bus(channel=od_channel, interface=bustype,
                                  can_filters=od_filters)
            for c in od_cfgs:
                j = OdriveCanJoint(self.od_bus, c)
                self.od_joints.append(j)
                self._od_by_node[c.node_id] = j
            # When DM and ODrive share a bus, filter the DM socket so it doesn't
            # mis-ingest ODrive frames (damiao_motor 1.0.6 can't take can_filters
            # in __init__, so apply to its bus afterwards).
            if self.dm_controller is not None and od_channel == dm_channel:
                dm_filters = [{"can_id": c.feedback_id, "can_mask": 0x7FF} for c in dm_cfgs]
                dm_filters.append({"can_id": DM_REGISTER_ID, "can_mask": 0x7FF})
                self.dm_controller.bus.set_filters(dm_filters)
            self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._reader_thread.start()

        # Unified joint list + adapters (wire slots come from dodo_ipc.JOINT_ORDER),
        # each through its measured calibration.
        self.joints: List[AnyJoint] = [*self.dm_joints, *self.od_joints]
        cals, warnings = real2sim.load(calib_path)
        for w in warnings:
            if "zeroes its encoder at power-up" not in w:    # ODrive zeros: not used
                log.warning("calibration: %s", w)
        self.adapters: Dict[str, _JointAdapter] = {}
        for j in self.joints:
            name = j.cfg.name
            if name not in ipc.JOINT_INDEX:
                raise ValueError(f"joint '{name}' not in dodo_ipc.JOINT_ORDER")
            cal = cals[name]
            if cal.motor != name:
                raise ValueError(f"joint_calib.py: {name} is driven by motor "
                                 f"'{cal.motor}', but fleet_config names that motor "
                                 f"'{name}'. Fix the names in fleet_config.py.")
            if real2sim.is_odrive(name):
                cal = dataclasses.replace(cal, zero=0.0)    # set by ctl `calibrate`
            self.adapters[name] = _JointAdapter(
                j, cal, real2sim.stops(calib_path).get(name),
                real2sim.command_band(name, calib_path))

        # ── ZMQ endpoints (service side binds; see dodo_ipc docstring) ──
        self.state_pub = ipc.Publisher(ipc.TOPIC_MOTOR_STATES)
        self.cmd_sub = ipc.Subscriber(ipc.TOPIC_MOTOR_COMMANDS, conflate=True)
        self._ctl_handlers = {
            "status": self._ctl_status,
            "enable": self._ctl_enable,
            "disable": self._ctl_disable,
            "calibrate": self._ctl_calibrate,   # every session: pose=<reference pose>
            "home": self._ctl_home,             # ... or: the knees/ankles' stops
            "set_zero": self._ctl_set_zero,     # = calibrate pose=straight
            "gains": self._ctl_gains,
            "odrive_calibrate": self._ctl_odrive_calibrate,
            "estop_reset": self._ctl_estop_reset,
        }

        log.info("motor_service up: %d Damiao (%s) + %d ODrive (%s), loop %.0f Hz, "
                 "gain scale %.2f. Motors DISABLED — calibrate, then enable.",
                 len(self.dm_joints), dm_channel, len(self.od_joints), od_channel,
                 rate_hz, gain_scale)
        self._can_channels = sorted({ch for ch, used in ((dm_channel, dm_cfgs),
                                                         (od_channel, od_cfgs)) if used})
        problem = self._tx_queue_problem()
        if problem:
            log.warning("%s", problem)
        for name, a in self.adapters.items():
            band = (f"[{a.band[0]:+.2f},{a.band[1]:+.2f}] rad" if a.band
                    else "NO MEASURED STOPS (enable refused)")
            log.info("  %-15s sign %+d, commands %s, |vel|<=%.1f rad/s, kp %.0f kd %.2f, "
                     "torque->IDLE @%.1f Nm%s", name, a.cal.sign, band, a.vel_limit_rad,
                     a.kp * gain_scale, a.kd * math.sqrt(gain_scale), a.torque_idle_limit,
                     "" if a.measured else "  [NOT CALIBRATED: joint_calib.py]")
            if a.measured and not a.calibrated:
                log.info("  %-15s needs ctl `calibrate` (ODrive zero is per session)", "")

    # ── ODrive reader thread ──────────────────────────────────────
    def _reader_loop(self):
        while not self._stop.is_set():
            msg = self.od_bus.recv(timeout=0.1)
            if msg is None:
                continue
            j = self._od_by_node.get(msg.arbitration_id >> 5)
            if j is not None:
                j.process_frame(msg)

    # ── fleet management ──────────────────────────────────────────
    def _enable_all(self):
        if self.dm_controller is not None:
            self.dm_controller.enable_all()
        for j in self.od_joints:
            j.enable()
        time.sleep(0.1)

    def _disable_all(self):
        """Every motor off. A send that fails is retried briefly: right after a full
        transmit queue (ENOBUFS) the disables would fail too, and it drains in ~1 ms
        per 8 frames (2026-12-10: an enable failing that way left drives powered)."""
        if self.dm_controller is not None:
            _send_retrying(self.dm_controller.disable_all, "Damiao disable_all")
        for j in self.od_joints:
            _send_retrying(j.disable, f"{j.cfg.name}: disable")

    # ── ctl handlers (called from the main loop via CtlServer.poll_once) ──
    def _ctl_status(self, _args: dict) -> dict:
        joints = {}
        for name, a in self.adapters.items():
            st = a.read_state()
            target = (None if a.target_rad is None or not self._enabled or a.idled
                      else a.target_rad)
            joints[name] = {
                "type": "odrive" if a.is_odrive else "damiao",
                "pos_rad": round(st["pos_rad"], 4),
                "target_rad": None if target is None else round(target, 4),
                # target - pos: with torque_nm, the stiffness actually acting (~kp)
                "err_rad": None if target is None else round(target - st["pos_rad"], 4),
                "vel_rad": round(st["vel_rad"], 4),
                "torque_nm": round(st["torque"], 3),
                "kp": round(a.kp * self.gain_scale, 2),
                "kd": round(a.kd * math.sqrt(self.gain_scale), 3),
                "band_rad": a.band and [round(v, 3) for v in a.band],
                "stops_rad": a.stops and [round(v, 4) for v in a.stops],
                "stops_from": "homing" if a.stops is not a.stops_file else "joint_calib",
                **({"drive": a.joint.drive_report()} if a.is_odrive else {}),
                "has_feedback": st["has_feedback"],
                "feedback_age_s": (None if st["fb_age"] is None
                                   else round(st["fb_age"], 3)),
                "calibrated": a.calibrated,
                "idled": a.idled,
                "fault": st["fault"],
            }
        return {
            "enabled": self._enabled,
            "estopped": self._estopped,
            "estop_reason": self._estop_reason,
            # the e-stop's damping while it lasts: which joints, seconds left
            "estop_damping": None if self._damping is None else {
                "joints": list(self._damping["joints"]),
                "left_s": round(max(0.0, ESTOP_DAMP_S - (time.monotonic()
                                                         - self._damping["t0"])), 2)},
            "all_calibrated": all(a.calibrated for a in self.adapters.values()),
            "gain_scale": self.gain_scale,
            "reference_poses": sorted(set(REFERENCE_POSES) - set(BLOCKED_REFERENCE_POSES)),
            "homing": self._homing.report() if self._homing is not None else None,
            "move_duration": self.move_duration,
            "loop": self.loop.stats() if hasattr(self, "loop") else None,
            "joints": joints,
        }

    def _tx_queue_problem(self) -> Optional[str]:
        """Why a CAN interface's transmit queue is too short for `enable` (the warning or
        refusal text), None if every one is fine or isn't SocketCAN."""
        short = {ch: n for ch in self._can_channels
                 if (n := tx_queue_len(ch)) is not None and n < MIN_TX_QUEUE}
        if not short:
            return None
        return (f"CAN transmit queue too short {short} (frames; at least {MIN_TX_QUEUE}): "
                f"`enable` sends more at once (ENOBUFS, 'No buffer space available'), and "
                f"a replugged adapter comes back with 10. "
                + "; ".join(f"sudo ip link set {ch} txqueuelen 1000" for ch in short)
                + " (setup/99-dodo-can.rules sets it at plug-in, once installed)")

    def _ctl_enable(self, _args: dict) -> dict:
        """Bumpless, fail-closed enable.

        0. Every joint must be calibrated (measured sign; ODrive: `calibrate` this
           session) and have measured stops: otherwise its angles, clamps and
           commands mean nothing.
        1. ODrives must already be chatting (cyclic encoder feedback) — refuse
           a blind enable. Set their PD gains over CAN, then preset each input_pos
           to the MEASURED shaft position while still idle, so closed-loop entry
           holds in place (otherwise the axis would jump to a stale/zero setpoint).
        2. Enable the fleet, then probe the Damiaos with a zero-gain limp frame
           (they only report state once enabled). Silent joint -> disable all,
           refuse. Then hold each Damiao at its measured position.
        3. Joints resting OUTSIDE the command band (e.g. at a stop) are slowly
           "unparked" to the band edge so the first streamed command never causes
           a step jump.
        """
        if self._estopped:
            raise RuntimeError(f"e-stopped ({self._estop_reason}) — estop_reset first")
        if self._enabled:
            return {"enabled": True, "unparking": {}}
        if self._homing_active():
            raise RuntimeError("refusing to enable while homing (status: homing)")
        problem = self._tx_queue_problem()
        if problem:
            raise RuntimeError(f"refusing to enable: {problem}")
        parked_short = {n for n, r in (self._homing.results.items() if self._homing
                                       else ()) if r.get("park_reached") is False}

        def why_not(n: str, a: _JointAdapter) -> str:
            if not a.measured:
                return "sign/zero not measured (joint_calib.py)"
            if not a.calibrated and n in parked_short:
                return ("the last `home` left it short of `straight`: not trusted (caught, "
                        "or lost encoder counts). odrive_calibrate, then home again")
            if not a.calibrated:
                return "no ctl `calibrate` this session"
            return "no measured stops (calibrate_joints.py --limits)"
        not_ready = {n: why_not(n, a) for n, a in self.adapters.items()
                     if not (a.measured and a.calibrated and a.band)}
        if not_ready:
            raise RuntimeError(f"refusing to enable: {not_ready}")
        busy = self._busy_drives()
        if busy:
            raise RuntimeError(f"refusing to enable: drives still busy {busy}")

        states = {n: a.read_state() for n, a in self.adapters.items()}
        faults = {n: st["fault"] for n, st in states.items() if st["fault"]}
        if faults:
            raise RuntimeError(f"refusing to enable, drive faults: {faults}. "
                               f"(`odrive_calibrate` clears and retries an ODrive; or "
                               f"leave the joint out: motor_service --only ...)")
        silent_od = [n for n, a in self.adapters.items()
                     if a.is_odrive and not states[n]["has_feedback"]]
        if silent_od:
            raise RuntimeError(
                f"no encoder feedback from {silent_od} — check power/CAN wiring "
                f"and that odrive_can_setup.py turned on cyclic feedback. "
                f"Refusing to enable blind.")

        try:
            return self._energize(states)
        except Exception as e:
            # Fail closed: whatever got energized before the error goes limp again
            # (2026-12-10: a CAN send failing mid-enable left three ODrives in closed
            # loop, and likely the hips enabled, for 10 s while the service said
            # "disabled"; HANDOFF log 2026-12-10 (b)).
            self._disable_all()
            self._enabled = False
            for a in self.adapters.values():
                a.target_rad = None
            if isinstance(e, RuntimeError):
                raise
            raise RuntimeError(f"enable failed: {type(e).__name__}: {e}. Every motor "
                               f"disabled again (fail closed).") from e

    def _energize(self, states: Dict[str, dict]) -> dict:
        """`enable`'s steps 1-3, its checks passed: the gains and limits in, the ODrives'
        setpoints preset, the fleet enabled, the Damiaos probed, each joint held where
        it is (or unparked). Raises on any failure; _ctl_enable then disables every
        motor again."""
        # ODrive: preset the setpoint at the measured position BEFORE closing the
        # loop. Joint-level send (unclamped) on purpose: at the boot pose the leg
        # sits outside the safety band, and holding it exactly where it is beats
        # yanking it to the band edge.
        for n, a in self.adapters.items():
            a.apply_gains(self.gain_scale)
            if a.is_odrive:
                # The saved limits, in case a homing was cut short (service killed)
                # and left a drive's current capped in its RAM.
                a.joint.restore_limits()
                a.joint.send_position(states[n]["pos_native"])

        self._enable_all()

        # ODrive: closed loop is a REQUEST the drive may refuse (NOT_CALIBRATED after
        # a power cycle) without any error bit. Wait for every heartbeat to say so.
        deadline = time.monotonic() + CLOSED_LOOP_TIMEOUT_S
        while True:
            refused = [a for a in self.adapters.values()
                       if a.is_odrive and a.joint.axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL]
            if not refused or time.monotonic() > deadline:
                break
            time.sleep(0.02)
        if refused:
            self._disable_all()
            why = {a.name: f"{axis_state_name(a.joint.axis_state)}, "
                           f"{procedure_result_name(a.joint.procedure_result)}"
                   for a in refused}
            hint = ""
            if any(a.joint.procedure_result == PROCEDURE_NOT_CALIBRATED for a in refused):
                hint = (" NOT_CALIBRATED = the drive's motor/encoder calibration is lost "
                        "at every power-up: legs hanging free, ctl `odrive_calibrate`, "
                        "then `calibrate pose=straight` again.")
            raise RuntimeError(f"ODrive(s) didn't enter closed loop: {why}. Fleet "
                               f"disabled again (fail closed).{hint}")

        # Damiao: limp probe (zero torque) so they start reporting, then re-read.
        if self.dm_joints:
            for j in self.dm_joints:
                j.send_limp()
            time.sleep(0.05)
            silent_dm = []
            for j in self.dm_joints:
                n = j.cfg.name
                states[n] = self.adapters[n].read_state()
                if not states[n]["has_feedback"]:
                    silent_dm.append(n)
            if silent_dm:
                self._disable_all()
                raise RuntimeError(
                    f"no feedback from Damiao {silent_dm} after limp probe — "
                    f"check power/CAN ids. Fleet disabled again (fail closed).")

        # Hold in place / unpark toward the command band.
        unparking = {}
        for n, a in self.adapters.items():
            q = states[n]["pos_rad"]
            tgt = a.clamp_rad(q)
            if abs(tgt - q) > 1e-6:
                a.joint.start_move(a.to_native(tgt), duration=UNPARK_DURATION_S)
                unparking[n] = {"from_rad": round(q, 4), "to_rad": round(tgt, 4),
                                "duration_s": UNPARK_DURATION_S}
            else:
                a.joint.send_position(states[n]["pos_native"])
            a.target_rad = tgt
        self._enabled = True
        self._enabled_at = time.monotonic()   # Damiao silence is counted from here
        # Re-arm the command watchdog for the new session.
        self._got_cmd = False
        if unparking:
            log.info("fleet ENABLED, unparking %s to the safety band over %.1fs",
                     sorted(unparking), UNPARK_DURATION_S)
        else:
            log.info("fleet ENABLED (holding measured positions)")
        return {"enabled": True, "unparking": unparking}

    def _ctl_disable(self, _args: dict) -> dict:
        self._end_damping("ctl disable")
        self._disable_all()
        if self._homing_active():
            self._homing.cancel("cancelled by `disable`")
        self._enabled = False
        for a in self.adapters.values():
            a.target_rad = None
        self._got_cmd = False
        log.info("fleet DISABLED")
        return {"enabled": False}

    def _ctl_calibrate(self, args: dict) -> dict:
        """Per-session calibration of the ODrive joints (knees, ankles): they are
        physically in reference pose `pose` (fleet_config.REFERENCE_POSES) right now,
        so each one's current reading becomes that angle. The Damiaos keep their
        measured zeros (joint_calib.py). Only while DISABLED; no default pose, so
        nobody calibrates against a pose the robot isn't in."""
        pose = args.get("pose")
        if pose in BLOCKED_REFERENCE_POSES:
            raise RuntimeError(f"pose={pose} is blocked: {BLOCKED_REFERENCE_POSES[pose]}")
        if pose not in REFERENCE_POSES:
            usable = sorted(set(REFERENCE_POSES) - set(BLOCKED_REFERENCE_POSES))
            raise RuntimeError(f"say which pose the knees and ankles are in: "
                               f"pose={'|'.join(usable)} (got {pose!r})")
        if self._enabled:
            raise RuntimeError("refusing calibrate while enabled — disable first")
        self._refuse_while_damping("calibrate")
        if self._homing_active():
            raise RuntimeError("refusing calibrate while homing (status: homing)")
        todo = {n: a for n, a in self.adapters.items() if a.is_odrive}
        missing = sorted(set(todo) - set(REFERENCE_POSES[pose]))
        if missing:
            raise RuntimeError(f"reference pose '{pose}' has no angle for {missing}")
        # "lo"/"hi" against joint_calib.py's stops, the ones this frame will clamp and
        # e-stop with (a homing's session stops belong to its own frame).
        try:
            ref = real2sim.resolve_pose(
                {n: q for n, q in REFERENCE_POSES[pose].items() if n in todo},
                {n: a.stops_file for n, a in todo.items()})
        except ValueError as e:
            raise RuntimeError(f"reference pose '{pose}': {e}") from None
        busy = self._busy_drives()
        if busy:
            raise RuntimeError(f"drives still busy {busy}: wait for odrive_calibrate to "
                               f"finish (status), then put the legs in the reference pose")
        unmeasured = sorted(n for n, a in todo.items() if not a.measured)
        if unmeasured:
            raise RuntimeError(f"{unmeasured}: sign not measured (joint_calib.py); "
                               f"calibrate_joints.py first")
        states = {n: a.read_state() for n, a in todo.items()}
        silent = sorted(n for n, st in states.items() if not st["has_feedback"])
        if silent:
            raise RuntimeError(f"{silent}: no encoder feedback — check power/CAN "
                               f"(cannot calibrate a silent joint)")
        for n, a in todo.items():
            a.set_stops(None)
            a.calibrate_at(states[n]["pos_native"], ref[n])
        log.info("calibrate(%s): %s now read %s rad — VERIFY (visualize_hardware.py "
                 "before, `status` after) before enabling!", pose, sorted(todo),
                 {n: ref[n] for n in sorted(todo)})
        return {"pose": pose, "assumed_rad": {n: ref[n] for n in sorted(todo)},
                "note": "the knees/ankles must BE in this pose now. Damiao zeros "
                        "untouched (measured, persistent)."}

    def _ctl_set_zero(self, _args: dict) -> dict:
        """Kept for old scripts: = calibrate pose=straight (legs hanging straight).
        It used to zero every joint, Damiaos included, at whatever pose the robot was
        in; their measured zeros are better than a by-eye pose."""
        return self._ctl_calibrate({"pose": "straight"})

    def _ctl_gains(self, args: dict) -> dict:
        """scale=<s>: the PD at s x fleet_config's kp (kd x sqrt s, same damping
        ratio), 0 < s <= MAX_GAIN_SCALE. Applies at once (also while enabled) and at
        every later enable."""
        if "scale" in args:
            s = float(args["scale"])
            if not 0.0 < s <= MAX_GAIN_SCALE:
                raise RuntimeError(f"scale {s}: must be in (0, {MAX_GAIN_SCALE}]")
            self.gain_scale = s
            if self._enabled:
                for a in self.adapters.values():
                    if not a.idled:
                        a.apply_gains(s)
            log.info("gain scale %.2f%s", s, " (applied)" if self._enabled
                     else " (applies at enable)")
        return {"gain_scale": self.gain_scale,
                "gains": {n: {"kp": round(a.kp * self.gain_scale, 2),
                              "kd": round(a.kd * math.sqrt(self.gain_scale), 3)}
                          for n, a in self.adapters.items()}}

    def _refuse_while_damping(self, what: str) -> None:
        """The drives are still in their loops while the e-stop damps (ESTOP_DAMP_S)."""
        if self._damping is not None:
            raise RuntimeError(f"refusing {what} while the e-stop damps the joints "
                               f"(ends within {ESTOP_DAMP_S:.0f} s; ctl disable ends it now)")

    def _homing_active(self) -> bool:
        return self._homing is not None and self._homing.active

    def _ctl_home(self, args: dict) -> dict:
        """Home the knees and ankles against their hard stops (fleet_config.HOMING_*),
        robot on the gantry, legs hanging free, while DISABLED. THE KNEE/ANKLE MOTORS
        MOVE: both legs at once, feet first, each joint slowly into its stops with its
        drive's current capped (1.5 A: ~1.1 Nm at the joint), then the legs to the
        park pose (`straight`) and limp. Non-blocking, ~1 min (~2 one joint at a time):
        `status` shows `homing` (each moving joint's phase, then per joint the stop,
        travel, push, and the stop's angle in the frame it had before). Any check that
        trips e-stops (see _Homing).

        Args: current=<A> (default HOMING_CURRENT_A, at most HOMING_MAX_CURRENT_A),
        speed=<rad/s>, joints=[...] (default all; a knee needs its foot),
        zero=<bool> (default fleet_config.HOMING_SETS_ZERO). zero=true takes each
        joint's zero from its stop; zero=false only MEASURES the stops in the frame
        `calibrate` gave, which stays (refused uncalibrated). far=<bool> (default
        fleet_config.HOMING_FAR_STOPS): each joint's other stop too, the range checked;
        both become the session's limits. parallel=<bool> (default
        fleet_config.HOMING_PARALLEL): both legs at once; false: one joint at a time."""
        if self._estopped:
            raise RuntimeError(f"e-stopped ({self._estop_reason}) — estop_reset first")
        if self._enabled:
            raise RuntimeError("refusing home while enabled — disable first")
        if self._homing_active():
            raise RuntimeError("already homing (status: homing)")
        current = float(args.get("current", HOMING_CURRENT_A))
        if not 0.0 < current <= HOMING_MAX_CURRENT_A:
            raise RuntimeError(f"current {current} A: must be in (0, {HOMING_MAX_CURRENT_A}]")
        too_high = {n: amps for n, amps in HOMING_PARK_CURRENT_A_BY_JOINT.items()
                    if not 0.0 < amps <= HOMING_MAX_CURRENT_A}
        if too_high:
            raise RuntimeError(f"fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT {too_high}: "
                               f"each must be in (0, {HOMING_MAX_CURRENT_A}] A")
        speed = float(args.get("speed", HOMING_SPEED_RAD_S))
        if not 0.0 < speed <= HOMING_MAX_SPEED_RAD_S:
            raise RuntimeError(f"speed {speed} rad/s: must be in (0, {HOMING_MAX_SPEED_RAD_S}]")
        zero = args.get("zero", HOMING_SETS_ZERO)
        far = args.get("far", HOMING_FAR_STOPS)
        parallel = args.get("parallel", HOMING_PARALLEL)
        for k, v in (("zero", zero), ("far", far), ("parallel", parallel)):
            if not isinstance(v, bool):
                raise RuntimeError(f"{k}={v!r}: true or false")
        if zero and not HOMING_SETS_ZERO:
            raise RuntimeError(
                "zero=true is off (fleet_config.HOMING_SETS_ZERO): the homing stops' "
                "angles in joint_calib.py aren't re-measured yet, and a zero taken from "
                "them could be off by up to ~0.4 rad (the knee folds). Measure them: "
                "`calibrate pose=straight`, then home zero=false")
        fleet = [n for n in HOMING_STOPS if n in self.adapters]
        want = args.get("joints") or fleet
        bad = sorted(set(want) - set(fleet))
        if bad:
            raise RuntimeError(f"no homing stop for {bad} in this fleet "
                               f"(fleet_config.HOMING_STOPS: {fleet})")
        names = [n for n in HOMING_STOPS if n in want]      # fleet_config's order
        if not names:
            raise RuntimeError("no ODrive joint to home in this fleet")
        apart = {n: HOMING_AFTER[n] for n in names
                 if HOMING_AFTER.get(n) is not None and HOMING_AFTER[n] not in names}
        if apart:
            raise RuntimeError(f"home these together with the joint each comes after "
                               f"(held at its stop meanwhile): {apart}")
        busy = self._busy_drives()
        if busy:
            raise RuntimeError(f"drives still busy {busy}: wait for odrive_calibrate to "
                               f"finish (status)")
        park = REFERENCE_POSES.get(HOMING_PARK_POSE, {})
        for n in names:
            a = self.adapters[n]
            st = a.read_state()
            cfg = a.joint.cfg
            why = ("sign not measured (joint_calib.py)" if not a.measured
                   else "no measured stops (calibrate_joints.py --limits)" if not a.stops
                   else "no encoder feedback: check power/CAN" if not st["has_feedback"]
                   else f"drive fault: {st['fault']}" if st["fault"]
                   else ("fleet_config.OD_JOINTS has no vel_limit/current_limit to set "
                         "back afterwards") if cfg.vel_limit is None or cfg.current_limit is None
                   else f"no angle in the park pose {HOMING_PARK_POSE!r}" if n not in park
                   else ("zero=false measures the stop in the current frame: "
                         "`calibrate pose=straight` first") if not zero and not a.calibrated
                   else None)
            if why:
                raise RuntimeError(f"refusing home: {n}: {why}")
        self._homing = _Homing(self, names, current, speed, zero, far, parallel)
        push = {n: round(self._homing.cap_nm(n), 2) for n in names}
        raised = {n: self._homing.park_current_a(n) for n in names
                  if self._homing.park_current_a(n) > current}
        park_note = (" (" + ", ".join(f"{n} at {a:.1f} A" for n, a in raised.items()) + ")"
                     if raised else "")
        log.warning("home %s (%s%s): THE KNEE/ANKLE MOTORS MOVE, %s, into their stops "
                    "at %.2f rad/s, current capped at %.1f A (%s Nm); then the legs to "
                    "`%s`%s and limp", names,
                    "zeros from the stops" if zero else "measuring, frames kept",
                    ", both stops" if far else "",
                    "both legs at once" if parallel else "one joint at a time",
                    speed, current, push, HOMING_PARK_POSE, park_note)
        # A leg: ~55 s with both stops (~25 s without) at 0.3 rad/s, ~80 % of it the
        # approaches; side by side, the legs take one leg's time.
        legs = 1 if parallel else len({_leg(n) for n in names})
        est = legs * (55 if far else 25) * (0.2 + 0.8 * 0.3 / speed)
        return {"started": names, "mode": "zero" if zero else "measure", "far": far,
                "parallel": parallel, "current_a": current, "push_nm": push,
                "park_current_a": raised,
                "speed_rad_s": speed, "park_pose": HOMING_PARK_POSE,
                "note": f"~{max(5, 5 * round(est / 5))} s. Watch status homing; robot on "
                        f"the gantry, legs free. `disable` stops it (the legs go limp)."}

    def _busy_drives(self) -> Dict[str, str]:
        """ODrives in a state other than IDLE while the fleet is disabled: calibrating."""
        return {n: axis_state_name(a.joint.axis_state) for n, a in self.adapters.items()
                if a.is_odrive and a.joint.axis_state not in (AXIS_STATE_IDLE,)}

    def _ctl_odrive_calibrate(self, args: dict) -> dict:
        """Run each ODrive's FULL_CALIBRATION_SEQUENCE (joints=[...], default all):
        once per power-up, legs hanging free, while DISABLED. THE MOTORS MOVE: a beep,
        then each knee/ankle turns 8-16 deg and back (the right knee ends ~7 deg off:
        its index search). It clears the drives' latched errors first. ~16 s,
        non-blocking: `status` shows
        each drive's state (back to IDLE when done) and procedure_result (SUCCESS).
        Voids those joints' calibration: `calibrate pose=...` again afterwards."""
        if self._enabled:
            raise RuntimeError("refusing odrive_calibrate while enabled — disable first")
        self._refuse_while_damping("odrive_calibrate")
        if self._homing_active():
            raise RuntimeError("refusing odrive_calibrate while homing (status: homing)")
        names = args.get("joints") or [n for n, a in self.adapters.items() if a.is_odrive]
        bad = [n for n in names if n not in self.adapters or not self.adapters[n].is_odrive]
        if bad:
            raise RuntimeError(f"not ODrive joints of this fleet: {bad}")
        silent = [n for n in names if not self.adapters[n].read_state()["has_feedback"]]
        if silent:
            raise RuntimeError(f"{silent}: no feedback — check power/CAN")
        for n in names:
            self.adapters[n].joint.clear_errors()    # a latched error would block it
        time.sleep(0.05)
        for n in names:
            a = self.adapters[n]
            a.joint.request_calibration()
            a.calibrated = False          # the rotor moves; the joint zero is redone after
            a.set_stops(None)
        log.warning("odrive_calibrate: %s — the knee/ankle motors MOVE now (beep, then "
                    "8-16 deg and back, ~16 s); then straighten the legs and "
                    "calibrate pose=straight again", names)
        return {"started": names,
                "note": "~15 s. Watch status joints.<name>.drive: state back to IDLE "
                        "and procedure_result SUCCESS; then calibrate pose=straight"}

    def _ctl_estop_reset(self, _args: dict) -> dict:
        if not self._estopped:
            return {"was_estopped": False}
        self._end_damping("ctl estop_reset")
        self._estopped = False
        self._estop_reason = ""
        self._got_cmd = False
        self._start_time = time.monotonic()     # fresh startup grace
        for a in self.adapters.values():
            a.idled = False
            if a.is_odrive:
                a.joint.clear_errors()      # else a latched drive error blocks enable
        # A joint that is still silent trips the watchdog again after the grace:
        # resetting doesn't make a dead bus alive.
        log.warning("e-stop RESET — motors remain disabled; 'enable' to resume")
        return {"was_estopped": True, "enabled": self._enabled}

    # ── command path ──────────────────────────────────────────────
    def _apply_command(self, cmd: ipc.MotorCommands):
        if self._estopped:
            return
        if not self._enabled:
            if self._last_cmd_seq is None or cmd.seq != self._last_cmd_seq:
                log.warning("motor_commands arriving while DISABLED — ignoring "
                            "(dodo_ctl enable first)")
            self._last_cmd_seq = cmd.seq
            return
        self._got_cmd = True
        self._last_cmd_time = time.monotonic()
        self._last_cmd_seq = cmd.seq

        for name, a in self.adapters.items():
            if a.idled:
                continue
            target_rad = cmd.target_pos[ipc.JOINT_INDEX[name]]
            if ipc.no_command(target_rad):
                continue
            q = a.clamp_rad(float(target_rad))
            if abs(q - float(target_rad)) > 1e-6:
                log.warning("%s: target %+.3f rad clamped to %+.3f rad (measured stops "
                            "- margin)", a.name, float(target_rad), q)
            a.joint.start_move(a.to_native(q), duration=self.move_duration)
            a.target_rad = q

    # ── state publishing ──────────────────────────────────────────
    def _publish_states(self, states: Dict[str, dict]):
        n = ipc.N_JOINTS
        pos, vel, tau = [0.0] * n, [0.0] * n, [0.0] * n
        jflags = [0] * n
        for name, st in states.items():
            i = ipc.JOINT_INDEX[name]
            a = self.adapters[name]
            pos[i], vel[i], tau[i] = st["pos_rad"], st["vel_rad"], st["torque"]
            f = 0
            if st["has_feedback"]:
                f |= ipc.JF_HAS_FEEDBACK
            if self._enabled and not a.idled and not self._estopped:
                f |= ipc.JF_ENABLED
            if a.idled:
                f |= ipc.JF_IDLED
            if a.calibrated:
                f |= ipc.JF_CALIBRATED
            if st["fault"]:
                f |= ipc.JF_FAULT
            jflags[i] = f
        g = 0
        if self._estopped:
            g |= ipc.GF_ESTOPPED
        if all(a.calibrated for a in self.adapters.values()):
            g |= ipc.GF_ALL_CALIBRATED
        if self._enabled:
            g |= ipc.GF_ENABLED
        self.state_pub.send(ipc.MotorStates(
            pos=pos, vel=vel, torque=tau, joint_flags=jflags, global_flags=g))

    # ── safety ────────────────────────────────────────────────────
    def _safety_check(self, states: Dict[str, dict]):
        if time.monotonic() - self._start_time < STARTUP_GRACE_S:
            return
        for name, st in states.items():
            if not st["has_feedback"]:
                continue        # stale numbers aren't judged; _watchdog_check owns silence
            a = self.adapters[name]
            if a.idled:
                continue
            if st["fault"]:
                # Enabled: stop everything. Disabled there's nothing to stop, and an
                # e-stop would send IDLE to every drive, cancelling the calibrations
                # of the others (2026-11-05: one bad knee motor did exactly that).
                # Reported instead; `enable` refuses while it lasts.
                if self._enabled:
                    self._estop(f"{name} reported fault: {st['fault']}")
                    return
                if self._fault_logged.get(name) != st["fault"]:
                    log.warning("%s: %s (motors disabled: reported, not an e-stop; "
                                "`enable` refuses while it lasts)", name, st["fault"])
                    self._fault_logged[name] = st["fault"]
                continue
            self._fault_logged.pop(name, None)
            if (self._enabled and a.is_odrive
                    and a.joint.axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL):
                r = a.joint.drive_report()
                self._estop(f"{name} left closed loop ({r['state']}, "
                            f"{r['procedure_result']}, disarm_reason {r['disarm_reason']})")
                return
            if abs(st["vel_rad"]) > a.vel_limit_rad:
                self._estop(f"{name} velocity {abs(st['vel_rad']):.2f} > "
                            f"{a.vel_limit_rad:.2f} rad/s")
                return
            # An uncalibrated ODrive's angle means nothing yet: not judged.
            if a.stops is not None and a.calibrated:
                p = st["pos_rad"]
                lo, hi = a.stops
                if p < lo - POS_OVERTRAVEL_MARGIN or p > hi + POS_OVERTRAVEL_MARGIN:
                    self._estop(f"{name} position {p:+.3f} rad past its measured stops "
                                f"[{lo:+.3f},{hi:+.3f}] (+{POS_OVERTRAVEL_MARGIN} rad)")
                    return
            if abs(st["torque"]) > a.torque_idle_limit:
                self._idle_joint(name, f"torque {abs(st['torque']):.2f} > "
                                       f"{a.torque_idle_limit:.2f} Nm "
                                       f"(0.8 x {a.rated_torque:.0f} Nm rated)")

    def _silent_for(self, a: _JointAdapter, now: float) -> Optional[float]:
        """How long a joint has been silent while it SHOULD be talking, or None
        if it isn't expected to talk right now."""
        age = a.joint.feedback_age()
        if a.is_odrive:
            # ODrives stream cyclic feedback whether enabled or not, so once heard
            # they must keep talking. Never heard = not expected (and `enable` /
            # `calibrate` refuse a joint without fresh feedback).
            return age
        # A Damiao only answers frames, which the main loop sends every tick
        # while enabled. Disabled, silence is normal. Count from the enable so
        # a reply from before it doesn't make a fresh session look silent.
        if not self._enabled:
            return None
        since_enable = now - self._enabled_at
        return since_enable if age is None else min(age, since_enable)

    def _watchdog_check(self):
        now = time.monotonic()
        if now - self._start_time < STARTUP_GRACE_S or self._estopped:
            return
        # Command watchdog: only while enabled and once the stream has started.
        if self._enabled and self._got_cmd and (now - self._last_cmd_time) > CMD_WATCHDOG_S:
            self._estop(f"no motor_commands for {now - self._last_cmd_time:.2f}s "
                        f"(> {CMD_WATCHDOG_S}s watchdog)")
            return
        for name, a in self.adapters.items():
            if a.idled:
                continue
            silent = self._silent_for(a, now)
            if silent is None or silent <= FB_WATCHDOG_S:
                continue
            note = ""
            if a.is_odrive and a.calibrated:
                # We can't tell a bus glitch from a reboot, and a rebooted ODrive
                # re-zeroes its encoder: the boot-pose mapping is void either way.
                a.calibrated = False
                note = (" — its calibration is void (a rebooted ODrive re-zeroes its "
                        "encoder): reference pose, then ctl `calibrate` again")
            self._estop(f"{name} feedback silent for {silent:.2f}s "
                        f"(> {FB_WATCHDOG_S}s watchdog){note}")
            return

    def _idle_joint(self, name: str, reason: str):
        a = self.adapters[name]
        if a.idled:
            return
        a.idled = True
        log.error("IDLE %s: %s. Disabling this motor.", name, reason)
        try:
            a.joint.disable()
        except Exception as e:
            log.error("%s: disable failed: %s", name, e)

    def _estop(self, reason: str):
        if self._estopped:
            return
        was_enabled = self._enabled
        self._estopped = True
        self._estop_reason = reason
        self._enabled = False
        damped = (self._start_damping() if was_enabled and not self._homing_active()
                  else [])
        if damped:
            log.error("E-STOP: %s. Damping %s (kp 0, kd only) for %.1f s, then all "
                      "motors limp.", reason, ", ".join(damped), ESTOP_DAMP_S)
            return
        log.error("E-STOP: %s. Disabling all motors.", reason)
        self._disable_all()
        if self._homing_active():
            self._homing._finish(reason)   # limits back; an unparked leg uncalibrated

    def _start_damping(self) -> List[str]:
        """The e-stop's damping (ESTOP_DAMP_S): every joint still in its loop (talking,
        no fault, not idled; an ODrive in closed loop) to kp 0 with its kd; any other
        joint disabled now. Returns the damped joints ([]: none, nothing started)."""
        if ESTOP_DAMP_S <= 0:
            return []
        damped = []
        for name, a in self.adapters.items():
            st = a.read_state()
            if (not a.idled and st["has_feedback"] and not st["fault"]
                    and (not a.is_odrive
                         or a.joint.axis_state == AXIS_STATE_CLOSED_LOOP_CONTROL)):
                try:
                    a.damping_gains()
                    a.send_damping()
                    damped.append(name)
                    continue
                except Exception as e:
                    log.error("%s: damping failed (%s): disabling it", name, e)
            try:
                a.joint.disable()
            except Exception as e:
                log.error("%s: disable failed: %s", name, e)
        if damped:
            now = time.monotonic()
            self._damping = {"joints": damped, "t0": now, "gains_t": now}
        return damped

    def _damping_tick(self) -> None:
        """One loop tick of the e-stop's damping; over after ESTOP_DAMP_S."""
        d = self._damping
        now = time.monotonic()
        if now - d["t0"] >= ESTOP_DAMP_S:
            self._end_damping(f"after {ESTOP_DAMP_S:.1f} s")
            return
        resend = now - d["gains_t"] >= ESTOP_DAMP_GAINS_EVERY_S
        if resend:
            d["gains_t"] = now
        for name in d["joints"]:
            a = self.adapters[name]
            if a.idled:
                continue
            try:
                if resend:
                    a.damping_gains()
                a.send_damping()
            except Exception as e:
                log.error("%s: damping frame failed: %s", name, e)

    def _damping_check(self, states: Dict[str, dict]) -> None:
        """While damping: a joint that isn't being braked ends it at once (limp)."""
        d = self._damping
        if d is None:
            return
        into = time.monotonic() - d["t0"]
        for name in d["joints"]:
            a, st = self.adapters[name], states[name]
            if a.idled:
                continue
            v = abs(st["vel_rad"])
            why = None
            if not st["has_feedback"]:
                why = f"{name} silent"
            elif st["fault"]:
                why = f"{name} reported fault: {st['fault']}"
            elif a.is_odrive and a.joint.axis_state != AXIS_STATE_CLOSED_LOOP_CONTROL:
                why = f"{name} left closed loop ({axis_state_name(a.joint.axis_state)})"
            elif v > ESTOP_RUNAWAY_FACTOR * a.vel_limit_rad:
                why = (f"{name} at {v:.2f} rad/s > {ESTOP_RUNAWAY_FACTOR:g} x "
                       f"{a.vel_limit_rad:.2f}: a runaway, not braked")
            elif into > ESTOP_DAMP_SLOW_S and v > a.vel_limit_rad:
                why = (f"{name} still at {v:.2f} rad/s {into:.2f} s into the damping: "
                       f"not braked")
            if why:
                self._end_damping(why)
                return

    def _end_damping(self, why: str) -> None:
        """The e-stop's damping is over: the whole fleet limp, as an e-stop always was,
        and the ODrives' PD gains back in their RAM (homing and `enable` set their own,
        but nothing should find a drive left at kp 0)."""
        if self._damping is None:
            return
        self._damping = None
        log.error("E-STOP damping over (%s): disabling all motors.", why)
        self._disable_all()
        for a in self.adapters.values():
            if a.is_odrive:
                try:
                    a.apply_gains(self.gain_scale)
                except Exception as e:
                    log.error("%s: restoring its gains failed: %s", a.name, e)

    # ── main loop ─────────────────────────────────────────────────
    def run(self):
        self.loop = ipc.RateLoop(self.rate_hz, name="motor_service")
        last_stats = time.monotonic()
        try:
            while not self._stop.is_set():
                # 1) rare ops (never blocks)
                self.ctl.poll_once(self._ctl_handlers)
                if self._stop.is_set():
                    break
                # 2) newest command only
                cmd = self.cmd_sub.latest()
                if cmd is not None:
                    self._apply_command(cmd)
                # 2b) homing, while disabled: one step
                if self._homing_active():
                    self._homing.tick()
                # 3) drive ramps / hold targets (only when actively controlled)
                if self._enabled and not self._estopped:
                    for joint in self.joints:
                        if self.adapters[joint.cfg.name].idled:
                            continue
                        try:
                            joint.update()
                        except Exception as e:
                            log.error("%s: update failed: %s", joint.cfg.name, e)
                # 3b) the e-stop's damping (ESTOP_DAMP_S), while it lasts
                elif self._damping is not None:
                    self._damping_tick()
                # 4) read + publish + protect (also while disabled/e-stopped:
                #    consumers must SEE the state, not lose the stream)
                states = {name: a.read_state() for name, a in self.adapters.items()}
                self._publish_states(states)
                self._safety_check(states)
                self._watchdog_check()
                self._damping_check(states)

                if time.monotonic() - last_stats > 10.0:
                    log.debug(self.loop.stats_str())
                    last_stats = time.monotonic()
                self.loop.sleep()
        except KeyboardInterrupt:
            pass
        finally:
            log.info(self.loop.stats_str())
            self.shutdown()

    # ── shutdown ──────────────────────────────────────────────────
    def shutdown(self):
        log.info("shutting down: disabling motors.")
        self._stop.set()
        if self._homing_active():
            self._homing.cancel("cancelled: motor_service shut down")
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=1.0)
        self._end_damping("motor_service shut down")
        self._disable_all()
        if self.dm_controller is not None:
            try:
                self.dm_controller.shutdown()
            except Exception as e:
                log.error("Damiao shutdown failed: %s", e)
        if self.od_bus is not None:
            try:
                self.od_bus.shutdown()
            except Exception:
                pass
        for s in (self.state_pub, self.cmd_sub, self.ctl):
            try:
                s.close()
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dm-channel", default=DM_CHANNEL)
    ap.add_argument("--od-channel", default=OD_CHANNEL,
                    help="same as --dm-channel to run both motor types on one adapter")
    ap.add_argument("--bustype", default=BUSTYPE)
    ap.add_argument("--rate", type=float, default=200.0, help="control loop Hz")
    ap.add_argument("--move-duration", type=float, default=0.0,
                    help="ramp time per received command; 0 = track directly (policy)")
    ap.add_argument("--gain-scale", type=float, default=1.0,
                    help="PD at this fraction of fleet_config's kp (kd x sqrt), "
                         f"(0, {MAX_GAIN_SCALE}]; ctl `gains` changes it live")
    ap.add_argument("--only", default=None,
                    help="comma-separated joint names for a bench subset, "
                         "e.g. hip_left,lower_leg_left")
    ap.add_argument("--log-level", default="INFO")
    ap.add_argument("--native-policy", metavar="MODEL.onnx",
                    help="prepare this C++ policy after calibration; start it with ctl native_start")
    ap.add_argument("--native-binary", metavar="PATH", help="override native/build/dodo_policy")
    ap.add_argument("--pose", metavar="KEYFRAME",
                    help="start pose for --native-policy (default: policy pose)")
    args, native_args = ap.parse_known_args()
    if not args.native_policy and native_args:
        ap.error("unrecognized arguments: " + " ".join(native_args))
    if not args.native_policy and (args.native_binary or args.pose):
        ap.error("--native-binary and --pose require --native-policy")
    if args.native_policy and (args.bustype != BUSTYPE or args.only):
        ap.error("--native-policy requires the full SocketCAN fleet")

    logging.basicConfig(level=args.log_level.upper(),
                        format="%(asctime)s %(name)s %(levelname)s: %(message)s")
    only = [s.strip() for s in args.only.split(",")] if args.only else None
    from native_runtime import DEFAULT_BINARY, NativeHandoff, motor_owner

    with motor_owner(args.bustype) as owner:
        handoff = (NativeHandoff(args.native_binary or DEFAULT_BINARY, args.native_policy,
                                 native_args, args.pose) if args.native_policy else None)
        svc = MotorService(dm_channel=args.dm_channel, od_channel=args.od_channel,
                           bustype=args.bustype, rate_hz=args.rate,
                           move_duration=args.move_duration, only=only,
                           gain_scale=args.gain_scale)
        if handoff:
            def native_start(_args):
                handoff.prepare(svc)
                svc._stop.set()
                return {"starting_native_policy": args.native_policy}

            svc._ctl_handlers["native_start"] = native_start
            log.info("native policy ready. Home the disabled fleet, then ctl native_start.")
        svc.run()
        if handoff and handoff.config is not None:
            handoff.exec(owner)


if __name__ == "__main__":
    main()
