"""
fleet_config.py — the SINGLE SOURCE OF TRUTH for the robot's motors and their limits.

Why this file exists: the motor controller (then a ROS2 node) and `read_motor_state.py`
each used to carry their own hand-copied fleet config with a "kept in sync" comment on
top. They drifted — the ODrive node ids were updated in one and not the other, so the
diagnostic tool would have hunted for nodes 7-10 that no longer exist and reported every
ODrive OFFLINE. A comment is not a mechanism. Import from here instead. (motor_service.py,
the ZMQ port, grew a third copy that went stale the same way — node ids 7-10 and a single
shared bus — until it was switched to this module.)

Import-only: nothing here opens a bus, so the services and every bench tool can share
it.

Joint NAMES match the URDF / IsaacLab articulation, so the whole stack (sim, policy,
services, motors) shares ONE naming scheme with no remapping:
    hip_*       = hip roll     (Damiao)
    upper_leg_* = hip pitch    (Damiao)
    lower_leg_* = knee         (ODrive)
    foot_*      = ankle        (ODrive)
"""

from damiao_joint import DamiaoJointConfig
from odrive_can_joint import OdriveCanJointConfig

# --- CAN buses ------------------------------------------------------------------
# Two buses, one USB-CAN adapter each (the real robot wiring, and the same split the
# WS25 stack used). Separate electrical buses = no cross-talk, no id collisions, and
# no Damiao frame filter needed.
#
# These are the STABLE names from 99-dodo-can.rules, pinned to each adapter's serial.
# Do NOT go back to can0/can1: those are enumeration order, not device identity — adapter
# 0038.. was observed being renamed can0 -> can1 simply by plugging the second one in,
# which silently swaps the Damiao and ODrive buses with no error.
#   sudo ip link set can_dm up type can bitrate 1000000
#   sudo ip link set can_od up type can bitrate 1000000
DM_CHANNEL = "can_dm"
OD_CHANNEL = "can_od"
BUSTYPE = "socketcan"
BITRATE = 1_000_000   # set at OS level: sudo ip link set canX up type can bitrate 1000000

# --- Joint-space PD gains -------------------------------------------------------
# The PD stand's gains, per joint group: dodo_assets' mjcf/scene.xml (Shafeef), which
# sim_service --scene runs. Joint-side units: kp [Nm/rad], kd [Nm s/rad].
#   * Damiao: MIT mode is the same law at the output shaft (tau = kp*(q*-q) +
#     kd*(qd*-qd)), so these go into every MIT frame as they are (damiao_motor:
#     kp 0-500, kd 0-5).
#   * ODrive: a cascaded P-PI on the MOTOR side. motor_service sets it over CAN at
#     enable (real2sim.odrive_gains): vel_integrator_gain 0 makes it a PD, and with
#     N = GEAR_RATIO, K = N^2 pos_gain vel_gain / 2pi, D = N^2 vel_gain / 2pi.
# motor_service --gain-scale / ctl `gains` scales kp by s and kd by sqrt(s) (same
# damping ratio) for soft first tests.
JOINT_KP = {"hip": 150.0, "upper_leg": 150.0, "lower_leg": 50.0, "foot": 50.0}
JOINT_KD = {"hip": 1.5, "upper_leg": 1.5, "lower_leg": 0.8, "foot": 0.8}


def joint_group(joint: str) -> str:
    """'hip', 'upper_leg', 'lower_leg' or 'foot' for a joint name."""
    return joint.rsplit("_", 1)[0]


# --- Damiao hips (roll + pitch) -------------------------------------------------
# ids are already set on the physical motors. motor_type MUST be "4340P": the
# DamiaoJointConfig default is "4310", a much weaker motor (+/-10 Nm vs +/-28 Nm), and
# the preset drives the MIT-mode P/V/T encoding — a wrong one mis-scales every command.
# kp/kd: the PD stand's (JOINT_KP/JOINT_KD above). They were 30/0.5 until 2026-11-05.
DM_JOINTS = [
    DamiaoJointConfig(name="hip_left",        motor_id=0x01, feedback_id=0x11,
                      motor_type="4340P", kp=JOINT_KP["hip"], kd=JOINT_KD["hip"]),  # left hip roll
    DamiaoJointConfig(name="upper_leg_left",  motor_id=0x02, feedback_id=0x12,
                      motor_type="4340P", kp=JOINT_KP["upper_leg"], kd=JOINT_KD["upper_leg"]),  # left hip pitch
    DamiaoJointConfig(name="hip_right",       motor_id=0x05, feedback_id=0x15,
                      motor_type="4340P", kp=JOINT_KP["hip"], kd=JOINT_KD["hip"]),  # right hip roll
    DamiaoJointConfig(name="upper_leg_right", motor_id=0x06, feedback_id=0x16,
                      motor_type="4340P", kp=JOINT_KP["upper_leg"], kd=JOINT_KD["upper_leg"]),  # right hip pitch
]

# --- ODrive knees (lower_leg_*) + ankles (foot_*) -------------------------------
# T-Motor via ODrive, CAN Simple.
#
# NODE IDS ARE 3, 4, 7, 8 — MEASURED OFF THE LIVE BUS 2026-07-16 with
# `odrive_can_scan.py --channel can1`: all four answer RTR and stream cyclic feedback
# at ~100 Hz. These were briefly set to 0-3 here on the belief the web GUI had
# reassigned them; it had NOT (its USB-CAN connect failed with "could not claim
# interface 0" — the gs_usb kernel driver owns the adapter, so the browser never
# reached the drives). The drives are still on last semester's WS25 ids, which
# `dodo_robot_ROS2_WS25/.../canbus_node.launch.py` confirms: can1:3/4/7/8.
# TRUST THE BUS, NOT THE GUI. Re-run the scan after any ODrive reconfiguration.
#
# 3/4/7/8 are also collision-safe even on a SHARED bus (windows 0x060-0x07F, 0x080-
# 0x09F, 0x0E0-0x0FF, 0x100-0x11F never touch the Damiao ids 0x01-0x06 / 0x11-0x16 /
# 0x7FF), so there is no reason to renumber them. Node 0 would NOT be safe — its
# window 0x000-0x01F swallows every Damiao command and feedback id.
#
# The node -> joint assignment below was a placeholder (ascending id = left knee, left
# ankle, right knee, right ankle) until 2026-11-05: the calibration's main pass, which
# picks the motor that MOVED, measured exactly this mapping for all four (joint_calib's
# `motor` fields), and --ratio re-checked the knees and ankles.
#
# Position limits: motor_service clamps in joint radians against the measured stops
# (STOP_MARGIN_RAD, real2sim.command_band); pos_min/pos_max (turns) stay unset.
#
# vel_limit (motor turns/s) and current_limit (motor current_soft_max, A) are the
# drives' SAVED settings: 100 and 10 A on all four. Their torque limit is the current:
# min(motor current_soft_max 10 A, inverter 7 A) x ODRIVE_TORQUE_CONSTANT. Until
# 2026-11-26 the right knee had 3 A, vel_limit 18 and 25 V; `tools/odrive_config.py
# limits` gave it the left knee's (saved; HANDOFF log 2026-11-26 (f)). Backups:
# setup/odrive_config/. motor_service's `home` lowers the current in RAM (Set_Limits)
# and sets these back after; `enable` sets them too, so a homing that was cut short
# (service killed) can't leave a weak drive behind. Change them here if a drive's saved
# limits change.
OD_JOINTS = [
    OdriveCanJointConfig(name="lower_leg_left",  node_id=3, vel_limit=100.0,
                         current_limit=10.0, rated_torque=9.0),
    OdriveCanJointConfig(name="foot_left",       node_id=4, vel_limit=100.0,
                         current_limit=10.0, rated_torque=9.0),
    OdriveCanJointConfig(name="lower_leg_right", node_id=7, vel_limit=100.0,
                         current_limit=10.0, rated_torque=9.0),
    OdriveCanJointConfig(name="foot_right",      node_id=8, vel_limit=100.0,
                         current_limit=10.0, rated_torque=9.0),
]

# Motor-side torque per amp the ODrives are configured with (motor.config.
# torque_constant = 8.27 / KV300, read from all four drives: setup/odrive_config/).
ODRIVE_TORQUE_CONSTANT = 0.027567   # Nm/A

# --- Physical constraints of the legs/body --------------------------------------
# The MECHANICAL STOPS are measured, not configured: joint_calib.py's sim_lo/sim_hi
# (calibrate_joints.py --limits, 2026-11-05), in sim radians, read through
# real2sim.stops(). motor_service e-stops a joint measured past them (+ its
# POS_OVERTRAVEL_MARGIN) and clamps commands STOP_MARGIN_RAD inside them
# (real2sim.command_band). The July JOINT_LIMITS_RAD table that used to be here was in
# the raw motor frame (no sign/zero) and went with the calibration wiring.

# Reference poses for motor_service's ctl `calibrate`: where the ODrive joints (knees,
# ankles) physically ARE when it runs. An ODrive zeroes its encoder at power-up, so this
# is one way its angle is re-established every session; the other is homing (`home`,
# HOMING_STOPS below). The Damiaos keep their measured zero (joint_calib.py)
# across power cycles and aren't touched. Each angle is a number (sim radians) or a
# STOP: "lo" / "hi" = that joint's measured hard stop (joint_calib.py sim_lo / sim_hi,
# real2sim.resolve_pose), so a pose against the stops can never disagree with the stops
# the safety layer clamps to and e-stops at.
#   sit       BLOCKED (BLOCKED_REFERENCE_POSES). The intended reference: knees folded fully (their "lo" stop) and ankles
#             folded fully toe-down ("hi"), pressed there by hand. Repeats to ~0.003 rad
#             at the knees (HANDOFF log 2026-11-26 (e)). From there every command can
#             only move a knee/ankle AWAY from its stop: commands are clamped
#             STOP_MARGIN_RAD inside it, and `enable` unparks to that edge.
#   straight  legs hanging straight down on the gantry: thigh and shank as in the
#             calibration's zero pose (the URDF's q = 0: the knee housing jogs forward,
#             the soles level). Set by eye, so good to a few degrees (0.04-0.2 rad
#             between sessions, 2026-11-26).
REFERENCE_POSES = {
    "sit": {"lower_leg_left": "lo", "lower_leg_right": "lo",
            "foot_left": "hi", "foot_right": "hi"},
    "straight": {"lower_leg_left": 0.0, "lower_leg_right": 0.0,
                 "foot_left": 0.0, "foot_right": 0.0},
}
# Poses motor_service's `calibrate` REFUSES, and why. Remove an entry only once its
# reason is settled on the robot.
BLOCKED_REFERENCE_POSES = {
    "sit": "the left knee's reading shifted at full fold and both starts from `sit` "
           "e-stopped on it, cause unknown; the sit-side stops aren't re-measured yet "
           "(HANDOFF log 2026-12-01 (b)). Use pose=straight.",
}

# --- Homing the knees and ankles against their hard stops (motor_service `home`) ---
# The per-session ODrive zero without a by-eye pose (user, 2026-12-08: HANDOFF log
# 2026-12-08 (k); it replaces the 2026-07-06 "no powered homing" decision). After
# `odrive_calibrate`, on the gantry with the legs hanging free, each joint in turn:
#   * the drive's motor current is capped at HOMING_CURRENT_A (Set_Limits, RAM only),
#     so whatever the setpoint, it pushes with at most that x ODRIVE_TORQUE_CONSTANT x
#     GEAR_RATIO: 1.06 Nm at a knee, 1.18 Nm at an ankle at 1.5 A (the knees hold
#     1.2-1.4 Nm each in the floor stand; the push test held > 4 Nm);
#   * its setpoint moves toward the stop at HOMING_SPEED_RAD_S; the stop is where the
#     joint stays still while the setpoint runs ahead of it (pushing at the cap);
#   * that reading becomes the stop's angle, joint_calib.py's sim_lo/sim_hi (the very
#     stops the command band and the over-travel check use), and it backs off to the
#     band's edge, held there while the rest of its leg homes;
# then the leg moves to HOMING_PARK_POSE, goes limp, and the drive gets its saved
# limits back. Damiaos stay limp throughout. Order: HOMING_PARALLEL below.
#
# Ankles toe-down ("hi") first, then the knee of the same leg folded ("lo"): a foot
# that isn't tucked stops the knee's fold ~0.1 rad short (HANDOFF log 2026-12-01 (d)),
# so the foot is held tucked while its knee homes (HOMING_AFTER). These are `sit`'s
# stops; the far ones (knee "hi", ankle "lo") would also work as far as the code goes.
HOMING_STOPS = {
    "foot_left": "hi",
    "lower_leg_left": "lo",
    "foot_right": "hi",
    "lower_leg_right": "lo",
}
# joint -> the joint homed (and held at its stop) BEFORE it, in the same run.
HOMING_AFTER = {"lower_leg_left": "foot_left", "lower_leg_right": "foot_right"}
# Both legs at once (ctl `home parallel=`; user, 2026-12-09, HANDOFF log 2026-12-09):
# in lockstep, both feet (each its two stops), then both knees, then both legs park.
# Within a leg HOMING_AFTER still holds; nothing ties the legs together (own drives,
# own stops, every check per joint), so it halves the run (~1 min instead of ~2). Any
# tripped check still e-stops everything, so an abort costs both legs' progress.
# parallel=false: one joint at a time in HOMING_STOPS' order, each leg parked after
# its last joint (a right-leg abort keeps the parked left leg); for watching one
# joint, e.g. the first run after a repair.
HOMING_PARALLEL = True
# How much shorter than joint_calib.py's range a joint's two homed stops may come out
# before `home` takes one of them for a false stop and e-stops; joints not listed:
# motor_service.HOMING_RANGE_TOL_RAD (0.15). The left knee: the bearing on top of its
# motor drags (user, 2026-12-09; replacing it is not an option for now), so at the
# 1.06 Nm cap its back-swing stalls 0.24-0.39 rad short of its stop (HANDOFF log
# 2026-12-09 (c)). The price: a fold stalled short by that drag would pass too, and the
# zero comes from the fold. Back to the default once the bearing is replaced.
HOMING_RANGE_TOL_BY_JOINT = {"lower_leg_left": 0.5}
# Each joint's OTHER stop too (ctl `home far=`): after its homing stop it is pushed
# into the far one the same way (the foot back to tucked after). The range between them
# is checked against joint_calib.py's (a false stop shows as a short one), and both
# stops become the session's limits: the command band and the over-travel check sit
# STOP_MARGIN_RAD inside the stops found THIS run. ~1 min more.
HOMING_FAR_STOPS = True
HOMING_CURRENT_A = 1.5       # motor current cap while homing (ctl `home current=`)
# A higher current cap for the PARK only (the legs to HOMING_PARK_POSE after both
# stops), per joint [A]. The stops, and so the zero and the range, are still pushed at
# HOMING_CURRENT_A: a harder push winds the drivetrain up more and shifts the zero (see
# HOMING_SETS_ZERO). The left knee: its park stops short of `straight` at 1.5 A
# (2026-12-09/10); user, 2026-12-10: it needs to push a little harder. 2.0 A = 1.41 Nm
# at a knee (motor_service.HOMING_MAX_CURRENT_A 3 A = 2.1). If its commutation breaks
# in the park (HANDOFF log 2026-12-10 (b)), more current pushes the wrong way harder:
# the park aborts once it moves 0.1 rad away from the pose.
HOMING_PARK_CURRENT_A_BY_JOINT = {"lower_leg_left": 2.0}
HOMING_SPEED_RAD_S = 0.3     # joint speed toward the stop (ctl `home speed=`)
HOMING_PARK_POSE = "straight"   # a REFERENCE_POSES entry: where the legs end, limp
# Whether `home` sets the zeros (zero=true: each homing stop reads its angle in
# joint_calib.py) or only MEASURES the stops in the current frame (zero=false, after
# `calibrate pose=straight`). True since 2026-12-08 (HANDOFF log 2026-12-08 (o)):
# joint_calib.py's knee/ankle stops are homing's own, motor-pushed at
# HOMING_CURRENT_A, read in a careful `straight` frame (three runs agreed to ~0.01 rad,
# the left knee's swung-back stop excepted: 0.08). Measure again (zero=false) after
# anything that moves a stop or a transmission; at another current the zero shifts by
# the drivetrain's wind-up.
HOMING_SETS_ZERO = True

# Joint torque the ODrives report: Get_Torques' estimate is Iq x
# motor.config.torque_constant, i.e. MOTOR-side Nm when torque_constant is 8.27/KV
# (0.0276 Nm/A for the KV300 MN4004), as configured by WS25 (assumed, not read back).
# motor_service multiplies by GEAR_RATIO for joint Nm (gearbox losses ignored). If a
# drive's torque_constant was set to include the gearing, this must become False.
ODRIVE_TORQUE_IS_MOTOR_SIDE = True

# Rated torque per joint (URDF effort limits, Nm): hips/upper 27, knee/ankle 9.
# Matches the damiao_motor "4340P" preset (+/-28 Nm) for the hips.
RATED_TORQUE_NM = {
    "hip_left": 27.0, "hip_right": 27.0, "upper_leg_left": 27.0, "upper_leg_right": 27.0,
    "lower_leg_left": 9.0, "lower_leg_right": 9.0, "foot_left": 9.0, "foot_right": 9.0,
}

# What each drive can actually deliver at the joint (Nm), as opposed to the rating
# above. The Damiao 4340P hips: their 27 Nm peak. The ODrive knees/ankles: limited by
# current, min(motor current_soft_max 10 A, inverter 7 A) x torque_constant 0.0276
# Nm/A x GEAR_RATIO = 4.9 Nm (knee, x25.6) / 5.5 Nm (ankle, x28.5), read over CAN
# 2026-11-13 (HANDOFF section 2). The right knee had 3 A = 2.1 Nm until 2026-11-26
# (now the same as the left; push test: both hold > 4 Nm). sim_service --scene clamps
# its actuators to these, and the mjlab policies are trained with them
# (unitree_rl_mjlab: src/assets/robots/dodo/dodo_constants.py EFFORT_LIMIT).
DRIVE_TORQUE_LIMIT_NM = {
    "hip_left": 27.0, "hip_right": 27.0, "upper_leg_left": 27.0, "upper_leg_right": 27.0,
    "lower_leg_left": 4.9, "lower_leg_right": 4.9, "foot_left": 5.5, "foot_right": 5.5,
}

JOINT_VEL_LIMIT_RAD = 6.0    # URDF velocity limit (rad/s), same for all joints.

# Position commands are clamped this far INSIDE each joint's measured hard stops
# (joint_calib.py's sim_lo/sim_hi, in sim radians: real2sim.command_band). A fixed
# margin, unlike the old 0.9 x limit, which shrank toward 0 rad and gave lopsided
# margins. motor_service and sim_service both clamp this way (2026-11-05).
STOP_MARGIN_RAD = 0.10

# Feedback older than this is not "current". Both drivers cache their last frame
# forever, so every consumer must check feedback_age() against this instead of
# trusting the cached numbers. Healthy rates: ODrive cyclic encoder frames every 10 ms
# (odrive_can_setup.py), a Damiao reply to every command (200 Hz from motor_service).
# 0.1 s = ~10 missed frames. Silence beyond motor_service.FB_WATCHDOG_S is an e-stop.
FEEDBACK_FRESH_S = 0.1

# ODrive gearing: MOTOR turns per JOINT turn, per joint. Every rad <-> turns conversion
# (real2sim.py, used by motor_service, calibrate_joints and the visualizer) divides by
# it. MEASURED 2026-11-05 with `calibrate_joints.py --ratio` (phone on the moving link)
# and checked by eye in the visualizer. (None would mean unmeasured, read as direct
# drive.) A calibration (joint_calib.py) records the ratio it was made with, and the
# tools refuse an entry whose ratio no longer matches: change a number here and the
# knee/ankle calibration must be redone.
GEAR_RATIO = {
    "lower_leg_left": 25.6, "lower_leg_right": 25.6,   # knee
    "foot_left": 28.5,      "foot_right": 28.5,        # ankle
}
