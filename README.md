<p align="center">
    <img width="1879" height="252" alt="TUM_mirmi" src="https://github.com/user-attachments/assets/b1440892-0ecc-4c05-9875-69f6e070998a" />
</p>

# 🦤 Dodo hardware: the sim-to-real stack

> *"The original dodo went extinct because it couldn't run. We're fixing that — and adding a backflip for good measure."*

This repo runs trained policies on the physical Dodo, an 8-DOF biped from TUM MIRMI. It
holds the motor and IMU services, a real-time MuJoCo stand-in for the robot, a reference
policy, and the bench and calibration tools. The robot model (URDF, MJCF, meshes, IMU
mount) lives in [`Atarilab/dodo_assets`](https://github.com/Atarilab/dodo_assets),
checked out next to this repo (*Machine setup*). Policies are trained elsewhere: so far
in the S26 Isaac Lab project [`dodo_rl`](https://github.com/cecimaltese/dodo_rl), in
[`unitree_rl_mjlab`](https://github.com/unitreerobotics/unitree_rl_mjlab)'s `Dodo-Flat`
task (mjlab, from 2026-11-25: *Rehearse an mjlab policy in sim*), and next by Shafeef
Omar.

New here? Read **Status**, then **Bring-up**. `HANDOFF.md` has the history and the
decisions behind it.

| Property | Value |
|---|---|
| Joints | 8 revolute: hip roll, hip pitch, knee, ankle per leg |
| Mass | 4.02 kg, weighed 2026-12-04 (the CAD says 4.72: it includes a battery, computer, camera, roof sensor and sole pads that aren't fitted) |
| Height | base ~0.44 m in the default crouch |
| Hip roll + pitch | Damiao DM4340P, 27 Nm |
| Knee + ankle | T-Motor MN4004 via ODrive, geared, 9 Nm in sim |

## Status (2026-12-08)

| Subsystem | State |
|---|---|
| **Hardware** | ✅ Every motor driver powered, CAN daisy chain continuous (repaired 2026-10-30). |
| **ZMQ stack** | ✅ Reconciled with main's July work 2026-10-30. In sim, on the CAD model, the stand policy balanced 10 s through `sim_service` + `ZmqEnv`. ⚠️ On dodo_assets' measured model (2026-12-04) the stand pose that `sim_service` holds tips over before a stand policy takes over (`test_e2e_zmq`, xfail). Never run against `motor_service` on the robot. |
| **Sim → sim (MuJoCo)** | ✅ `policies/dodo_stand/2026-12-07_12-30-22` (the S26 stand task ported to mjlab, trained on the measured model) stands 30 s in `SimEnv`. ⚠️ Strained: both hip rolls held at their stops with 27 Nm; falls with the body COM ±2 cm off or after a 0.3 m/s push forward or backward. The Isaac Lab `2026-06-30_18-44-06` (CAD model) falls on the measured model (HANDOFF log 2026-12-07). |
| **IMU** | ✅ Verified on hardware (firmware v2): scale 0.5 % off 1 g, gyro bias ~1 °/s, ~60 Hz. ✅ Pose measured on the robot 2026-11-02 (`dodo_assets/imu_mount.json` → its URDF and MJCF `imu_link`, our `AXIS_REMAP`). The board sits off square, so the record is the exact fit (2026-11-04). ⚠️ The first live check still read 3.8° nose-down on a phone-levelled robot: pitch unresolved (HANDOFF §2 step 1, `imu_locate.py level`). |
| **Safety layer** | ✅ In `motor_service`, in joint units: commands clamped 0.1 rad inside the measured stops, e-stop past them, velocity limit, 0.8 × rated joint torque → that motor IDLE, a silent-joint watchdog that works (it couldn't fire before 2026-11-04). An e-stop while enabled first **damps** every drive still in its loop for 3 s (kp 0, its kd: the robot comes down braked, not limp), then disables them all; a joint the damping doesn't brake (over 2 × the e-stop speed, still over it after 0.5 s, silent, faulted) disables them at once; disabled (idle, homing) an e-stop is limp at once (2026-12-09, `test_estop_damping.py`; not yet on the robot). ⚠️ Of these only the over-speed e-stop has tripped on the robot (2026-12-08, the policy runs' falls). |
| **Motor control** | ✅ `motor_service` runs on the real buses (started disabled 2026-11-05: 200 Hz, 0 overruns; `enable` refused until calibrated). ⚠️ Never enabled on a motor. |
| **Sign / zero calibration** | ✅ Measured 2026-11-05 (`joint_calib.py`: signs, zeros, stops; right hip roll fixed by hand-check) and wired into `motor_service`: Damiao zeros persistent, ODrive zeros per session: homing (below), or the fallback, a reference pose: `calibrate pose=straight`, by eye (`sit`, against the hard stops, is blocked: HANDOFF log 2026-12-01 (b)). ✅ **Since 2026-12-08: homing** (`dodo_ctl home`): each knee/ankle pushed into both its stops with the drive's current capped (~1.1 Nm). The zeros come from the stops, and both stops found are the session's limits: no `straight` any more. Its stops in `joint_calib.py` were measured by homing itself, in a careful `straight` frame (3 robot runs, ≤ 0.012 rad apart). Both legs home at once since 2026-12-09 (~1 min). ⚠️ **The bearing on the left knee's motor drags** (2026-12-09): at the homing push its back-swing stalls 0.24–0.39 rad short (and once it stuck at its fold), so homing allows that knee's range to come out 0.5 rad short (`fleet_config.HOMING_RANGE_TOL_BY_JOINT`; the others 0.15). Before a policy run, `home` twice: the second table's "previous frame" offset should be ≤ ~0.02 on every joint (HANDOFF log 2026-12-08 (k)–(o), 2026-12-09 to (c)). ⚠️ **Its commutation broke in a park** (2026-12-10 14:26, the drive's own frames): halfway to `straight` its encoder reading froze at speed, then the drive, at its cap and pushing toward `straight`, drove the knee back into its far stop. The cause is open (lost encoder counts? both knees' readings drift when moved by hand); the "drag" stalls may be the same. **Until it's understood, no `enable` with the left knee:** at full current the same fault is a runaway. Homing's park now aborts on a joint moving away from `straight` and leaves one that stops short of it uncalibrated (`odrive_calibrate`, then `home` again); `enable` fails closed on any error partway. Its park gets a higher cap, 2.0 A (`fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT`); its stops, and so its zero, stay at 1.5 A (HANDOFF log 2026-12-10, (b), (c)). |
| **ODrive gear ratio** | ✅ Measured 2026-11-05: knees 25.6, ankles 28.5 (`fleet_config.GEAR_RATIO`). |
| **PD stand** | ✅ In sim through the robot's own stack, on a simulated gantry (`sim_service.py --scene --gantry`). ✅ On the robot, on the floor (2026-11-25): `dodo_startup.py --pose home --stance 0.1 --legs-back 0.2 --squat 0.175` (*Bring-up* step 7). ⚠️ `home` itself tips over backwards: the robot's COM sits further back over its feet than the CAD model's. Measured on a board in that stand pose: 41 mm in front of the heel, 64 mm behind the CAD's. It's the robot's own mass distribution, not the cables (HANDOFF log 2026-12-04). |
| **mjlab policy (sim)** | ✅ `policies/dodo_velocity/2026-12-07_12-15-47` (unitree_rl_mjlab `Dodo-Flat`, measured model, gait switch) through the whole stack in sim, started as on the robot (`tools/sim2sim.py --pose stand`, floor or `--gantry`): stands, steps in place (the switch, or a small turn: yaw ±0.15 → 3.3 steps/s), walks 0.31 / 0.49 m/s at 0.3 / 0.5 commanded, sideways, backward, stops; tilt ≤ 10°, joints ≤ 3.6 rad/s. Its training model is `sim_service --scene`'s (`test_mjlab_policy.py`). Its default pose `home` tips over under PD, so it starts from `stand`, its targets blended in over 0.5 s (`run_policy.py --pose stand`, 2026-12-08; straight from `stand` without the blend a joint moves at 9.4 rad/s: e-stop 5.4). ⚠️ Turns at ~1/3 of the command (HANDOFF log 2026-12-07). ⚠️ **On the robot (2026-12-08):** the takeover was smooth, then the legs moved restlessly and it fell after ~5 s (caught). In sim the same happens when the IMU arrives ≳ 25 ms later than the joint states, or with joint zeros ~0.1 rad off (hip pitch, ankles); the IMU stream itself is healthy. Next: `tools/imu_latency.py` in the PD stand (HANDOFF log 2026-12-08 (b)). ⚠️ Trained with a placeholder hip armature (0.005) and damping (0.01); the hips' measured ones are 0.028 kg·m² and 0.22 Nm·s/rad (2026-12-08, now in dodo_assets): in sim the policy still walks with them, but its hips move ~40 % more and peak at 3.4 rad/s (from 2.0). ✅ **Retrained with them 2026-12-08: `policies/dodo_velocity/2026-12-08_16-21-21`**, sim only so far: stands (hip rolls symmetric, unlike 12-07's), steps in place, walks 0.30 / 0.47 m/s at 0.3 / 0.5 through the stack, joints ≤ 3.8 rad/s; its hips work more (HANDOFF log 2026-12-08 (h)–(j)). ⚠️ **On the robot (2026-12-08 evening):** both runs fell within ~1 s of the takeover: trained around `home`, it met `stand` out of distribution, its fast posture change tipped the robot onto its toes, the catch step tripped the 5.4 rad/s e-stop (HANDOFF (r)). ✅ **Retrained around `stand`: `policies/dodo_velocity/2026-12-08_21-15-36`** (checkpoint 3000), sim only so far: through the stack it stands still from `stand`, also with the 0.05 rad hip-pitch error that tips 16-21-21 onto its toes in sim (its catch step reaches the 5.4 rad/s e-stop) and with IMU / COM / toe errors, and walks 0.25 / 0.35 m/s at 0.3 / 0.5, joints ≤ 3.9 rad/s (HANDOFF (t)). ⚠️ **On the robot (2026-12-09):** it stood still; stepping in place e-stopped 0.4 s in (a growing side-to-side rocking). Measured on the hanging robot: the hips respond ~11 ms later than in sim and the legs flex below the hip encoders (~6.5 Hz, filmed); in sim that flex plus those hips reproduce the e-stop (HANDOFF 2026-12-09 (e)–(h)). ✅ **Retrained with them: `policies/dodo_velocity/2026-12-09_17-45-34`** (checkpoint 3800), sim only so far: through the stack on the measured-robot sim it stands, steps in place and walks the full tour where 21-15-36 fell (joints ≤ 3.2 rad/s); the rigid sim and the calibration-error cases pass; it walks slowly, ~0.1 m/s at 0.3 commanded (HANDOFF 2026-12-09 (i)). |
| **CAN udev rule** | ✅ `setup/99-dodo-can.rules` names the adapters `can_dm`/`can_od` by serial and brings them up at 1 Mbit (2026-11-04, *Machine setup*), with a 1000-frame transmit queue since 2026-12-10: at the kernel's default 10, `enable` failed with "No buffer space available". motor_service warns at startup and refuses `enable` below 100. |

> ### ⛔ No policy on the robot yet
> The PD stand comes first (*Bring-up* steps 4–7), on the gantry. A policy needs it
> working in `stand` on the floor (it did, 2026-11-25), the IMU pitch question settled
> (HANDOFF §2: ~3° open, the policy was trained with ±2°), and a rehearsal of the exact
> run in `tools/sim2sim.py` (*Bring-up* step 8). A gantry stops the robot falling; it
> does not stop it breaking.

## Native hardware policy runtime

The C++ runtime reads the IMU and both CAN buses directly and runs the ONNX policy
in the same process. See the [build, replay, and gantry instructions](native/README.md).

## Architecture

Every box is its own process, and they talk over ZMQ. `sim_service.py` publishes the same
topics as the two robot services, so the policy runner can't tell sim from robot.

```
  ROBOT                                                        POLICY
  motor_service.py   owns both CAN buses  ── motor_states ───►  run_policy.py --backend zmq
    Damiao hips (rad), ODrive knees/ankles ◄── motor_commands ──   ZmqEnv: observations,
    safety layer, boot-pose calibration    ◄──────── ctl ──────►   50 Hz pacing, ONNX policy
  imu_service.py     owns the Nicla serial ─────────── imu ────►
            — or —
  sim_service.py     MuJoCo in real time, the same four endpoints
```

| Topic | Pattern | Rate | Content |
|---|---|---|---|
| `motor_states` | PUB → SUB | 200 Hz | position, velocity, torque per joint (rad, rad/s, Nm) + per-joint and global flags |
| `motor_commands` | PUB → SUB | 50 Hz | absolute position targets (rad); NaN leaves a joint alone |
| `imu` | PUB → SUB | up to 100 Hz | gyro (rad/s), accel (m/s²), fused quaternion |
| `ctl` | REQ ↔ REP | on demand | `status`, `calibrate`, `enable`, `disable`, `set_zero`, `estop_reset` |

`dodo_ipc.py` defines the endpoints, the binary schemas and the canonical joint order;
[`docs/zmq.md`](docs/zmq.md) has the full spec.

**Why ZMQ and not ROS2** (decided 2026-07-06): ROS2 only carried messages here, since the
motors talk python-can and the IMU pyserial. It also needed a ROS install on the robot and
couldn't run on the dev Macs. ZMQ sockets with one topic each give the 50 Hz loop the
newest message, never a backlog. The port kept the drivers, safety layer and policy contract
unchanged, and made the real-time sim stand-in on the same topics possible.

## Hardware

| | **Damiao DM4340P** | **T-Motor Antigravity MN4004 (KV300) + ODrive** |
|---|---|---|
| Joints | hip roll (`hip_*`), hip pitch (`upper_leg_*`) | knee (`lower_leg_*`), ankle (`foot_*`) |
| Driver | integrated servo; Damiao MIT mode over CAN | external ODrive (FOC + encoder); CAN Simple |
| Native units | radians | turns |
| Limits | ±12.5 rad, ±10 rad/s, ±28 Nm (`4340P` preset); sim 27 Nm | set on the drive over USB; sim 9 Nm |
| Zero | hardware zero, assumed to persist (`calibrate_joints.py --check-persistence` decides) | boot-relative: the encoder zeroes at power-up |
| Bus | `can_dm` @ 1 Mbit/s; ids 0x01/0x02/0x05/0x06, feedback 0x11–0x16 | `can_od` @ 1 Mbit/s; nodes 3/4/7/8 |

> **The ODrive joints are geared:** knees 25.6, ankles 28.5 motor turns per joint turn
> (measured 2026-11-05, `fleet_config.GEAR_RATIO`). Every conversion goes through it
> (`real2sim`), and so do the ODrive gains: the drive's cascade at the motor becomes a
> joint PD of kp = N² pos_gain vel_gain / 2π, kd = N² vel_gain / 2π.

**CAN.** Two buses, one USB-CAN adapter each. `can0`/`can1` are enumeration order, not
identity: a replug can silently swap them. A udev rule pins each adapter by serial to
`can_dm` / `can_od`, the names `fleet_config.py` uses, and brings both up at 1 Mbit:
`setup/99-dodo-can.rules` (install: *Machine setup*).
- The node → joint assignment for the ODrives is a placeholder; `calibrate_joints.py`
  measures the real one.
- Both motor types can share one bus (pass the same channel twice). Nodes 3/4/7/8 stay
  clear of the Damiao ids; node 0 would not.
- The ODrive web GUI can't use these adapters (the `gs_usb` driver owns them). Use
  SocketCAN and `odrive_can_scan.py`. `odrivetool` itself works over the bus
  (`odrivetool --can can_od`), and so does `tools/odrive_config.py`, which reads and
  copies the drives' settings without USB.
- USB to the ODrives: the ports mostly sit badly in the body, so prefer CAN. The
  exception is the left knee's board (since 2026-11-13, serial 396A347A3331), whose USB
  port is easy to reach: use it for an odrivetool shell, liveplotter or a firmware update
  when needed.

**IMU.** Arduino Nicla Sense ME (BHI260AP) on USB serial running `firmware/imu_firmware_v2`:
gyro, accelerometer and an on-chip accel+gyro fusion quaternion (no magnetometer next to
eight motors). It supplies 6 of the 30 policy inputs, so `ZmqEnv` refuses to run on a
missing or stale IMU stream. `AXIS_REMAP` in `imu_protocol.py` rotates the board axes into
the body frame and must match the model's IMU pose. `imu_locate.py` measures both on the
robot and writes them from one record, `imu_mount.json` in `dodo_assets`
([docs/imu_locate.md](docs/imu_locate.md)); measured 2026-11-02. Flashing:
`firmware/README.md`.

## Machine setup

Once per robot machine (Ubuntu). Everything after this runs as your normal user.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # Python >= 3.10

# The robot model: Atarilab/dodo_assets NEXT TO this repo (assets.py looks there; or set
# DODO_ASSETS=/path/to/a/checkout). Sim, visualizer, imu_locate and the tests need it.
git clone https://github.com/Atarilab/dodo_assets.git ../dodo_assets

# CAN: stable names can_dm / can_od, up at 1 Mbit with a 1000-frame transmit queue,
# whenever the adapters are plugged in (by hand, a replug loses both)
sudo cp setup/99-dodo-can.rules /etc/udev/rules.d/
sudo udevadm control --reload
# then unplug + replug both USB-CAN adapters (or reboot)
ip -details link show can_dm    # UP, "bitrate 1000000", "qlen 1000"; same for can_od

# IMU: the Nicla is /dev/ttyACM0, group dialout
sudo usermod -aG dialout $USER  # log out and back in to take effect
```

The rule matches each adapter by its USB serial. A new or swapped adapter needs its
serial in the rule: `udevadm info -q property /sys/class/net/can0 | grep SERIAL_SHORT`.
Which bus is which is a wiring fact: the ODrives stream cyclic frames on theirs, the
Damiaos stay silent until spoken to (`candump can_od` vs `candump can_dm`).

## Bring-up

In order: each step is a prerequisite for the next. Robot on the gantry from step 4.
`python3` below means the repo's venv (`source .venv/bin/activate`).

```bash
# 1) IMU (bench, no robot needed)
python3 imu_check.py                             # must print RESULT: PASS

# 2) CAN: buses up (the udev rule does it), every motor answers
ip -details link show can_dm                     # and can_od: UP, bitrate 1000000
python3 odrive_can_scan.py                       # nodes 3/4/7/8 alive on can_od?
candump can_od                                   # ODrive cyclic frames, ~100 Hz each
# a drive not on CAN yet: python3 odrive_can_setup.py --node-id N   (USB, one drive at a time)
# a REPLACED board: tools/odrive_config.py list / watch / set-node (Replacing an ODrive board)

# 3) Measure, motors LIMP. These tools open the buses directly: stop motor_service first.
python3 read_motor_state.py                      # all 8 ONLINE?
python3 calibrate_joints.py --ratio foot_left    # each knee/ankle -> fleet_config.GEAR_RATIO
python3 calibrate_joints.py --check-persistence  # do stored zeros survive a power cycle?
python3 calibrate_joints.py                      # legs straight down once, nudge each joint
python3 calibrate_joints.py --verify             # prove the signs by hand
python3 visualize_hardware.py                    # THE check: the model follows your hands
                                                 # (and tilts with the robot: the IMU)
python3 calibrate_joints.py --limits             # hard stops -> sim_lo/sim_hi
python3 imu_locate.py measure                    # IMU mounted -> URDF imu_link + AXIS_REMAP

# 4) On the gantry, legs hanging free. Check the readings first, then the service.
python3 visualize_hardware.py                    # all 8 + IMU sensible?
python3 motor_service.py --gain-scale 0.3        # starts DISABLED, soft PD (terminal 1)
#    Once per power-up: the ODrives' own motor/encoder calibration. They forget it when
#    switched off and refuse closed loop until it's redone (NOT_CALIBRATED). THE KNEE
#    AND ANKLE MOTORS MOVE: a beep, then 8-16 deg and back, ~16 s.
python3 tools/dodo_ctl.py odrive_calibrate
python3 tools/dodo_ctl.py status                 # each drive: IDLE + SUCCESS when done
#    If a drive fails (PHASE_RESISTANCE_OUT_OF_RANGE = no current reaches that motor:
#    its phase wires/connector), leave its joint out: motor_service.py --only <others>.
#    Then the knees' and ankles' zeros, by HOMING (since 2026-12-08). Both legs at
#    once, feet first: each knee/ankle motor slowly pushes its joint into both its
#    stops with the current capped (1.5 A: ~1.1 Nm). Both feet toe-down, toe-up, back
#    to tucked and held; then both knees folded, swung back; then the legs to
#    `straight`, limp. ~1 min (`--arg parallel=false`: one joint at a time, ~2 min).
#    THE MOTORS MOVE: gantry, legs free, room for folding and back-swinging knees;
#    `dodo_ctl disable` stops it. Any tripped check e-stops (both legs: start over):
#    wrong way, no stop within the range, stuck at a stop (it can't come off it), both
#    stops closer than recorded (a false stop), creeping at a stop, > 2 rad/s, a drive
#    fault. Each zero comes from its homing stop's angle in joint_calib.py (measured
#    that way, HANDOFF log 2026-12-08 (o)); both stops found are this session's limits.
python3 tools/dodo_ctl.py home                   # waits, then prints each stop
python3 tools/dodo_ctl.py status                 # knees/ankles ~0; all_calibrated
#    CHECK: the legs hang straight at the end. (tools/dodo_startup.py --odrive-calibrate
#    --home does both, asking before each.)
#    Without homing (a joint left out, a drive that can't): straighten the legs by hand
#    (the right knee ends ~7 deg off), then `calibrate --pose straight`.
#    Re-measure the stops' angles after anything that moves a stop or a transmission
#    (a repair, a reprinted part, a belt): a careful `straight` and `calibrate --pose
#    straight`, then `home --arg zero=false` reads each stop in that frame (the table's
#    `angle`); write each with `calibrate_joints.py --set-stop <joint> lo|hi <rad>`.

# 5) One joint at a time, a few degrees around where it hangs: direction, no buzz,
#    small torques. Each run enables and disables. Signs to watch: upper_leg_right,
#    lower_leg_left, foot_left are -1 (the service handles it; the joint must still
#    move the sim's + way: thigh back, knee foot-back, toe down, hips foot-left).
python3 demo_combined.py --joints hip_left --amp 0.05        # then each other joint

# 6) The PD stand in the air: enable, ramp to `home`, hold. While it holds (other
#    terminal), push each knee and ankle by hand, slowly, a little harder each time:
#    the push test checks the gains reached the drive, the torque units, and finds
#    the most torque the ODrive holds (current limit: ~4.9 Nm, both knees since
#    2026-11-26; checked: > 4 Nm). Then raise the gains live,
#    watching for buzz or oscillation, and push again at full gains.
python3 tools/dodo_startup.py --pose home --ramp 5
python3 tools/pd_push_test.py --joint lower_leg_left     # each knee + ankle, 30 s
python3 tools/dodo_ctl.py gains --arg scale=0.6  # then scale=1.0
python3 tools/pd_push_test.py --joint lower_leg_left     # again: cap at full gains

# 7) Lower the gantry until the feet touch, then let it take the weight slowly.
#    Only if the push test says the knees and ankles hold enough at full gains.
#    Knee sag beyond ~0.1 rad (status err_rad) = not enough knee torque: lift again
#    (HANDOFF §2: the ODrives' vel_limit). Before ending, take the weight on the gantry
#    again: Ctrl-C parks back to the start pose, then disables (the legs go limp).
#    Emergency: tools/dodo_ctl.py disable, or the power switch.
#    On the floor `home` tips over BACKWARDS. The robot stands with the pose below
#    (2026-11-25, HANDOFF log). If it needs re-finding: --legs-back moves the COM
#    forward over the feet, ~17 mm per 0.05 rad (body level, soles flat); --squat
#    lowers the robot (~2 cm per 0.1 rad); --stance rolls the hips outward.
python3 tools/dodo_startup.py --pose home --stance 0.1 --legs-back 0.25 --squat 0.2 --ramp 5

# 8) Only then, a policy: the gait policy policies/dodo_velocity/2026-12-09_17-45-34
#    (trained around `stand`, the pose it starts from, with the calibration's
#    uncertainty, the legs' flex, the hips' slower response and a late IMU: the
#    2026-12-08_21-15-36 policy stood still on the robot but e-stopped 0.4 s into
#    stepping in place, HANDOFF 2026-12-09 (e)-(i); it walks slowly, ~0.1 m/s at 0.3;
#    on a zero command it stands still). --pose stand ramps to `stand` in the air and holds it; lower the
#    gantry until the feet carry the robot (as in step 7), ropes slack, then Enter:
#    the policy takes over, its targets blended in from `stand` over 0.5 s (--takeover).
#    To record a run add --record <name>.npz, a new name each time (it overwrites);
#    watch it afterwards with tools/replay.py <name>.npz (measured legs + the policy's
#    targets as an orange ghost, on a floor, slow motion and stepping).
#    motor_service at full gains (run_policy refuses other gains than the policy's:
#    tools/dodo_ctl.py gains --arg scale=1.0), imu_service running, motors enabled.
#    The run ends after --steps (50 Hz) or Ctrl-C by DISABLING the motors (limp):
#    take the weight on the gantry first. Rehearse the exact run in sim first
#    (tools/sim2sim.py --gantry --pose stand --schedule "<the same>").
python3 tools/dodo_ctl.py enable
python3 run_policy.py --backend zmq --policy policies/dodo_velocity/2026-12-09_17-45-34/exported/policy.onnx \
    --pose stand --hold-until-enter --command 0 0 0 --steps 1500          # stand still, 30 s
#    Stepping in place: a small turn (0.15 rad/s: 3.3 steps/s, turning ~0.05 rad/s;
#    0.1 is the gait switch's threshold, avoid it), or the switch (--step-in-place).
#    The 2026-12-09_17-45-34 policy drifts ~0.04 m/s forward while stepping in place
#    in sim (the run below: ~0.8 m in its 20 s of stepping).
python3 run_policy.py --backend zmq --policy policies/dodo_velocity/2026-12-09_17-45-34/exported/policy.onnx \
    --pose stand --hold-until-enter --schedule "0:0,0,0; 5:0,0,0.15; 25:0,0,0" --steps 1750
#    The stand policies (policies/dodo_stand/) are sim only: they need kp 32 / kd 3,
#    which motor_service can't apply (`gains` scales kd by the root of kp's scale), and
#    the 2026-12-07 port holds its hip rolls at the stops with 27 Nm (motor idle: 21.6).
```

### Checking a knee/ankle motor connection

1. **Power off, multimeter** (lowest Ω range; short the probes first and subtract, or
   use REL): unplug the motor's three phase leads from its ODrive and measure A–B,
   B–C, C–A at the motor side. All three equal (within ~10 %), and like the same motor
   on another joint. OL on two pairs = an open phase; one pair high or drifting while
   you wiggle the cable = a bad crimp / solder joint. Each phase to the motor housing:
   OL. Plug back in and measure again across the drive's motor terminals (still off),
   to include the connector. A meter's milliamps can pass a joint that fails at the
   drive's amps, so this isn't the last word.
2. **The drive measures it** (motor_service stopped; THE MOTOR MOVES 8-16°, legs free):
   ```bash
   python3 tools/odrive_check.py --joint lower_leg_left --compare foot_left --repeat 3
   ```
   It runs the drive's own calibration, whose first step pushes real current through
   the windings, and logs it. Healthy: the motor step takes ~4.2 s and draws ~0.1 A from
   the 24 V supply, then a ~9 s encoder scan, PASS. The open phase of 2026-11-05: 0.00 A,
   PHASE_RESISTANCE_OUT_OF_RANGE after 1.6 s. Wiggle the cable between runs.
   To FIND an intermittent contact, loop only the motor step (real current, no
   rotation, ~4 s a run) and wiggle one spot at a time; the spot that makes it fail
   is the bad one: `--motor-only --repeat 30 --no-wait`. Afterwards the drive needs a
   full calibration (`odrive_calibrate`) before closed loop.
3. **Under load:** the in-air steps of *Bring-up* (5–6) on that joint: smooth motion,
   no drive errors, and a push-test stiffness like the other side's.

If the resistances are fine but the drive still fails: suspect the drive itself (its
output stage, or the motor connector on its board).

### Replacing an ODrive board

The drives' own settings (current limits, encoder, CAN id and message rates, ...) live
on each board. A new board needs the old one's. `tools/odrive_config.py` reads and writes
them over CAN, with no USB (odrivetool >= 0.6.9 talks to the drives through SocketCAN).
Stop motor_service first. Backups in `setup/odrive_config/`: the ankles as of
2026-11-13, the knees as of 2026-11-26. A backup holds the drive's LIVE values, so
gains and calibration results are whatever the session had set, not the saved ones.

```bash
python3 tools/odrive_config.py list      # serial, node, firmware; flags duplicate/missing ids
python3 tools/odrive_config.py watch     # move ONE joint by hand: whose numbers change?
python3 tools/odrive_config.py pins --drive 7   # turn that joint: encoder pins toggle? count?
python3 tools/odrive_config.py set-node --serial <serial> --node-id 3          # dry run
python3 tools/odrive_config.py set-node --serial <serial> --node-id 3 --write  # saves, reboots
python3 tools/odrive_check.py --joint lower_leg_left --repeat 3   # leg closed; MOTOR MOVES
python3 tools/odrive_config.py limits --drive 7 --like 3          # dry run: limits only
```

- **`limits --drive D --like R`** copies only the limits (motor/inverter current,
  torque_soft, DC and regen current, bus-voltage trips, vel_limit) from drive or file R
  onto drive D. It prints them side by side, the joint's torque caps before and after,
  and every other setting that differs (not written). `--write` sets them in RAM only (a
  power-off restores the saved ones); `--save` keeps them (the drive reboots, so
  `odrive_calibrate` and `calibrate` again). To undo: `--like` the drive's own backup.

- **`set-node`** when the board's settings are right but its id isn't; **`clone --from
  <node|serial|file> --to <serial> --node-id N`** when its settings are wrong too. Clone
  copies every setting that differs from a drive of the same kind or a file in
  `setup/odrive_config/`, keeps the board's own calibration results (phase R/L, motor
  direction), and sets the id. Both are dry runs without `--write`. With it they verify,
  save over CAN, and check the board comes back on the new id.
- **It refuses a node id another drive has.** Two drives on one id both obey every
  command to it. On 2026-11-13 the new left-knee board had been given 7, like the right
  knee: node 7's position jumped between two encoders, node 3 was missing, and the
  service couldn't run.
- **Identify first** (`watch`): the target must really be the joint whose id it gets.
  Otherwise the service drives the wrong knee. Firmware version or serial batch are not
  evidence: on 2026-11-13 they pointed at the wrong board, and `watch` caught it. A joint
  that moves no node's numbers has a drive that isn't counting encoder edges (cable,
  plug, encoder power). `pins` tells which: do the encoder's lines reach the board's pins
  (on the right knee's board probably gpio2/gpio3) while you turn the joint?
- **A factory-fresh board isn't on CAN at all** (CAN Simple off, node 63). Put it on CAN
  once over USB with `python3 odrive_can_setup.py --node-id N`, using its joint's id
  (that script doesn't check whether another drive already has the id). Then clone over CAN as above.
- **Afterwards:** in `visualize_hardware.py`, move the joint by hand once. It must turn
  the sim's way: `joint_calib.py`'s sign belongs to the motor and encoder, so it should
  not change. The zero is redone every session (`home`). After a repair that touched
  the stops or the transmission, re-measure that joint's stops (bring-up step 4).
- **odrivetool side effect:** connecting to a drive whose id another drive also has
  moves it to the lowest free id until its next power-up. The tool discovers all drives
  first, so the move always lands on a free id.

### Rehearse the PD stand in sim first

`sim_service.py --scene` is `dodo_assets`' `scene.xml` (Shafeef's PD position actuators,
kp 150/150/50/50, kd 1.5/1.5/0.8/0.8; `--kp`/`--kd` to try others) on the same ZMQ
topics as the robot. `--gantry` hangs it from four ropes, feet 3 cm off the floor, so
the hardware procedure runs exactly as on the robot:

```bash
python3 sim_service.py --scene --gantry --require-enable --render
python3 tools/dodo_startup.py --pose stand       # enable, ramp to `stand` in the air, hold
python3 tools/dodo_ctl.py gantry --arg lower=0.03   # repeat until the ropes go slack
python3 tools/dodo_ctl.py gantry --arg release=true
python3 tools/dodo_ctl.py status                 # "sim": base height, tilt, gantry
```

Expect `stand` to settle at 0.358 m with a ~2° forward lean and ~0.03 rad of knee sag
under load. Since dodo_assets has the measured mass and COM (2026-12-04, branch
`measured-mass-com`), `home` and `straight` tip over backwards on the floor, as `home`
does on the robot. `stand` is the floor stand's pose (`--pose home --stance 0.1
--legs-back 0.2 --squat 0.175` = `--pose stand`). Without `--gantry` the service starts
standing in `--start stand` (the default), already enabled. `test_sim_scene.py` runs both rehearsals.
`dodo_startup` ramps from the targets the service holds (`status` `target_rad`), not
from the measured angles: under load those sag below the targets, and commanding them
drops the PD's preload. In sim, 0.7° at the ankles tips the standing robot over.

### Rehearse an mjlab policy in sim

`policies/dodo_velocity/` holds velocity-tracking policies trained with mjlab
(`unitree_rl_mjlab`, task `Dodo-Flat`, on `dodo_assets`' MJCF). Each `policy.onnx`
carries its own contract (next section). `tools/sim2sim.py` runs one through the deploy
stack and checks it, in one command:

```bash
python3 tools/sim2sim.py --policy policies/dodo_velocity/<run>/exported/policy.onnx
python3 tools/sim2sim.py --policy ... --gantry --render     # hang, ramp, lower, release, walk
python3 tools/sim2sim.py --policy ... --gantry --pose stand  # the robot's start (measured model)
python3 tools/sim2sim.py --policy ... --schedule "0:0,0,0; 2:0.4,0,0; 8:0,0,0"
python3 tools/sim2sim.py --policy ... --schedule "0:0,0,0; 3:0,0,0,step; 8:0,0,0"   # step in place
python3 tools/sim2sim.py --policy ... --extra-latency-ms 10 --drop 0.02
python3 tools/sim2sim.py --policy ... --teleop      # drive it with the arrow keys
```

**Stand still vs step in place.** A policy trained with the gait switch (contract
`phase_gate` = `gait_switch`, unitree_rl_mjlab from 2026-11-26) does both on a zero
command. With the switch off, the gait clock reads (0, 0) and it stands still. With
it on (`,step` in a schedule entry, `run_policy.py --step-in-place`, Home in
`--teleop`), the clock runs and it steps in place. Motion commands (|v_xy| + |w_z| >
0.1) always run the clock, so a small turn also makes it step, nearly in place: the
2026-12-07 policy at yaw 0.15 rad/s takes 3.3 steps/s and turns at ~0.05 rad/s (0.1
itself is the threshold: the training sim stands there, the runtime steps). Its default
schedule has a step-in-place segment from standing and one from walking. The
2026-11-25 policy has no switch (`phase_gate` `command`): `step` is refused.

The MuJoCo viewer opens only with `--render` or `--teleop` (headless by default; the
camera follows the robot, Esc frees it). `--teleop` takes the velocity command from
keys pressed **in the viewer window** (click it first), until you close the window or
press Ctrl+C (or `--duration`):

| key | command |
|---|---|
| Up / Down | vx ± 0.1 m/s |
| Left / Right | yaw rate ± 0.2 rad/s (Left turns left) |
| Delete / Page Down | vy ± 0.1 m/s (Delete goes left) |
| End | stop: (0, 0, 0), stand still |
| Home | step in place on / off (a policy with the gait switch) |

Each press steps the command, and holding a key repeats it: the viewer reports
presses but no releases. The command stays inside the policy's trained ranges. The
report afterwards splits the run at every command change.

It starts its own `sim_service.py --scene` on **private ports**, so it can't reach a
`motor_service` running on this machine. Then it runs `dodo_startup.py --pose home
--ramp 5`'s structure:
1. enable;
2. ramp from the held targets to `home` over 5 s at 50 Hz;
3. hold, and with `--gantry` lower the robot onto its feet and release it;
4. the policy takes over where `dodo_startup` would hold.

On dodo_assets' measured model (2026-12-04) a policy whose default pose is `home`
(every `dodo_velocity` run so far) falls in steps 2–3: `home` tips over backwards under
PD, on the floor and when the gantry lowers it. `--pose stand` is the robot's start
(`run_policy.py --pose stand`): steps 2–3 ramp to and hold `stand`, which stands under
PD, and the policy's targets are blended in from it over `--takeover` seconds (0.5 by
default with `--pose`). The 2026-12-07 policy's joints then peak at ~1 rad/s in the
first 0.5 s. Without the blend (`--takeover 0`, or `--ramp 0 --hold 0` from the floor
`stand`) its first targets move the joints at up to 9.4 rad/s, which the report flags as
an e-stop (HANDOFF log 2026-12-07, 2026-12-08).

It reports per segment of the command schedule the commanded vs measured velocity
(the sim's ground truth), the tilt, the base height and the steps per second (foot
touchdowns counted by sim_service, both feet: 0 standing still, ~3.3 at the 0.6 s
clock). It also reports every joint's
peak speed and torque against what `motor_service` trips on (the 5.4 rad/s e-stop,
the 0.8 × rated motor idle). It exits 1 if the robot fell or anything would have
tripped.

The model is the training model: `sim_service --scene` clamps every actuator to its
drive's torque (`fleet_config.DRIVE_TORQUE_LIMIT_NM`) and clamps targets only to the
command band, as on the robot. `test_mjlab_policy.py` compares the compiled training
model (`params/model_summary.json`) with it field by field. Three differences are
accepted:
- the time step: training uses 2 ms (scene.xml's), sim_service 1 ms;
- the solver iterations;
- the feet's contact priority, which decides nothing while the feet and floor share
  parameters.

### Calibration: how the pieces fit

- **Damiao (hips):** measured zero (`joint_calib.py`), persistent across power cycles
  (checked 2026-11-05). `motor_service` treats them as
  calibrated from boot.
- **ODrive (knees, ankles):** zeroed at power-up. Each session they are homed against
  their stops (`dodo_ctl home`, below). The fallback: put them in a reference pose by
  hand (`fleet_config.REFERENCE_POSES`) and `dodo_ctl calibrate --pose <name>` makes
  their current readings those angles. `straight` (legs hanging straight, by eye; the
  default of `dodo_startup.py --ref-pose`) varies 0.04-0.2 rad between sessions. **`sit`** (knees
  folded and ankles toe-down against their hard stops) is meant to replace it but is
  BLOCKED (`fleet_config.BLOCKED_REFERENCE_POSES`; the service refuses it): both starts
  from it e-stopped on the left knee, cause unknown (HANDOFF log 2026-12-01 (b)). Its
  angles are "lo"/"hi", resolved to `joint_calib.py`'s stops (`real2sim.resolve_pose`).
  `motor_service` refuses to enable, and `ZmqEnv` to run, until every joint is calibrated.
- **Homing the ODrive joints** (`dodo_ctl home`, `motor_service._Homing`; user,
  2026-12-08; it replaces the old "no homing drive" rule). It addresses that rule's
  reason, overloading the printed parts and belts: the DRIVE caps the push. Set_Limits
  lowers its motor current to `HOMING_CURRENT_A` (RAM only), so whatever the setpoint,
  a knee pushes ≤ 1.06 Nm and an ankle ≤ 1.18 Nm (they hold 1.2–1.4 Nm standing).
  - **Order** (`fleet_config.HOMING_STOPS`): ankles toe-down ("hi"), then the knee of
    the same leg folded ("lo"), its foot held tucked, since an untucked foot stops the
    fold ~0.1 rad short.
  - **Finding the stop:** the setpoint leads the joint at 0.3 rad/s. The stop is where
    the joint stays still for 0.2 s while the setpoint is ≥ 0.05 rad ahead, so pushing
    at the cap. 0.3 s more of the push; the mean reading is the stop.
  - **The zero:** that reading becomes the stop's angle in `joint_calib.py`. The zero
    is only as right as that angle, which is measured once (below), not per session.
  - **The other stop** (`HOMING_FAR_STOPS`, ctl `far=`): then the far stop the same way
    (knee swung back, toe up; the foot back to tucked after, for its knee). Both stops
    found become this session's limits (status `stops_rad`, `stops_from`): the band
    ends exactly `STOP_MARGIN_RAD` inside each, the "limits per run". A range more than
    `HOMING_RANGE_TOL_RAD` shorter than `joint_calib.py`'s is a false stop: e-stop.
    `calibrate` and `odrive_calibrate` give the file's stops back (a new frame).
  - **After:** back off 0.1 rad, the leg to `straight`, limp, the saved limits back
    (`enable` sets them back too).
  - **Mode:** `HOMING_SETS_ZERO` is True since 2026-12-08: `home` alone sets the zeros
    and limits every session, with no reference pose. `zero=false` (after a careful
    `calibrate pose=straight`) re-measures the stops in that frame instead, the frame
    kept; `calibrate_joints.py --set-stop` writes them. Measure at the default current:
    another one shifts the zero by the drivetrain's wind-up.
- **The stops** in `joint_calib.py`: the knees' and ankles' are homing's own,
  motor-pushed at 1.5 A and read in a careful `straight` frame (HANDOFF log 2026-12-08
  (l)–(o): three runs, ≤ 0.012 rad apart, the left knee's swung-back stop excepted:
  0.08). A pushing motor reads ~0.06 rad deeper per end than a hand push (play and
  wind-up), so they lie outside the old by-hand ones. The hips' are 2026-11-05's.
- **`motor_service`** talks joint units on the wire (sim radians, rad/s, joint Nm) and
  converts each joint through its `real2sim.JointCal` (sign, zero, gear ratio). Commands
  are clamped 0.1 rad inside the measured stops. The PD gains are
  `fleet_config.JOINT_KP/JOINT_KD` (= `dodo_assets`' scene.xml): straight into the
  Damiaos' MIT frames, and over CAN into the ODrives at enable (Set_Pos_Gain /
  Set_Vel_Gains, no integrator). `--gain-scale` / `dodo_ctl gains --arg scale=` for
  soft first tests.
- **`real2sim.py`** is what a reading means: `q = sign · (raw − zero) · scale`, scale 1 for
  a Damiao, 2π / gear ratio for an ODrive (`fleet_config.GEAR_RATIO`). Every tool that
  turns a reading into an angle goes through it.
- **`calibrate_joints.py`** measures what that needs: each knee/ankle's gear ratio
  (`--ratio`), which motor drives which joint, each joint's sign and zero (the main pass,
  from the legs-straight-down zero pose by default), and the stop angles (`--limits`). It
  writes `joint_calib.py`, recording the ratio each entry was made with. Its `--home`
  re-zeros that file by pushing each joint to a stop by hand.
- **`visualize_hardware.py`** (was `visualize_motor_state.py`) is the acceptance check:
  the meshed model follows your hands, the right way and by the right amount, or
  something above is wrong. Its body tilts with the IMU (roll and pitch through the
  deployment path, `AXIS_REMAP` included; the heading is arbitrary without a
  magnetometer, so it isn't shown unless `--imu-yaw`), with the tilt and the gyro
  printed. On exit it lists the range each joint reached and the largest tilt.
  `--no-imu` / `--imu-only` (no CAN, works on a Mac).

**ODrive drive calibration:** the drives lose their motor/encoder calibration at
every power-off (incremental encoders) and refuse closed loop until `dodo_ctl
odrive_calibrate` has run (found 2026-11-05: `procedure_result` NOT_CALIBRATED, no error
bit). `motor_service` checks each ODrive really reaches closed loop at `enable`
(fail-closed otherwise) and e-stops if one leaves it while enabled.

**The torque units they report are motor-side** (`fleet_config.ODRIVE_TORQUE_IS_MOTOR_SIDE`),
checked 2026-12-08: under the homing's 1.5 A cap every drive reported exactly 1.5 A ×
0.02757 Nm/A × its gear ratio at the joint (HANDOFF log 2026-12-08 (l)). Gearbox
losses aren't in it. **Read from the drives
(2026-11-13):** ankles and the new left-knee board: vel_limit 100 turns/s, current
limited at 7 A (inverter) × 0.0276 Nm/A = 0.19 Nm at the motor, so **4.9 Nm at a knee,
5.5 Nm at an ankle**, against 2.9 / 1.4 Nm for `home`. The right knee had 3 A (2.1 Nm),
vel_limit 18 and a 25 V trip until 2026-11-26; it now has the left knee's limits
(`tools/odrive_config.py limits`, saved), and the push test holds > 4 Nm on both knees.

## The sim-to-real contract

`rl_env.py` holds everything the policy knows, as a `PolicyContract`: joint order,
default pose, action scaling, observation layout, gait clock. `run_policy.py` runs the
same loop against either backend:
- `--backend sim`: MuJoCo in-process, lockstep (`sim_env.py`). Fast checks.
- `--backend zmq`: through the services, in real time. Against `sim_service.py` this is the
  full rehearsal; against `motor_service` + `imu_service` it is the robot. (`real` is an
  alias.)

The current contract is the `dodo_stand` policy's:
- **Action:** `target = default_pos + 0.5 · action` (rad, 8 dims, policy joint order).
- **Observation (30):** `[base_ang_vel(3), projected_gravity(3), joint_pos − default(8),
  joint_vel(8), last_action(8)]`. There is no `base_lin_vel`, because the robot can't
  measure it.
- **Joint order:** `hip_l, hip_r, upper_leg_l, upper_leg_r, lower_leg_l, lower_leg_r,
  foot_l, foot_r` (Isaac Lab's breadth-first order). The services use the same order on the
  wire (`dodo_ipc.JOINT_ORDER`).
- **Default pose:** hip 0, upper_leg 0.2, lower_leg −0.5, foot 0.3 rad.
- **Gains:** trained with an implicit PD actuator, kp 32 / kd 3. The Damiao hips currently
  run kp 30 / kd 0.5 in MIT units, which are not Isaac Lab's units; matching the behavior is
  an open bench task.

**mjlab policies** (`policies/dodo_velocity/`, `unitree_rl_mjlab` `Dodo-Flat`) bring
their contract inside `policy.onnx` as metadata. `PolicyContract.from_onnx` reads it, and
`run_policy.py` and `tools/sim2sim.py` pick it up by themselves (`--task` doesn't apply):
- **Joint order:** dodo_assets' MJCF order, right leg first: `hip_r, upper_leg_r,
  lower_leg_r, foot_r, hip_l, upper_leg_l, lower_leg_l, foot_l`. It is mapped to the
  wire by name.
- **Action:** `target = home + scale · action`. The scale is per joint: hips 0.099,
  knees 0.054, ankles 0.061 rad.
- **Default pose:** dodo_assets' `home`: hip 0, upper_leg 0.45, lower_leg −1.0, foot
  0.55 rad. It is the pose `dodo_startup.py --pose home` ramps to, and the policy starts
  from it.
- **Observation (35):** `[gyro(3), projected_gravity(3), command vx,vy,wz (3),
  gait clock (2), joint_pos − home(8), joint_vel(8), last_action(8)]`. There is no
  base_lin_vel. The clock is (sin, cos) of 2π t / 0.6 s, with t = policy steps × 20 ms
  since the policy took over. It reads (0, 0) while the gait is off, by the contract's
  `phase_gate`. With `command` (2026-11-25), the gait is off while |(vx, vy, wz)| < 0.1.
  With `gait_switch`, it is off while the step-in-place switch is off and |v_xy| + |w_z|
  ≤ 0.1. (0, 0) means stand still; the clock with a zero command means step in place.
- **Gains / limits:** fleet_config's kp/kd, the drives' torque limits, and dodo_assets'
  armature and joint damping: 0.028 kg·m² and 0.22 Nm·s/rad at the hips, measured
  2026-12-08 (each Damiao reports its rotor inertia and viscous damping;
  `tools/damiao_probe.py --params`), 0.005 (a placeholder) and 0.01 at the knees and
  ankles. The 12-07 policies predate the measurement: 0.005 and 0.01 on every joint.
  The commands are clamped to the trained ranges.
- **On the robot:** `run_policy.py --backend zmq --policy … --hold-until-enter` ramps to
  `home` in the air and holds while the gantry lowers it. Press Enter to start the
  policy.

Any other contract means updating `rl_env.py` and adding its run to `policies/`. It then
has to pass the tests below before it goes near the robot.

## Files

| Path | What it is |
|---|---|
| `dodo_ipc.py` | The ZMQ contract: endpoints, binary schemas, joint order, latest-value subscriber, ctl client/server, rate loop. |
| `motor_service.py` | The motor fleet as a service: safety layer, bumpless fail-closed `enable`, boot-pose `calibrate`, `home` (the knees'/ankles' stops, current-capped). |
| `imu_service.py` | IMU serial → `imu` topic. |
| `sim_service.py` | MuJoCo as a real-time virtual robot on the same topics, with optional latency/drop injection. `--scene [--gantry]`: `dodo_assets`' scene.xml with its PD actuators, optionally hanging from a gantry. |
| `zmq_env.py` | `ZmqEnv`, the deployment backend. Refuses to run on stale, e-stopped, disabled or uncalibrated streams. |
| `rl_env.py` | The policy contract (`PolicyContract`: joint order, default pose, observation layout, gait clock; read from an mjlab `policy.onnx` or the S26 constants), the `Env` base and `OnnxPolicy`. |
| `sim_env.py` | `SimEnv`: in-process MuJoCo. Also re-exports `URDF_PATH`. |
| `assets.py` | Where the robot model is: the `dodo_assets` checkout next to this repo (or `DODO_ASSETS`). Every model path is spelled there. |
| `run_policy.py` | The policy runner, for either backend: command `--schedule`, `--hold`/`--hold-until-enter` after the ramp, `--pose`/`--takeover` (start from another pose, blended in), `--record` (every step's observation, action and raw samples to .npz), peak speed/torque vs the trip limits at the end. |
| `fleet_config.py` | **The** robot config: motors, ids, buses, joint limits, torques, boot pose. Edit it here only. |
| `damiao_joint.py`, `odrive_can_joint.py` | One joint each, behind an identical interface. |
| `imu_protocol.py` | Nicla wire protocol: line formats, scaling, `AXIS_REMAP`, baud detection. |
| `firmware/` | Nicla firmware: v2 (flashed) and v1 (rollback). |
| `real2sim.py` | Motor reading ↔ sim joint angle (sign, zero, gear ratio), for every tool. |
| `calibrate_joints.py`, `joint_calib.py` | Guided gear-ratio/sign/zero/limit calibration (read-only, by hand) and its output; `--set-stop JOINT lo\|hi RAD` writes one stop's angle (e.g. measured by `home`). |
| `read_motor_state.py`, `visualize_hardware.py` | Read-only diagnostics: a live motor table, or the meshed MuJoCo model following the robot's joints and IMU tilt (+ reached ranges, largest tilt). |
| `odrive_can_scan.py`, `odrive_can_setup.py`, `odrive_position_control.py` | ODrive: find nodes on a bus; put a drive on CAN (USB, once per drive); tune gains (USB). |
| `imu_check.py`, `imu_sniff.py` | IMU acceptance test; raw dump, range cross-check, `--axes`. |
| `imu_locate.py` | Measures the IMU mount (three poses + a ruler) and writes, from `dodo_assets/imu_mount.json`, the IMU blocks of its URDF and MJCF, its README rows and our `AXIS_REMAP`; `refit [--exact]` re-solves from the stored poses; `check --live` verifies on the robot. |
| `setup/99-dodo-can.rules` | udev rule: the two USB-CAN adapters → `can_dm` / `can_od` by serial, up at 1 Mbit, transmit queue 1000. |
| `tools/` | `dodo_ctl.py` (ctl CLI; `home` follows the run and prints each stop), `dodo_startup.py` (power-on ritual without a policy, `--home` to home the knees/ankles; the PD stand, its pose adjusted with `--legs-back`/`--squat`/`--stance`; `--hip-steps 0.03`, hanging: the hips' step test, each hip joint stepped and back, recorded at 200 Hz, HANDOFF 2026-12-09 (g)), `pd_push_test.py` (push a held joint by hand: real stiffness vs kp, torque units, the ODrive's torque cap), `odrive_check.py` (one drive's calibration, logged: is the motor connected?), `zmq_echo.py` and `zmq_hz.py` (topic echo and rate), `sim2sim.py` (an mjlab policy through the whole stack on a private sim_service, checked), `damiao_probe.py` (which Damiao motors answer on can_dm: one register read each, read only; `--params` also reads each motor's own constants: rotor inertia and gear ratio, so the joint's armature = inertia × ratio², plus damping, torque constant, gear efficiency), `imu_latency.py` (listens only: how late the IMU is vs the joint states, per pitch joint, the gyro vs the fused orientation, the IMU pitch vs the legs' joint angles, and motor_service's own delay from the drives' raw CAN frames; in the PD stand, rocking the robot by hand; `--save` keeps the raw data), `replay.py` (a `run_policy --record` .npz in the MuJoCo viewer: the measured joint angles posed by the IMU tilt on a floor, the policy's targets as an orange ghost, an overlay per joint (angle/target/speed/torque, over-speed marked); Space/arrows/Home/End to pause, step, change speed, toggle the ghost; `--summary` prints the command segments and each joint's peaks without a viewer; no physics, no odometry). |
| `demo_combined.py` | Sine-drive any joints through the full service stack. |
| `policies/` | The `dodo_stand` runs (Isaac Lab, CAD model; its mjlab port, measured model) and the mjlab `dodo_velocity` runs (`exported/policy.onnx` + `params/`); `policies/README.md` lists them. |
| `docs/zmq.md` | ZMQ topic and schema spec. |
| `docs/imu_locate.md` | Bench procedure for measuring the IMU pose. |
| `HANDOFF.md` | Current state, decisions, history. |
| `dm_position_control.py`, `odrive_joint.py` | Early single-motor scripts, kept for reference; unused. |

## Tests

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # any OS, Python >= 3.10
git clone https://github.com/Atarilab/dodo_assets.git ../dodo_assets  # the robot model
.venv/bin/python -m pytest
```

Everything runs on any machine without hardware (with `dodo_assets` next to the repo): the message layer (`test_ipc.py`), the
service stack against a synthetic robot plus the stand policy through it
(`test_e2e_zmq.py`), `motor_service`'s silent-joint watchdog with the real drivers on
python-can's virtual bus against a fake fleet (`test_motor_watchdog.py`), its homing
against fake drives that move and have hard stops (`test_motor_homing.py`: order, the
foot held tucked, the true zero, both stops as the session's limits, the park, the
current cap and its restore, every abort),
boot-calibration math, IMU parsing, the IMU mount measurement against a simulated IMU
(`test_imu_locate.py`), the fleet config, and the Isaac Lab ↔ MuJoCo contract
(`test_sim2sim_consistency.py`). The mjlab policies: their contract, their training
model against `sim_service --scene`'s, and a `tools/sim2sim.py` run that must stand,
walk and turn without tripping anything (`test_mjlab_policy.py`). The PD stand runs
through `sim_service --scene`
(`test_sim_scene.py`), and `test_dodo_startup.py` covers its pose adjustments. The ZMQ
tests use free ports, so they're safe on the robot machine with `motor_service` up.
There is one known failure: `test_behavior_wrong_order_falls`. The stand policy also
stands with left and right swapped, so that guard can't detect a joint-order regression.

## Next steps

The roadmap (HANDOFF §1): joints real → sim, then the joint limits, a PD standing
controller, Shafeef's standing policy, and later walking (onboard compute + battery).

1. Measure the knee/ankle gear ratios (`calibrate_joints.py --ratio <joint>`) into
   `fleet_config.GEAR_RATIO`.
2. Calibrate (bring-up step 3) and check it with `visualize_hardware.py`; then the
   limits (`--limits`) into `fleet_config.py`.
3. Wire the signs, measured stops and motor mapping into `motor_service`.
4. First motion and the PD stand (bring-up steps 5–6, `tools/dodo_startup.py`). Then match
   the Damiao gains to the kp 32 / kd 3 behavior.
5. Shafeef's standing policy: adapt `rl_env.py`, rehearse it on `sim_service`, settle the
   IMU's ~3° pitch question (HANDOFF §2), then the gantry.
6. ~~Merge `merge-zmq-dev` into `main`~~ (done: `main` contains it).

---

Supervised by Dr. Shafeef Omar and Dr. Hoan Quang Le (TUM MIRMI). S26 team: Maltese Invrea,
Ghonim, Hucklenbroich, Pickrell. Builds on the WS25 team's DoDo Alive! ROS2 stack (CAN
layout, ODrive node ids).
