# Dodo hardware — HANDOFF (cross-session context)

> Purpose: hand this to a new session (Claude or human) so it can pick up exactly where we
> left off. The README is the manual; this file is the state, the decisions and the history.

---

## 0. WORKING AGREEMENT (read first, every session)
**Rule:** after doing *anything* in this project, update this `HANDOFF.md` and/or the
`README.md` before ending the session. We work across different computers with fresh
sessions, so the repo files are the *only* shared memory — a new chat gets its full context
by reading these. Keep §2 and the log honest (mark what's done, note what's untested,
record decisions). If you change code, reflect it here in the same turn.

Machines: since 2026-11-04 the robot is driven from **`TUM770035243-11`** (Ubuntu 24.04,
Python 3.12, RTX 3090; repos in `/home/dodo/git/`). It replaced the old robot PC
(`/home/dodo/Documents/dodo/`, Python 3.10), which had an issue. Development also
happens on Macs. Anything touching the motors/CAN runs on the robot machine. The IMU is
plain USB serial, so `imu_check.py` and `imu_locate.py` also run from a Mac with the
Nicla plugged into it (`--port /dev/cu.usbmodem*`). Setting up a machine: README
*Machine setup*.

**Resuming on any machine.** Work on `main` (it contains `merge-zmq-dev`). The robot
model is dodo_assets' measured one (log 2026-12-04 (b)), on the fork's branch until it
is merged into Atarilab's:
```bash
git clone git@github.com:cecimaltese/dodo_rl_hardware_S26.git && cd dodo_rl_hardware_S26
git clone -b measured-mass-com https://github.com/victor-hucklenbroich/dodo_assets.git \
    ../dodo_assets                                    # the robot model
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # Python >= 3.10
.venv/bin/python -m pytest   # 377 passed, 2 skipped, 1 xfailed (2026-12-10)
                             # (3 more skips without dodo_rl next to the repo)
```
Then read §2. A Claude session's local memory doesn't travel between machines; this file
does.

---

## 1. Goal
Run a trained policy on the physical Dodo through the same `step(action) → observation`
contract it was trained with. `motor_service` + `imu_service` are the robot,
`sim_service` is a real-time MuJoCo stand-in on the same ZMQ topics, and `ZmqEnv` +
`run_policy.py` drive either one. The policies so far come from the S26 Isaac Lab project
`dodo_rl`. The next one is trained by Shafeef Omar from `Atarilab/dodo_assets`.

**Roadmap (agreed with Shafeef, 2026-11-04):**
1. Joints real → sim, accurately: mapping, sign, zero, gear ratio (`real2sim.py`; the
   visualizer is the check).
2. The real joint limits.
3. A simple PD standing controller on the robot (joint-space PD to the default pose).
4. Shafeef trains a standing policy; deploy it through `ZmqEnv`.
5. Walking. Onboard compute: a Raspberry Pi 5 (4 GB) is being tried first, powered from
   the 24 V tether (user, 2026-12-01; log (e)). The battery comes later.

---

## 2. Current state (2026-11-04)
The subsystem table is in the README (*Status*). In short: everything is verified in sim,
the IMU pose is measured, CAN is up on the new machine, and nothing has been commanded on
the robot yet.
- **Verified:** the stand policy in MuJoCo (30 s+ lockstep; 10 s through the full ZMQ
  stack), the IMU on the bench and its pose on the robot (axes/signs by live check), power +
  CAN on the repaired robot (all 8 motors answer), the visualizer reading the live
  ODrives. The test suite runs anywhere: 174 passed, 1 known failure (the joint-order
  guard), 1 skip (stale flat run); without `dodo_rl` beside the repo, 3 more
  training-side skips. Python 3.12 (new robot machine); before 2026-11-04, 3.10.
- **Never run on hardware:** `motor_service`, the safety layer (including the silent-joint
  watchdog, fixed 2026-11-04), any commanded motion.

**Next steps, in order** (roadmap step 1 is 1–4 here):
1. ~~Knee/ankle gear ratios~~ — done 2026-11-05: knees 25.6, ankles 28.5
   (`fleet_config.GEAR_RATIO`; log).
2. ~~Persistence~~ — done 2026-11-05: Damiao zeros survive a power cycle, ODrive zeros
   don't (log). The startup reference pose follows from that (§3, open question there).
3. *(2026-11-05: main pass + `--limits` done and reviewed (log); `hip_right` sign fixed;
   zero pose confirmed against the URDF by photo. The reference pose is now a sitting
   pose (§3). Next per the user: the PD stand in sim, then on the robot, then a policy
   (log 11-05 (c)).)*
   **Calibrate** (README bring-up step 3): the main pass at the zero pose (the default:
   legs hanging straight down, soles level, body level by `imu_locate.py level`), then
   `--verify`, then the visualizer as the acceptance check: every joint follows your
   hands the right way and by the right amount. The July `joint_calib.py` was deleted
   2026-11-04 (git: `0ecb5c7`). `calibrate_joints.py` now polls every motor and calls a
   silent one OFFLINE; July's did neither. Watch the hip pitch (`upper_leg_*`) signs: their
   measured ranges are the mirror evidence (`fleet_config.py`).
4. **Limits** (roadmap 2): `calibrate_joints.py --limits` (both hard stops per joint, in
   sim radians); the visualizer's exit table shows the reached range too. Then
   `fleet_config.JOINT_LIMITS_RAD` ← the measured stops (all 8, in the sim frame) and
   `BOOT_POSE_RAD` ← the stops the ODrive joints are folded against at power-on (knees at
   `sim_lo`, ankles at `sim_hi`; `--home` uses `sim_hi` for every joint).
5. ~~Wire the calibration into `motor_service`~~ — done 2026-11-05 (log 11-05 (g)).
   Smoke-tested on the real buses, disabled; never enabled on a motor yet.
6. **PD standing controller** (roadmap 3). *In sim: done 2026-11-05* (`sim_service.py
   --scene --gantry`, README *Rehearse the PD stand in sim first*; log 11-05 (e)). On the
   robot, on the gantry: README *Bring-up* steps 4–7 (calibrate `straight`, one joint
   at a time at gain scale 0.3, `home` in the air raising the gains live, then lower).
   The stand has little margin forward (log 11-05 (e)): keep the gantry close to taut,
   and watch which way it wants to tip. Re-take the weight before ending `dodo_startup`
   (its park ends limp).
   **2026-11-25: the robot stands on the floor** with `dodo_startup.py --pose home
   --stance 0.1 --legs-back 0.2 --squat 0.175 --ramp 5`. `home` itself tips over
   backwards: the robot's COM sits ~50–90 mm further back over its feet than the CAD
   model's, most likely the cables pulling at the back (log 2026-11-25 (b)). Next: lift
   the cable bundle while it stands (tips forwards = cables), route the cables up to the
   gantry, re-find the stand; the IMU pitch rules out joint zeros.
   **~~The right knee's current limit~~ — done 2026-11-26 (log (f)):** it had 3 A
   (2.1 Nm), vel_limit 18, DC +2.5 A, trips 20–25 V; `tools/odrive_config.py limits
   --drive 7 --like 3 --save` gave it the left knee's (10 A → inverter 7 A = 4.9 Nm,
   vel_limit 100, 6–30 V), keeping its index search. Push test: both knees > 4 Nm.
   **`sit` is BLOCKED (2026-12-01 (b), (c)); calibrate `straight`.** Next: find the left
   knee's fault, re-measure the stops, unblock `sit`, rehearse sit → `home` on the
   gantry, then a stand-up from the floor (torque is no longer the blocker: ~3.1 Nm
   peak per knee in the model at the −80 mm COM, log (e)). Open: the left knee's
   transmission slips under hand handling (log (e)): check it mechanically.
   **2026-12-08 (k)–(o): homing instead of by-eye `straight`** (`dodo_ctl home`,
   current-capped, both stops). The stops were measured by homing in a careful
   `straight` frame and adopted, and `HOMING_SETS_ZERO = True`: each session is
   `odrive_calibrate` → `home` → `enable`, no reference pose. Since 2026-12-09 both
   legs home at once (~1 min). **The left knee's commutation broke in a park** (log
   2026-12-10 (b), its drive's own frames: it drove the knee the wrong way at the homing
   cap). The cause is open: lost encoder counts, or something else (both knees' readings
   drift when moved by hand, log (c)). The stalls blamed on its dragging motor bearing
   (2026-12-09; homing lets its range come out 0.5 rad short,
   `HOMING_RANGE_TOL_BY_JOINT`) may be the same. **Until it's understood, no `enable`
   with it.** Its park gets 2.0 A (`HOMING_PARK_CURRENT_A_BY_JOINT`, log (c)); the park
   aborts on a joint moving away from `straight` and leaves one that stops short
   uncalibrated. Before
   policy runs, `home` twice: its "previous frame" offset ≤ ~0.02 (log 2026-12-09 (b),
   (c)). **The left hip pitch's zero moved** when the leg was remounted (log 2026-12-09
   (d)): re-zeroed 2026-12-09 (joint_calib.py: its zero and raw stops +1.004 rad, the
   stops in joint angles unchanged); log (e)'s policy runs ran on it.
7. **Shafeef's standing policy** (roadmap 4): adapt `rl_env.py` to its contract, add the
   run to `policies/`, rehearse on `sim_service`, then the gantry. Before it runs on the
   robot, settle the IMU's pitch (below).
   **2026-11-25 (log (c)): an mjlab velocity policy** (`unitree_rl_mjlab` `Dodo-Flat`,
   `policies/dodo_velocity/`) already runs through this stack in sim: its contract comes
   with its `policy.onnx` (`rl_env.PolicyContract`), `tools/sim2sim.py` checks it, and
   `test_mjlab_policy.py` holds its model to `sim_service --scene`'s. On the robot it
   would start like `dodo_startup.py --pose home --ramp 5`:
   `run_policy.py --backend zmq --policy … --hold-until-enter`. An mjlab policy from
   Shafeef would use the same path if it carries the same metadata.
   **2026-11-26 (log): the training config has a gait switch** (stand still vs step
   in place on a zero command), more domain randomization and mild observation noise.
   No policy has been trained with it yet; the next `Dodo-Flat` run will be the first.
   **2026-12-04: retrain on dodo_assets `measured-mass-com`** (4.02 kg, measured COM,
   no sole pads, key `stand`; log 2026-12-04 (b)). Both vendored policies are trained
   on the CAD model and would not stand on the robot. Before the run, in
   unitree_rl_mjlab: train around `stand`, not `home`, and set the base height to match.
   **2026-12-07 (log): both retrained on the measured model, every other training
   parameter unchanged (user)**, so around `home` and the S26 default, not `stand`:
   `policies/dodo_velocity/2026-12-07_12-15-47` (`Dodo-Flat`) and
   `policies/dodo_stand/2026-12-07_12-30-22` (the S26 stand task, ported to mjlab).
   In sim the gait policy stands, walks and steps in place (switch, or yaw ≥ 0.15),
   but it has **no safe start on the floor:** `home` tips over under PD, and taking
   over straight from `stand` trips the 5.4 rad/s e-stop in the first 0.07 s. Next,
   the user's call: retrain around `stand`, or add a soft takeover (blend the first
   0.3–1 s of policy targets in; it worked in a scratch sim2sim). The stand port
   stands only strained (hips at their stops, 27 Nm) and can't run under motor_service.
   **2026-12-08 (log): the start is `stand` with a soft takeover** (`run_policy.py
   --pose stand`, 0.5 s; user: test before any retrain). In sim2sim nothing trips
   (≤ 1 rad/s at the takeover). The robot run: README *Bring-up* step 8. The stand
   policies stay sim only.
   **2026-12-08 (b) (log): on the robot the takeover worked, then the legs moved
   restlessly and it fell after ~5 s.** In sim that takes an IMU ≳ 25 ms later than
   the joint states, or joint zeros ~0.1 rad off; the streams themselves are healthy.
   Next: `tools/imu_latency.py` in the PD stand, then the policy with `--record`.
   **2026-12-08 (c) (log):** the IMU isn't late, but the joints read the body's rocking
   ~55–65 ms after the IMU (gentle rocking; maybe the feet rocking). The tool now times
   motor_service from the raw CAN frames; next: rock firmly, `--save`.
   **2026-12-08 (d) (log):** motor_service is fast (CAN → states ~3–5 ms); the joints
   carry only 20–34 % of the body's rocking: compliance, play or the feet, not a delay.
   Next: the policy with `--record`; a push check per joint on the gantry.
   **2026-12-08 (e) (log): recorded run: it stood still 22 s in the policy's own stance
   (same as sim, right leg out ~9°)**; a push tipped it over the heels and the catch
   step (6.8 rad/s) tripped the 5.4 rad/s over-speed e-stop. IMU likely ~3° nose-down.
   **2026-12-08 (f) (log): a third run fell hard; since then the two LEFT hip Damiaos
   (0x01, 0x02) don't answer on CAN** (the right pair and the ODrives do): wiring/power
   on the left, `tools/damiao_probe.py` to check.
8. ~~**Merge `merge-zmq-dev` into `main`**~~ — done: `main` contains it (work on `main`
   since 2026-11-25).

**IMU, for step 7:** the exact-fit record is in `dodo_assets` once the PR from
`victor-hucklenbroich/dodo_assets` branch `imu-exact-fit` is merged (2026-11-05); until
then Atarilab's `main` still has the snapped one, and `imu_locate.py check` fails on
AXIS_REMAP against it.
Two phone-levelled placements still disagree by ~3° in pitch (11-02 reads 0°, today's
3.2°/3.9° nose-down; the phone lay on its edge, so not the camera bump). It doesn't touch
training (the policy observes the body frame, so the mount rotation cancels in sim) and
the PD stand doesn't use the IMU. It matters only through `AXIS_REMAP` on the robot: one
careful level with `imu_locate.py level` running, then `measure --skip-position --exact`
if it still reads ~3°. Weight: **4.02 kg** (precision scale, 2026-12-04; the CAD says
4.72 kg). Whole-robot COM in the floor-stand pose: 41 mm in front of the heel, 64 mm
behind the CAD's (log 2026-12-04).

---

## 3. Decisions (don't re-ask)
- Transport → **ZMQ, not ROS2** (2026-07-06). The ROS2 nodes were deleted on 2026-10-30;
  their last state is at `658874c`.
- **ODrive drive calibration every power-up, over CAN** (2026-11-05): `dodo_ctl
  odrive_calibrate` (motors move 8-16°, ~16 s, legs free), before the joint calibration.
- **Drive faults while disabled are reported, not e-stops** (2026-11-05): nothing to stop,
  and the e-stop's IDLE would cancel the other drives' calibration. `enable` refuses.
- ODrive transport → **CAN Simple**. USB only for configuration. **The PD gains go over
  CAN** (2026-11-05; Set_Pos_Gain 0x1A / Set_Vel_Gains 0x1B, firmware 0.5 and 0.6;
  RAM only), set by `motor_service` at every enable from `fleet_config.JOINT_KP/JOINT_KD`
  (the earlier "gains can't be set over CAN" was wrong).
- CAN → **two buses**, one adapter each, pinned by serial to `can_dm` / `can_od`.
  ODrive nodes 3/4/7/8 (measured on the live bus).
- ~~**No powered homing, ever**~~ (2026-07-06: it could overload the 3D-printed parts
  and belts) → **homing with the drive's current capped** (user, 2026-12-08, log (k)).
  The drive limits the push: 1.5 A ≈ 1.1 Nm at a knee or ankle, under what they carry
  standing. Feet first, then knees; both legs at once, in lockstep (user, 2026-12-09;
  `parallel=false`: one joint at a time). ctl `home` only, never automatic.
  `motor_service` never auto-enables.
- **The final per-session flow needs no reference pose** (user, 2026-12-08, log (m)):
  `odrive_calibrate` → `home` (zeros and limits from both stops) → `enable`. A
  `straight` is only for measuring each stop's angle, once (and again after anything
  that moves a stop or a transmission). Both stops are homed every run, and they are
  that session's limits.
- **Zeros (2026-11-05, measured):** the Damiao zeros are stored (they survive a power
  cycle); the ODrive zeros are re-established every session from a reference pose
  against the hard stops (the user's "tuck"), then a short startup move to a working pose.
- **ODrive zero per session from a named reference pose** (2026-11-05,
  `fleet_config.REFERENCE_POSES`, `dodo_ctl calibrate --pose <name>`; no default, so
  nobody calibrates against a pose the robot isn't in). Since 2026-11-26: `sit` (below);
  before, `straight` on the gantry. The
  placeholder `BOOT_POSE_RAD` (URDF limits, 20° off the real knee stop) and July's
  raw-frame `JOINT_LIMITS_RAD` are gone; the stops come from `joint_calib.py`.
- **Reference pose = a bird SITTING pose** (user + Shafeef, 2026-11-05; implemented
  2026-11-26 as `sit`, ODrive half only): **Damiao readings saved there (agreed, NOT
  done: no sitting hip/thigh angles are recorded yet)**, the ODrive joints against
  physical stops (knees "lo", ankles "hi"). Saving the Damiao angles is not re-zeroing:
  their stored zeros stay (log 2026-12-01 (b)). The URDF frames stay; the knee/ankle angles
  ARE the measured stops in `joint_calib.py` (`real2sim.resolve_pose`), never separate
  numbers, so a calibration at `sit` can't disagree with the clamps / over-travel
  check. User's requirement: from the stops the ODrives may only be driven AWAY from
  them. `test_motor_watchdog.py` checks that for every SETPOINT only; it can't show
  which way a motor really turns, and the two e-stops of 2026-11-26 mean the requirement
  is NOT shown to hold on the left knee (log 2026-12-01 (b)). A stand-up from it is
  hardcoded first (or trained into the policy later).
- Safety: `|torque| > 0.8 × rated` → that one motor IDLE (torque normalized 0–1 of rated);
  full e-stop on fault, over-speed, over-travel, silent feedback or a stalled command
  stream.
- Deployment (professor, 2026-06-18): the policy must **not** observe `base_lin_vel`. The
  first target is stand-and-balance (obs 30).
- IMU → firmware **v2** (GAMERV fusion, no magnetometer) + `imu_protocol.py` (2026-10-30).
  The streaming firmware from `zmq_dev` was dropped: it fused the magnetometer and was
  never flashed.
- `fleet_config.py` is the single source of truth for the robot; never copy it
  (`test_fleet_config.py` enforces this).
- **Robot model → `Atarilab/dodo_assets` only** (2026-11-05, user; replaces the
  2026-10-30 "self-contained" decision). Checked out next to this repo; `assets.py`
  spells every path (or `DODO_ASSETS`). `description/` is deleted. Changes to the model
  go to `dodo_assets` by PR (the user's fork: `victor-hucklenbroich/dodo_assets`).
  The reference policy stays in `policies/`. Everything is meant to move to Atarilab.
- Policy training → **Shafeef trains it** (2026-10-30). This repo owns sim2real + hardware.
- **Retraining on the measured model (2026-12-07, user):** only the model data
  changes; every other training parameter stays (so `home` stays the gait policy's
  default pose, and the 12-04 notes to train around `stand` and rescale the DR were not
  applied). The S26 stand task is **ported to mjlab** (`Dodo-Stand`) rather than
  installing Isaac Lab (user's choice).
- **Test the 12-07 policies before any retrain (2026-12-08, user):** the gait policy
  starts on the robot from `stand`, blended in (`run_policy.py --pose stand`); no
  retrain around `stand` for now.
- IMU pose → **one record, `imu_mount.json` in `dodo_assets`** (2026-11-01; moved
  2026-11-05). `imu_locate.py` generates the URDF's `imu_link`/`imu_joint`, the MJCF's
  `imu_link` body, `AXIS_REMAP` and the README's IMU rows from it; never edit those by
  hand. Orientation is snapped to the nearest square
  mounting unless `--exact`. Position is measured by hand, since it only affects raw
  accelerometer readings, which the policy doesn't observe.

---

## 4. Log (newest first)

### 2026-12-10 (e) — `tools/replay.py`: a recorded policy run in the MuJoCo viewer (run_1210_step.npz)
- **User:** visualize `run_1210_step.npz` in MuJoCo.
- **Built `tools/replay.py`:** plays a `run_policy --record` .npz back in the viewer, no
  physics: the measured joint angles (wire order) into the meshed view model, the body
  tilted by the IMU's fused quaternion (roll/pitch only; `--keep-yaw`), its lowest
  collision box on a floor (`--no-floor`: base at the origin; no odometry, so it never
  moves sideways or forward). The policy's raw target (default + scale x action, mapped
  from the policy order by name) is a translucent orange ghost of the legs (the base is
  left out: it shares the pose). Overlay: time, command, tilt, per joint angle/target/
  speed/torque, `!` over 4.5 rad/s, `E-STOP` over the trip limit. Keys: Space pause,
  Right/Left +/-1 s (paused: one step), Up/Down speed 1/16..4, Home start, End ghost.
  `--start/--end/--speed/--loop`; `--summary` prints the command segments and each
  joint's peak speed/torque with their times, without a viewer. During a `--takeover`
  the ghost is the policy's wish, not the blended target that was sent.
- `visualize_hardware.build_view_model(floor=True)` adds the checkered floor, a
  directional light with shadows (shadow map 8192: no acne). Default off, so
  `visualize_hardware.py` is unchanged; the box-hiding check now compares ints (an
  enum `in` tuple compare had hidden the meshes too; caught by the render check).
- **run_1210_step.npz (summary):** 35.0 s, no e-stop: stand 0-5 s, wz 0.15 (stepping)
  5-25 s, stand 25-35 s. Peaks all at ~10 s: knee_R 4.26 rad/s, knee_L 3.74, thigh_R
  3.66, hips 3.3/3.2 (trip 5.4); torque <= 5.4 Nm. Largest tilt 10.9 deg at 7.86 s
  (10.3 right-down); at the end +2.7 nose-down. Measured vs target up to 0.11 rad at 10 s.
- **Tests (`test_replay.py`):** a synthetic run written by run_policy's own `Recorder`:
  targets mapped policy -> wire, the summary's segments/peaks, the floor (lowest box at
  z = 0, ghost shares the base), the playback clock and every key, the overlay marks,
  the viewer loop with a fake viewer (ghost legs tinted, base invisible, End hides it),
  meshes visible with and without the floor. Mutations caught: the old enum compare,
  the ghost's base tinted. Suite: 377 passed, 2 skipped, 1 xfailed.

### 2026-12-10 (d) — more park current didn't help: the left knee's encoder stops updating at the start of the park
- **User:** ran `home` with the park current at 2.0 A (15:13), then set 3.0 A (15:16).
  Recorded passively (motor_states, all four ODrives' frames).
- **2.0 A (15:14:50):** the knee left its back-off point toward `straight` normally,
  then at +1.531 rad its encoder reading froze (12.690 turns, not a count of change for
  3.5 s) while the drive sat at its 2.0 A cap pushing toward `straight` and its setpoint
  ran 6 turns ahead. A drive whose encoder stopped updating holds its field still, which
  holds the rotor like a stepper: "stuck at the cap". Limp, the reading moved again.
- **3.0 A (15:17:18):** the same at +1.517, frozen ~30 ms, then the counts resumed off
  by what they missed: the motor ran AGAINST its own 3.0 A to +10.2 turns/s (2.49 rad/s)
  within 30 ms; the homing over-speed check (2 rad/s) e-stopped it.
- **All four of today's left-knee failures** started this way within 0.01–0.08 rad of
  where the park starts (+1.569, just off the far stop): 14:26 +1.485 (→ wrong way),
  15:02 +1.558 (stuck), 15:14 +1.531 (stuck), 15:17 +1.517 (→ wrong way). In ~2 h of
  recordings (six homing runs) no other drive was ever driven against its own torque
  (left knee 2, left ankle 0, right knee 0, right ankle 0), though the user's hand test
  drifts on both knees. The right knee reported `axis_error 0x20000` at the start of its
  knee stage in three runs (15:00 aborted; 15:14, 15:16 passed).
- **So:** the left knee's encoder signal drops out, at that point of the park: a cable or
  connector strained there (the leg swung back, the hip limp), its mounting, or noise as
  all four drives start the park together. No current cap fixes a dropout; more current
  makes the wrong-way runs faster. Claude's advice: the park current back to the
  default, then find the dropout by hand: the shank slowly through that region near its
  far stop, the drives limp, `tools/odrive_config.py watch` (node 3) or recorded, and
  the encoder cable/connector and the hip's cable bundle wiggled in that pose.
- **User's decision:** leave it for now and move the left knee's back-swing stop
  earlier on the robot: it only happens that far back, and no policy needs the knee
  there. Caveat (Claude): not every event was back there (2026-12-09 15:31 at +0.21
  mid-park; the 12-01 (b) runaways coming out of the fold). Homing's checks catch it
  anywhere; at full current it would be a runaway.
- **After the stop is moved:** `odrive_calibrate` → `home`. The log line "lower_leg_left's
  far hi stop at +X rad" is the new angle, printed before the range check, which may
  e-stop on the shorter range. Then, service stopped, `python3 calibrate_joints.py
  --set-stop lower_leg_left hi X`, restart, `home` twice. Then the left knee's
  `HOMING_RANGE_TOL_BY_JOINT` entry (0.5) and `HOMING_PARK_CURRENT_A_BY_JOINT`
  (3.0 A) can go: the default range tolerance applies again, and the park pushes at
  1.5 A.

### 2026-12-10 (c) — the left knee's park gets a higher current cap (2.0 A); its stops stay at 1.5 A
- **User:** with `tools/odrive_config.py watch`, BOTH knees' readings drift when moved
  back and forth by hand, so the encoder isn't the main issue; increase the left knee's
  cap, it needs to push a little harder. `HOMING_RANGE_TOL_BY_JOINT` 0.75 didn't fix it
  (it only judges the range after the far stop; the park comes after that).
- **15:00 and 15:02 (log only, not recorded):** 15:00 aborted on the RIGHT knee:
  `axis_error 0x20000` "after BUSY", a bit the service doesn't decode (fw 0.6 docs: a
  motor-thermistor over-temperature or a homing/endstop flag, depending on the error
  set; odrivetool `dump_errors` would tell); not seen again in the next run. 15:02: the
  left knee's park stayed at +1.558, its back-off position, pushing 1.05 Nm at the cap;
  reported, left uncalibrated (log (b)'s check).
- **Built:** `fleet_config.HOMING_PARK_CURRENT_A_BY_JOINT = {"lower_leg_left": 2.0}`, a
  higher cap for the park only, set as it starts (1.41 Nm at a knee). The stops, and so
  the zero and the range, stay at `HOMING_CURRENT_A`: a harder push winds the drivetrain
  up more and moves the zero (`HOMING_SETS_ZERO`'s note). The saved limits go back after
  the park as before. `home`'s reply lists it (`park_current_a`) and its log names it; a
  value above `HOMING_MAX_CURRENT_A` (3 A) is refused. A short joint's result carries
  `park_cap_nm`, and the table shows push/cap.
- **Caveat (Claude):** the 14:26 recording showed the drive at its cap pushing toward
  `straight` while the knee drove the other way (log (b)); more current pushes that
  harder, and the park aborts once it moves 0.1 rad away. Both knees drifting by hand
  doesn't decide it: back-driving through the belts can skip teeth on either, which
  shifts the reading but not the commutation. The 15:02 stall (no backing away) could be
  a jam that more push breaks. The next run is recorded (motor_states and all four
  ODrives' frames) to tell which.
- **Tests:** the park current: refused above the ceiling; otherwise that joint's limits
  go 1.5 → 2.5 (park) → saved, its stops pushed at 1.5 A, the others 1.5 → saved; the
  caught-knee test expects its park cap; the config check bounds it. Mutations caught:
  never applied, applied from the start (would move the zero), no ceiling. Suite:
  370 passed, 2 skipped, 1 xfailed.

### 2026-12-10 (b) — the left knee's encoder loses counts (its drive's frames); `enable` fails closed; the CAN queue
- **User:** `home` left the left knee bent again; then `dodo_ctl enable`: "CanOperationError:
  Failed to transmit: No buffer space available [Error Code 105]". The CAN buffer was
  enlarged once before: the USB replug? (14:25–14:27, recorded passively: motor_states,
  and nodes 3/4/7's CAN frames.)
- **The park, from node 3's own frames:** halfway to `straight` (+1.49 rad, −1.8…−2.2
  motor turns/s, the park's fastest) the encoder reading froze for 40 ms at 7.625 turns.
  Then the motor ran the other way, up to 2.9 turns/s, into its far stop and stayed
  there 3 s, while the drive commanded and measured +1.5 A, its cap, with a torque
  target of −0.041 Nm toward its setpoint; Get_Error 0 throughout. The current loop
  worked and the rotor turned against it: the drive's electrical angle no longer matched
  the rotor. The encoder lost counts, or slipped on the shaft; a belt can't do that,
  since it sits after the motor and its encoder. The new park check reported +1.649
  ("caught?"). Then, limp, the knee fell freely to +0.841: its friction is ~0.1 Nm, not
  the ~1 Nm credited to the "dragging bearing".
- **So, earlier:** the 12-09 back-swing stalls (0.24–0.39 rad short at the cap), the
  stuck fold (blamed on the bearing, log 2026-12-09 (c)), the 15:31 park stall (log
  2026-12-10), the 12-01 (b) runaways and log 2026-12-09 (b)'s drifting reading all fit
  this fault: a commutation off by a varying angle. The 0.5 rad range tolerance hides it.
- **The failed enable left motors powered:** gains, limits and presets went out, then
  the fleet was enabled (the hips first, then each ODrive's closed loop). The last
  ODrive's request met a full transmit queue; the exception ended `enable`, which
  answered ok:false and stayed "disabled". Nodes 3, 4 and 7 sat in closed loop at full
  gains and 10 A, the hips likely enabled, for 10.5 s until Ctrl-C. The left knee
  held still (+0.841, ~0 Nm) on the commutation that had just run it the wrong way.
- **The queue:** both buses at the kernel's default 10 frames; can_od's qdisc dropped 3.
  The user had set 1000 by hand (`ip link set ... txqueuelen 1000`, shell history); the
  replug's new interfaces lost it, and the udev rule never set it.
- **Built:**
  - `motor_service`: `enable`'s energizing steps are `_energize()`; any exception in it
    disables every motor again and says "fail closed". `_disable_all` retries a send
    that fails (25 × 2 ms; a full queue drains in ~1 ms) instead of swallowing it.
  - Below `MIN_TX_QUEUE` (100 frames) on a CAN interface (`tx_queue_len`, from sysfs;
    the tests' virtual buses have none) the service warns at startup and refuses
    `enable`, naming the `ip link` command.
  - Homing's park: a joint that gets `HOMING_WRONG_WAY_RAD` (0.1) farther from the pose
    than it had come while pushed toward it aborts the run ("AWAY … commutation is off
    … odrive_calibrate, then home again"). One still short after the push-on is reported
    and left uncalibrated, its session stops dropped; `enable`'s refusal says why, the
    table marks it "NOT trusted".
  - `setup/99-dodo-can.rules`: `txqueuelen 1000` at plug-in.
- **Tests:** enable whose last ODrive closed-loop request raises ENOBUFS: every motor
  off, "fail closed"; a disable failing twice still goes out; a 10-frame queue refused
  with the command; a knee inverted halfway through the park aborts as a runaway, every
  leg uncalibrated; a knee caught for good is reported, uncalibrated, and refused by
  `enable` with the reason. Six mutations caught. Suite: 369 passed, 2 skipped, 1 xfailed.
- **Next (user):**
  - Now `sudo ip link set can_od txqueuelen 1000` and the same for `can_dm`; for good
    `sudo cp setup/99-dodo-can.rules /etc/udev/rules.d/ && sudo udevadm control
    --reload`.
  - **No `enable` with the left knee until its encoder is fixed:** at full current
    (10 A, ~7 Nm) the same fault is a runaway (12-01 (b)). Look at its encoder cable and
    connector (repaired in November) and the encoder's mounting on the motor, next to
    the dragging top bearing.
  - Read-only check (motor_service stopped; `tools/odrive_config.py watch`, node 3):
    swing the knee by hand between its stops, slowly, then fast, a few times. The
    reading at each stop should repeat. A drift that grows with speed means lost
    counts; a mark on the motor bell tells the encoder from the transmission.
  - Once fixed: `HOMING_RANGE_TOL_BY_JOINT` back to the default 0.15.

### 2026-12-10 — the park leaves the left knee short of `straight` (caught at the cap): now checked and reported
- **(Corrected in (b):** the drive's frames show a broken commutation, not a catch, and
  the friction is ~0.1 Nm. A joint short of the pose is now left uncalibrated, not
  "zero unaffected".)
- **User:** after `home` (2026-12-09, 18:36 and 18:50) the left shank doesn't get back
  to hanging straight: "a small jolt, then the foot moves down, then it goes, but only
  partly". The only change since: every USB cable replugged (IMU, both CAN adapters).
  (The user's "stepper motor style odrive calibration" is `home`.)
- **Not the replug, not the zeros:** can_od received 3.06 M frames since the replug, 0
  errors or drops. Its error-passive state came from motor_service's shutdown IDLE
  frames, sent after the drives lost power at 18:50 and delivered when they powered up
  on 12-10. The homing code is unchanged since 308f6aa. Both runs found the left knee's
  stops at 0.3 rad/s (fold to back-swing 17.3 s between the log lines, as in the
  afternoon) with ranges 4.945 / 4.948 (afternoon 4.93–4.96): its zero, taken at the
  fold, is fine. The `straight` CHECK hint ("a stop angle that is off") misled here.
- **The park never checked arrival:** to `straight` in ~2.5 s (knee ≤ ~0.95 rad/s),
  still at the 1.5 A cap (1.06 Nm at a knee), held 0.3 s, then limp. A joint caught on
  the way was left there, and limp, the bearing's drag keeps the left knee where it is.
- **The 12-09 afternoon recording shows it** (passive, 15:08–15:38, five homing runs;
  an earlier session's scratch `startup_rec.csv`). Four parks clean: the left knee
  within 0.004 rad of `straight` with ≤ 0.3 Nm. At 15:31 it followed the park at
  ~0 Nm, then stopped dead at +0.208 rad, its drive at the cap (−1.05…−1.07 Nm) for
  0.85 s while the right knee finished; the park went limp. With the drive limp it then
  moved at a steady 0.65 rad/s to −0.301 (a hand?), and the enable 13 s later ended with
  the left knee pushing −4.6 Nm against something moving it +0.26 rad. A sudden catch,
  not a drag slowly growing: like that morning's back-swing stalls and the stuck fold
  (log 2026-12-09). Most likely the left knee's motor bearing (log (c)): one park in
  five that afternoon, the user saw it again in the evening.
- **Built (`motor_service._Homing._park`):** held `HOMING_SETTLE_S`; a joint not within
  `HOMING_REACH_TOL_RAD` (0.05) of the pose by then is pushed on, still capped, up to
  `HOMING_REACH_S` (1 s) more, and once there it settles like the others. Still short:
  a warning (where it stopped, how hard it pushed), not an abort. Its zero came from
  its stop, so it stays calibrated and limp where it is. Results per joint: `park_rad`,
  `park_off_rad`, `park_reached`, and `park_push_nm` when short. `home`'s table
  (`tools/dodo_startup.py`, also `dodo_ctl home`) marks it ("parked at +0.208, not
  `straight`: caught, pushing 1.06 Nm"); the hint says it's no wrong zero, and not to
  straighten it by hand. The 1.5 A cap is unchanged.
- **Tests:** the fake drives got a catch (`od_catch`: can't pass a raw position for
  `hold_s` once there) and a Set_Axis_State log. Caught for good at +0.7: homing
  passes, the knee reported at +0.70 pushing at the cap, held `HOMING_SETTLE_S +
  HOMING_REACH_S` after its move, the others straight; the table and the hint as above.
  Caught 0.5 s: pushed on, gets there, settles; nothing reported, limp once there. The
  full run: every joint `park_reached`, held only the settle. Mutations caught: no
  extra push, never reporting, always waiting the full second, the table or the hint
  not marking it. Suite: 365 passed, 2 skipped, 1 xfailed.
- **On the robot (user):** after a short park, don't straighten the left leg by hand
  (moved by hand, its transmission slipped: log 2026-12-09 (b)). `enable` moves it from
  where it is; or `home` again. The bearing: replace it. The catches are getting more
  frequent, and the 0.3 rad/s approaches will be next.
- **Not built:** pushing a caught joint harder (a higher current for the park only).
  Forcing a catching bearing may damage it further; the report is enough to act on.

### 2026-12-09 (i) — `2026-12-09_17-45-34` checkpoint 3800: stands and steps on the measured-robot sim; walks slowly
- **Run `2026-12-09_17-45-34`** (log (h)'s fine-tune, 3001–4999, 55 min): reward −5 → 15–17
  (the old run's 43 on the easier DR), episodes 165 → ~840 steps; tracking reward
  0.22/0.54 (linear/turn) vs the old 0.31/0.71.
- **Checkpoints 3500–4999** (`ev/select.sh`: 128 seeded randomized robots in mjlab with
  the training DR + latency; `faults/measured_eval.sh` through the stack): every one passes
  all six measured-robot runs (stand 20 s, README step 8's stepping run, the full tour,
  flex 60, flex damping 0.15, the rigid sim). mjlab falls 3–13, robots over 5.4 rad/s
  26–44 (≤ 0.1 % of the steps, at the starts and at the hardest DR). **3800**: 3 falls,
  31 robots, deploy peak 3.24 rad/s (4400: 3 / 36 / 3.84, a bit faster). Exported
  (ONNX vs torch 5.5e-06; the contract the 8 driven joints, default `stand`).
- **Its sim results:** measured-robot sim: stand 0.30 rad/s, stepping run 2.46, tour
  2.63, flex 60 2.42, damping 0.15 2.22, rigid tour 3.24; 21-15-36 fell in all but the
  stand. Rigid README step 8 run: OK, 3.3 steps/s, drift 0.04 m/s forward, joints ≤ 2.6.
  The log (r) calibration-error cases: all 12 that reach the policy stand (≤ 0.34 rad/s,
  tilt ≤ 7.6°; bl4k50 falls in the PD hold, as always). **Walks slowly**: 0.09/0.12 m/s
  at 0.3/0.5 (21-15-36: 0.25/0.35), sideways/backward barely, turns 0.2–0.3 at 0.6.
- **Tests:** `test_sim2sim_stands_walks_and_turns` wants > 0.15 m/s at 0.3: for a
  flex-trained policy (`FLEX_TRAINED`: its env.yaml has `flex_stiffness`) > 0.07. Suite:
  363 passed, 2 skipped, 1 xfailed. README step 8 runs it.
- **Next (user):** README step 8 on the robot (stand, then step in place), recorded.
  Walking speed: a longer or from-scratch run with the flex DR, if stepping works.

### 2026-12-09 (h) — the sim check: the legs' flex + the slower hips reproduce the stepping e-stop; retrain started
- **User:** "Lets go for the sim check and then retrain."
- **A model of the real hips** (scratch `rec1209/tau_lag.py`: `FAULT_HIP_CMD_DELAY_MS`
  delays the hips' targets, `FAULT_TAU_LAG_MS` smooths their torque; faults'
  `FAULT_HIP_FRICTIONLOSS`), fitted to log (g)'s step test on the hanging sim: a
  command 8–11 ms late plus 0.4–0.6 Nm friction reproduces the robot's 50 % time
  (35–43 ms) and its 0–2 swings; to also get its slow torque build-up (first change
  15 ms, 0.3× the PD), a 10–15 ms smoothing, which then overshoots more than the
  robot (46–64 %): the real hips are better damped than modeled. **No hip model alone
  makes stepping in place fail** (C11 F0.4, C8 L5 F0.5, C8 L12 F0.6, C11 L10 F0.6, with
  or without the IMU at 68 Hz), even those whose torque lags the PD like the robot's.
- **The legs' flex** (faults' `FAULT_COMPLIANCE_K/_D` + `FAULT_BACKLASH_JOINTS=upper_leg,hip`:
  a spring after each hip joint), fitted to the video directly in MuJoCo
  (`hiptest/flex_freq.py`, hanging, a 0.03 rad hip-pitch step): 30 Nm/rad and
  0.25–0.3 Nm·s/rad give 6.8 Hz, a first swing of 2.4–3.8 mm, 0.46–0.62 left per swing
  (video: ~6.5 Hz, 3–4 mm, ~1/3). At the knees/ankles it would take 15 Nm/rad (sags in
  stance): not there.
- **The step run's schedule** (`run_policy --record` on an in-process sim, `rec1209/sim_step.py`):
  flex alone: still standing, > 5.4 rad/s 0.74 s into stepping; **flex + the measured
  hips: 0.20 s in** (robot: 0.38 s), the hips' torque then lagging the PD as on the robot
  (0.5/0.5); + IMU 68 Hz: 0.22 s; flex 45 Nm/rad: 0.52 s; hips + IMU without flex: fine.
  The sim's body rocks less than the robot's did (±1 vs ±3.7 rad/s): same onset and
  cause (a joint over 5.4 rad/s), not the same picture.
- **Through the deploy stack** (`faults/measured_eval.sh`: `tools/sim2sim.py --pose stand`
  on that sim; flex 30/0.25 + hips C11 L10 F0.6 + IMU 68 Hz) with `2026-12-08_21-15-36`:
  stands still 20 s (tilt 1.2°, as on the robot), **falls** in README step 8's stepping
  run (13.8 rad/s) and in the full tour, also with flex 60 or damping 0.15; the rigid
  sim: OK. That's the bar for the retrain.
- **In mjlab** (eval_dodo, 64 randomized robots, the training DR + latency) the policy
  falls once the flex is in: 25–150 Nm/rad: 9 falls standing, 33–44 per 4 s stepping or
  walking; 60–150: 6 / 10–28; rigid with the hips 0–16 ms late + friction: 2 / 0–2;
  rigid with the IMU 0/20 ms late: 1 / 0–5.
- **Retrain** (unitree_rl_mjlab `a842169`, pushed to the fork 2026-12-10 with `58e13f3`): `get_spec(flex=True)` adds a passive
  `flex_<joint>` hinge after each hip joint (Dodo-Flat randomizes it 25–150 Nm/rad,
  0.1–0.4 Nm·s/rad); every joint-reading term held to the eight driven joints
  (`ACTUATED_JOINTS`), so the contract is unchanged (35 observations, 8 actions); hips
  0–16 ms command delay (knees/ankles 0–8), hip friction 0–0.6 Nm; the actor's IMU terms
  0 or 20 ms late. Fine-tuned from `2026-12-08_21-15-36/model_3000`, 2000 iterations
  (run `2026-12-09_17-45-34`). The export keeps the flex joints out of the contract
  (`driven_joints_only`, `dodo_metadata`), and `test_mjlab_policy`'s model comparison
  drops them from the training model (sim_service is the rigid robot).

### 2026-12-09 (g) — the hips' step test (`dodo_startup --hip-steps`); the hand tests couldn't bend the hips
- **User's hand tests** (log (e)'s plan, `tools/imu_latency.py --save`, PD stand, full
  gains): `hips_floor.npz` (rocked on the floor: body roll −2…+4°, pitch 0…12°) and
  `hips_hang.npz` (hanging, feet pushed). Neither bent the hips: ≤ 7 mrad and 0.25 rad/s
  (hip pitches not at all); the robot rocked on its feet or swung on the gantry instead.
  At that level the hips' stiffness is right (138–149 Nm/rad at 200 Hz, no delay); their
  damping isn't measurable (speeds at the encoder's noise). Knees and ankles exactly as
  set: kp 50, kd 0.73–0.77, no delay (R² ≥ 0.998).
- **Built: `dodo_startup.py --hip-steps RAD`** (≤ 0.08; `--hip-steps-out`): in the hold,
  the robot HANGING, one hip joint at a time steps its target RAD and back, 2× (hip rolls
  outward, as `--stance`; hip pitches +), 0.6 s each, the rest held; every motor_states
  message recorded in a thread with the commands; then park. Refused if a stepped
  target leaves the command band; asks that the robot hangs. Tests: the plan
  (`test_dodo_startup.py`), the run against the hanging sim (`test_sim_scene.py`).
- **The sim's answers** (`sim_service --scene --gantry`, 0.04 rad, scratch fault
  wrappers): ideal hips (kp 150, kd 1.5) reach 50 % in 19 ms, overshoot 26 %, swing
  past the target once, settle in 0.13 s, 1.6 rad/s. Without damping: 82 %, 11 swings,
  > 0.5 s. Torque 5 ms late: 48 %, 3–4 swings. 10 ms late: 106–138 %, 11 swings, up to
  4.1 rad/s. Smoothed over 10 ms: 65 %, 10 swings. Smoothed over 15 ms: the hanging leg
  shakes at 14 rad/s before any step (not the robot: it hung still). For the robot
  0.03 rad: the worst plausible case stays ~3 rad/s.
- **On the robot** (`hip_steps_1209.npz`, 0.03 rad; user: "just some quick twitches",
  the lower legs shaking a little after each, the printed parts flexing): the hips'
  **damping works** (0–2 swings past the target, overshoot ≤ 17 % out / 29–39 % back,
  gearbox friction helping): "no damping" is ruled out. They **respond late**: their
  torque first changes 14.8 ms (14.6–16.6) after the command is published, sim 4.0 ms,
  on all 16 steps; nothing at all before. And **softer**: that first change is 0.2–0.5×
  what the PD asks (sim 0.86×), then it trails the PD by ~10 ms; the leg's acceleration
  matches the reported torque, so likely the real one. 50 % of a step at 35–45 ms (sim
  19). The knee/ankle encoders see ≤ 1 mrad after the hip steps: the lower legs' shaking
  is flex below the motors, which only a camera sees. In sim a hip torque 10 ms late
  crashes stepping in place (log (e)); training covers a 0–8 ms command delay.
- **The user's video** (`~/git/step_test_gantry.mp4`, side view of the right leg, 30
  fps; video time = hold time + 1.06 s): tracking the shank and foot, after each of
  the right hip pitch's steps the hip itself settles within ~2 frames (as its encoder
  says), but the foot keeps swinging: ~6.5 Hz, the first swing ~35–45 % of the step
  (~5 px peak to peak, ~3–4 mm at the foot), a third left each swing, gone after ~3
  swings (~0.45 s). That's compliance below the joint encoders (printed links or the
  knee/ankle belts); the model's legs are rigid. (Near the ~6 Hz rocking of log (e)'s
  stepping run, which was on the floor: suggestive only.)

### 2026-12-09 (f) — an e-stop while enabled damps the joints for 3 s before they go limp
- **User:** "the estop just disables all motors, which causes some pretty harsh
  crashes. Can we instead always hand it to a PD controller with P=0? This way we can
  just damp the fall in any estop situation." Before the hip test of log (e).
- **Built (`motor_service.py`, `damiao_joint.py`):** `_estop` while ENABLED calls
  `_start_damping`: every joint still in its loop (fresh feedback, no fault, not
  idled; an ODrive in closed loop) becomes a PD with kp 0 and its fleet_config kd at
  full scale (hips 1.5, knees/ankles 0.8 Nm·s/rad), the others are disabled at once.
  Damiao: `send_damping(kd)`, an MIT frame with stiffness 0 every tick, its target the
  current reading (and it keeps the replies coming). ODrive: `odrive_gains(kp 0, kd)`
  = pos_gain 0, its vel_gain, no integrator, re-sent every 0.1 s; its setpoint follows
  its reading. After `ESTOP_DAMP_S` 3 s (`_end_damping`): every motor disabled, as an
  e-stop always was, and the ODrives' PD gains back in their RAM.
- **Ends at once (limp):** a damped joint over `ESTOP_RUNAWAY_FACTOR` 2 × its e-stop
  speed, or still over it `ESTOP_DAMP_SLOW_S` 0.5 s in (a runaway: slipped counts,
  wrong commutation, which damping would feed), silent, faulted, or an ODrive out of
  closed loop; ctl `disable`, `estop_reset`, shutdown. An e-stop while disabled (idle,
  homing: its drives are in closed loop under a current cap) is limp at once, as
  before. `calibrate` / `odrive_calibrate` are refused while it damps; `status` has
  `estop_damping` (joints, seconds left). The torque check's one-motor IDLE and ctl
  `disable` are unchanged (limp).
- **Clients no longer cut it short:** `ZmqEnv.close()` (run_policy, sim2sim) and
  `dodo_startup`'s exit sent `disable` a few ms after the e-stop stopped them, which
  would have ended the damping at once. After an e-stop they leave the motors to the
  service now (it disables them when the damping is over); `tools/dodo_ctl.py
  disable` stays the way to go limp at once.
- **Tests** (`test_estop_damping.py`, the fake fleet): damps then limp (Damiao frames
  kp 0 / kd 1.5, enabled; ODrives closed loop at pos_gain 0; after it all disabled,
  gains restored); limp at once while disabled; a runaway; a joint not slowing down;
  a faulted drive disabled, the others damped; `disable` / `estop_reset` end it; an
  abort during homing is limp at once; a ZmqEnv closing on the e-stop leaves it alone
  (and still disables on a clean end). Mutations caught: no damping, no runaway check,
  no slow-down check, gains not restored, damping during homing, `disable` leaving it,
  ZmqEnv disabling after the e-stop. dodo_startup's branch is untested (sim_service
  has no e-stop).
- Suite: 359 passed, 2 skipped, 1 xfailed.
- **Not yet on the robot.** The kd are the PD stand's, which run stably on these
  drives; whether 3 s and these kd brake a fall well enough is for the robot to show.
  The hips' damping term barely showed in the policy runs' torques (log (e)): their
  share of the braking may be smaller than kd 1.5 says; the hip test will tell.

### 2026-12-09 (e) — `2026-12-08_21-15-36` on the robot: stands; stepping in place e-stops 0.4 s in; the hips' torque lags their PD
- **User:** README step 8 with the retrained policy: the stand run "worked perfectly";
  the stepping run "almost immediately crashed". Recordings `run_1209_stand.npz`
  (26.8 s of 30: ends with the body tipping back ~8°, joints to 4.8 rad/s: a push or
  the gantry? not asked yet), `run_1209_step.npz` (5.4 s).
- **The step run:** standing still 0–5 s (as the stand run: joints ≤ 0.16 rad/s, gyro
  ≤ 0.04 rad/s). At 5.00 s the yaw 0.15 command starts the gait clock; the first 40 ms
  match sim (same targets); from 5.06 s the body rocks side to side, ~6 Hz and growing
  (roll ±5°, roll rate 3.7 rad/s, hip pitch torque −8 → +12 Nm within 60 ms); the
  recording ends at 5.38 s with the left knee at 5.0 rad/s, the left ankle 4.8:
  almost certainly the 5.4 rad/s e-stop (motor_service's terminal has the reason).
  The same run in sim (in-process sim_service, the same recorder): steps at 3.3
  steps/s, joints ≤ 3.1 rad/s.
- **The hips' torque doesn't follow their PD when the target moves** (every robot
  recording, 12-08 and 12-09: run2, run_1208_*, run_1209_*): statically the Damiao hips hold
  exactly kp 150 × error (thR −8.8 mrad → −1.31 Nm, read −1.24); moving, each 20 ms
  sample is ~0.5 × the new PD demand + 0.5 × the previous torque (fit R² 0.96–1.00), and
  the kd term doesn't show (fitted kp ~70, kd ~0). The ODrive knees/ankles follow their
  PD at once (kp ~50, kd ~0.77). Whether the motors act or only report it so, 50 Hz
  can't tell. Their velocity readings match d(pos)/dt.
- **What reproduces it in sim** (scratch `faults/` + `rec1209/tau_lag.py`, the step
  run's schedule; "crash" = still while standing, > 5.4 rad/s 0.8–1 s after stepping
  starts): the IMU 15 ms late, or 68 Hz + 10 ms late; the hips without damping (kd 0);
  the hips' torque 10 ms late. Not: the left knee's bearing drag (friction 0.3/0.7 Nm),
  hip friction 0.5 Nm, knee/ankle compliance 60 Nm/rad, hip backlash 2°, commands 15
  ms late, hip torque 5 ms late, half-stiff hips, a 15 ms first-order lag on the hip
  torque (which gives the robot's fit; ≥ 18 ms makes the sim hips chatter standing,
  unlike the robot). Training randomizes command delay 0–8 ms and PD gains ±20 %:
  no sensor delay, no drive lag. Standing doesn't need the margin; stepping does.
- **Next:** a passive full-rate recording of the hips (`tools/imu_latency.py --save`,
  PD stand, rocked by hand: the raw CAN frames carry the kp/kd/targets the hips receive
  and their replies); retrain with the IMU delay and the hips' lag/damping randomized
  (user's call).

### 2026-12-09 (d) — the left hip pitch's zero moved when the leg was remounted (first read as a slip)
- **User:** in the startup (odrive_calibrate → home → enable → run_policy's ramp to
  `stand`) the left leg's hip pitch doesn't move; the left hip roll does. `damiao_probe`
  finds all four motors.
- **Read-only checks (service stopped):** all four Damiaos alike: MIT mapping (PMAX
  12.5, VMAX 10, TMAX 28), protections, CAN timeout 0, firmware; each DISABLED (0), no
  error latched, 24–27 °C.
- **Recorded** (motor_states, passive) through enable and the ramp: `upper_leg_left`'s
  reading goes +0.524 → +0.824 (`stand`) like the right one's (+0.660 → +0.819), with
  ~1.2 Nm while moving. Holding `stand`, the right hip pitch reads +0.90 Nm, the left
  +0.02 Nm (hip rolls +0.94 / −0.91). First read as the thigh not following its motor.
  **Wrong:** the model needs only 0.13 Nm of gravity at the hip pitch in `stand`, so
  those holding torques are mostly gearbox friction (a PD-held joint settles anywhere in
  its friction band) and mass the model lacks: weak evidence.
- **User:** the joint is intact (moved by hand, the motor follows), but the leg was
  dismounted and remounted for the 12-08 (f) repair: the hip pitch's zero has likely
  moved. joint_calib's zero for it is stale; the stops (sim_lo/sim_hi, joint angles) stay
  valid if the thigh still hits the same, unmoved parts.
- **Re-zero:** `python3 calibrate_joints.py --home --only upper_leg_left` (service
  stopped): the thigh gently to its + stop (foot backward, swung fully back), hold; the
  zero back-solved from sim_hi +2.431 (11-05's frame), "drift vs stored" = how far it
  moved. If that stop could have changed with the remount: the main pass for that joint
  (`--only upper_leg_left`, leg hanging straight, phone on the thigh). Check before and
  after: both thighs hanging limp read the same (`--verify --only upper_leg_left
  upper_leg_right`). A drift of exactly one bolt-hole step = remounted rotated.
- **No policy runs until it's re-zeroed.**
- **`damiao_probe.py` is not read only at exit:** `DaMiaoController.shutdown()` calls
  `disable_all()`, so it disables every Damiao when it ends. Harmless with
  motor_service stopped, as its docstring asks; with the service holding the robot it
  would drop the hips until the next command re-enables them. A read I ran here caught
  the service running, but e-stopped (motors already limp): no effect.

### 2026-12-09 (c) — the left knee's motor bearing drags: its own range tolerance, 0.5 rad
- **User:** the bearing on top of the left knee's motor drags (more resistance; the
  motor still spins). In the ODrive GUI the encoder keeps up with every position
  change. Replacing the bearing is not an option for now: give the left side more play
  before the e-stop.
- **It fits:** at the 1.5 A homing cap the knee pushes 1.06 Nm; the drag takes part of
  that, so its back-swing stalls short (0.24 / 0.26 / 0.39 rad) and once it didn't come
  off its fold. Gravity needs ≤ 0.13 Nm (log (b)).
- **Built:** `fleet_config.HOMING_RANGE_TOL_BY_JOINT = {"lower_leg_left": 0.5}`: how
  much shorter than joint_calib's range a joint's homed stops may come out; the others
  keep `motor_service.HOMING_RANGE_TOL_RAD` 0.15. A short range let through is logged
  as a warning; each joint's results carry `range_tol_rad`; the session's far limit is
  the stall it found (conservative: the band ends 0.1 inside it). Tests: 0.3 short with
  0.5 of its own passes, the stall becoming its limit; 0.6 short e-stops ("at most 0.50
  less allowed"). Mutation (the default for every joint) caught. `dodo_ctl home`'s table
  marks a short range: "(range 0.39 short, allowed: 0.50)". The homing tests' fake
  drives are capped at 20 motor turns/s now: they have no inertia, and when a loaded
  test machine stalled the service loop, a move's setpoint jumped and the 30 turns/s
  chase (7.4 rad/s) tripped the 5.4 rad/s e-stop (1 in ~5 runs with test_dodo_startup).
  Suite: 351 passed, 2 skipped, 1 xfailed (with the training session's uncommitted
  `test_mjlab_policy.py`).
- **The price:** the range check is what catches a false fold stop, and the zero comes
  from the fold. On the left knee, a fold stalled up to 0.5 short by the same drag now
  passes. And log (b)'s hand test (the reading drifting ~1.5 rad against the joint
  while the encoder follows the motor) would mean the transmission slips when the joint
  is back-driven by hand: not explained yet.
- **Before trusting it (user):** `home` twice in a row. The second run's table shows each
  joint's "previous frame" offset, its fold read in the first run's frame: ≤ ~0.02 on
  all four (as on 12-08) = the left knee's fold repeats under power; more = drift, don't
  trust its zero. And the legs hang straight at the end. The stuck fold (log 2026-12-09,
  run 2) can recur: it aborts as "didn't come off its lo stop".
- **On the robot (user):** `home` twice, both through. The second run's table: every
  "previous frame" offset ≤ 0.003 (the folds, and so the zeros, repeat under power);
  feet 3.063 / 3.040 (stored 3.062 / 3.040), right knee 4.879 (4.886). The left knee
  swung back to +1.663 this time: range **4.942**, 0.093 *longer* than stored, near
  the right knee's +1.681. So its back-swing stop lies at least there: the 1.18–1.33
  stalls today were the drag, and joint_calib's +1.570 (12-08 (o)) was probably short
  too. One run is too few to adopt a new value; the tolerance stays until the bearing
  is replaced. User: "This is the way."
- **Not built:** a higher current for the left knee's far approach only, which would keep
  its range check at 0.15. The option if 0.5 isn't enough or the fold doesn't repeat.

### 2026-12-09 (b) — the left knee's motor-side reading doesn't follow its joint; its motor is electrically fine
- **User:** both parallel runs (13:01, 13:04) e-stopped on the left knee's back-swing
  again (+1.306, +1.184 vs +1.570). The left leg lacks part of its cover. The left knee
  has clearly more resistance: limp, it falls slower and less far than the right. No
  cable was in the way; the belts look fine.
- **Runs:** both feet within 0.001 of their stored ranges, both knees' folds exact
  (−3.279 / −3.198); the right knee's back-swing was cut short by the abort both times.
  The left knee's back-swing ranges so far: 4.769, 4.849 (12-08), 4.611, 4.585, 4.463.
- **Not gravity:** the model's lower leg (73 g) and foot (36 g) need ≤ 0.13 Nm at the
  knee anywhere in the back-swing, foot tucked, against the 1.06 Nm push.
- **Hand test** (motors limp after the e-stop, readings in that run's frame, recorded
  passively from motor_states): right knee +1.647 back / −3.138 folded vs its
  motor-pushed +1.688 / −3.198 (by hand ~0.05 short, as always): its frame held. Left
  knee, pushed to the same physical ends twice (user: both knees travel the same; folded
  fully, as homing does): +1.225 / −1.339, then +2.672 / −1.792. Spans of 2.56 and 4.46
  rad where the right knee's is 4.79, and the frame moved ~1.5 rad. No step anywhere
  (≤ 0.02 rad per 10 ms frame): the count drifted during the motion.
- **Phase R/L** (read over CAN, today's calibration): left knee 0.166 Ω / 155.5 µH
  (12-08 backup 0.166 / 155.9), right knee 0.191 / 145.3 (0.191 / 145.9), feet
  0.158 / 153.6 and 0.163 / 145.6. Unchanged: no sign of a shorted phase or winding
  (the ODrive drives phase A against B+C, so a B–C short would show less).
- **So:** the left knee's motor doesn't stay in step with its joint: the transmission
  slips (belt teeth, a pulley on its shaft) or the encoder misses counts (its wiring
  was repaired in November). Homing is right to stop. Its zero can't be trusted, homed
  or not: **no policy runs until this is fixed.** Log 2026-12-09's `far=false`
  workaround is withdrawn: it would only hide it.
- **Next (user):** a mark on the left knee motor's pulley/bell, `python3
  tools/odrive_config.py watch` (motor_service stopped; node 3 = left knee, motor
  turns): fold fully, swing back fully, fold fully, three times. The mark back in place
  at each fold but the count not: the encoder. The mark elsewhere: the transmission
  slips. A full swing is ~20 motor turns; a hand-pushed fold repeats to ~0.3. Also turn
  it slowly vs fast: resistance that grows with speed is electrical braking (a short),
  resistance that doesn't is friction.

### 2026-12-09 — homing both legs at once; why the left knee e-stopped homing twice
- **User:** two `home` runs today e-stopped with nothing visibly wrong on the robot:
  why? And home both legs at once (only a foot before its own knee matters).
- **Why** (motor_service's log, read from the terminal, and dodo_ctl's tables): both
  times homing's own range check, on the **left knee**. A tripped check e-stops (every
  drive limp) before a doubtful zero is kept, so nothing looks broken.
  1. Run 1: the knee's far (back-swing) stop at +1.332 (joint_calib +1.570): range
     4.611 vs 4.849, 0.24 short (> `HOMING_RANGE_TOL_RAD` 0.15). Its ranges so far:
     4.769, 4.849 (12-08 (n), (o)), now 4.611. At 1.06 Nm the back-swing end is no hard
     stop (friction, gravity on the lifted shank, or something soft), as suspected in
     12-08 (o). The fold side, where the zero comes from, read −3.279 as every time.
  2. Run 2 (after `odrive_calibrate`): folded to −3.279 after 4.46 rad (it started
     swung back, ~+1.18, about where run 1 left it), then did **not come off the
     fold**: told 0.1 rad off, the motor moved 0.028 and stopped, pulling with up to
     1.06 Nm. The far approach's stall check then fired on its first ticks (its
     setpoint already 0.07 ahead of the stuck joint): "far stop" at −3.251, "stops
     only 0.03 rad apart". Logged 1.015 s after the fold = back-off 0.5 + stall 0.2 +
     dwell 0.3: no motion at all. Stuck at full fold: binding there (the tucked foot
     against the thigh?), or the knee's old full-fold trouble (11-26 reading shift and
     runaway; 12-01 (b) lost encoder counts suspected). Can't tell from the log.
  - Run 3 (12:42, service restarted, no `odrive_calibrate`): stopped by the user after
    the left foot's first stop.
- **Fixed:** after a move the next step builds on (off each stop; the foot back to
  tucked) the joint must reach its setpoint: within `HOMING_REACH_TOL_RAD` 0.05 rad
  within `HOMING_REACH_S` 1.0 s, else abort "lower_leg_left didn't come off its lo
  stop: still 0.07 rad from its setpoint ...". Run 2 now reads as what it was, not as a
  false far stop. (A drivetrain that gives > 0.05 rad with the link stuck would still
  pass and show as a short range: the range check stays.)
- **Built: both legs at once** (`fleet_config.HOMING_PARALLEL = True`, ctl `home
  parallel=`), in lockstep: both feet (toe-down, toe-up, back to tucked), then both
  knees (fold, back-swing) with both feet held tucked, then both legs park. ~1 min
  instead of ~2; each leg's own sequence is unchanged. `_Homing._plan` (the steps) and
  `_together` (the joints' generators stepped in turn every tick). Any abort still
  e-stops everything, and no leg is parked before the end, so an abort loses both legs
  (one at a time, a right-leg abort kept the parked left leg). `parallel=false`: the
  old order, to watch one joint (e.g. after a repair).
  - status `homing`: `phases` {joint: phase} of the joints moving now; `phase` is that
    as one line, grouped ("foot_left, foot_right: to its far lo stop"); `joint` the
    joints. `dodo_startup.wait_for_homing` prints it (and still reads an older
    service's `joint`/`phase`).
- **Tests** (`test_motor_homing.py`, 13 → 18): the full run checks the lockstep (feet
  start together, knees together once both feet are done, never a foot and a knee at
  once outside the park; the right foot starts 1.5 rad out, so free-running legs would
  show) and both feet tucked while either knee homes; `parallel=false` one at a time,
  the left leg parked before the right foot moves; the false far stop both ways; run 2
  replayed (FakeFleet `od_sticky`: the knee stuck at its fold) → "didn't come off its
  lo stop", not "apart"; `_plan` and the status line. Mutations caught: no reach check
  (gives back the robot's "0.00 rad apart"), free-running legs, never parallel. Suite:
  348 passed, 2 skipped, 2 xfailed (with the training session's uncommitted
  `test_mjlab_policy.py`: 349 passed, 1 xfailed). **Not run on the robot yet.**
- **Next (user, the left knee):**
  1. Look at it and move it by hand against the right one: binding near full fold
     with the foot tucked, and at the end of the back-swing (a cable, the belt, the
     foot touching the thigh).
  2. (Withdrawn in log 2026-12-09 (b); see (c).) Until then `dodo_ctl
     home --arg far=false`: all four zeros from their fold-side
     stops, no back-swing, no range check (so check that the legs hang straight at
     the end), joint_calib's limits. It doesn't help a knee stuck at its fold (that
     aborts, now saying so).
  3. Then the back-swing at a firmer push. `current=2.0` also moves the zero (wind-up
     at the fold); a separate far-stop current would keep the zero's 1.5 A: not built.

### 2026-12-08 (t) — the e-stop termination stopped the walking; resumed without it: `2026-12-08_21-15-36` checkpoint 3000 stands still with the hip-pitch error that trips 16-21-21 (sim)
- **Run `2026-12-08_19-13-15` (log (s)) done 20:57.** Up to iteration 1500 (termination
  not on yet) it trained like log (q) (reward 43–44, episodes ~960 steps). From 1500:
  ~2/3 of the episodes ended at 5.4 rad/s, reward 16–22, episodes 500–660 steps, to the
  end.
- **Its checkpoint 3999** (`eval_dodo.py`, nominal): stands and steps in place but does
  not walk: 0.00 / 0.01 m/s at 0.3 / 0.5, −0.01 at 0.2 sideways, −0.06 at −0.2 back,
  turn 0.17 at 0.6; peaks ≤ 2.5 rad/s. With DR + latency (64 robots, 35 s): no falls,
  1 env-step over 5.4. Not usable for walking.
- **Why:** the end-of-training env replayed (curricula at their last stage, noise,
  pushes; 512 robots, 20 s): with actions sampled as PPO does (action std ~0.4), 534 of
  862 episodes end at the e-stop; with the mean actions (what the robot runs), 5 of
  ~515. Pushes cause none (mean actions with pushes, with and without the DR). The
  termination punished exploration noise; the policy learned to barely move.
- **Its checkpoint 1400** (the last before the termination; `stand`, the wider
  calibration DR): walks nominally (0.27 / 0.40 at 0.3 / 0.5, 0.53 at 0.7, −0.18 back,
  0.09 sideways, turn 0.25), peaks ≤ 4.9 rad/s, no falls; with DR + latency: 58 falls
  in 64 robots × 35 s (its knees/ankles still trained at 7.5 Nm, not the drives'
  4.9/5.5). Not finished.
- **So:** unitree_rl_mjlab `6a0c12f` (branch `dodo`, local, not pushed): no termination;
  the soft penalty above 4.5 rad/s stays (it kept the 16-21-21 policy ≤ 4.5 rad/s);
  README. Resumed from `2026-12-08_19-13-15/model_1400.pt` (the config up to there is
  the same; mjlab restores the curricula's step counter, 33624) for the other 2600
  iterations: run `2026-12-08_21-15-36`, log
  `logs/train_dodo_flat_20261208_211531_from1400.log`, started 21:15, ~66 min.
- **Done 22:29.** Training ends like log (q)'s run (iteration 3999: reward 42.9 vs
  44.8, episodes 956 vs 957 steps); velocity tracking a little looser (error 0.66 vs
  0.52), the price of the wider calibration DR.
- **Checkpoint choice** (training DR ±0.08 / ±4°, latency, start at rest in `stand`,
  the default schedule; scratch `eval_ranges_new.py`, the same 256 robots per seed):
  falls on seeds 7 + 11: 2700: 1 + 4, 2900: 3 + 1, **3000: 0 + 1**, 3800: 5 + 1,
  3999: 11 + 2 (3100–3300 on seed 7: 2–9). Over 5.4 rad/s somewhere in the 35 s: ~10 %
  of the robots for every checkpoint, mostly standing up from rest and stopping from
  stepping (brief: one swing of a rebalancing step). **Exported: checkpoint 3000**
  (ONNX vs torch 7.6e-06) to `policies/dodo_velocity/2026-12-08_21-15-36`.
- **Training sim, nominal:** stands (tilt 2.6°), steps in place 3.3 steps/s, walks
  0.25 / 0.35 at 0.3 / 0.5 (16-21-21: 0.33 / 0.52), 0.11 sideways, −0.16 back, turns
  0.23 at 0.6; no falls; joints ≤ 4.1 rad/s. With the training DR + latency (64
  robots, the default random start): no falls, 7 robots over 5.4 rad/s; 16-21-21 under
  the same wide DR (its own code, `f1d95f4`, ranges widened): 18 falls (11 standing),
  34 robots; under its own narrow DR: no falls, 6 robots.
- **Through the stack** (`tools/sim2sim.py --pose stand`, private ports, full gait
  schedule): no falls, nothing trips, 0 overruns; 0.25 / 0.35, sideways 0.11, back
  −0.16, turn 0.23; joints ≤ 3.9 rad/s, hip torque ≤ 5.9 Nm (knees at their 4.9 Nm
  limit when stepping, as before). Standing: tilt 2.4°. README step 8's stepping run
  (`0:0,0,0; 5:0,0,0.15; 25:0,0,0`, rehearsed): OK, 3.4 steps/s, joints ≤ 3.1 rad/s,
  but it drifts left ~0.07 m/s while stepping in place (~1.4 m in 20 s; noted there).
- **The log (r) fault cases** (`faulty_sim_service`, `--pose stand`, 0.5 s takeover):
  standing 10 s, all 12 that reach the policy OK and nearly motionless (joints ≤ 0.15
  rad/s, tilt ≤ 5.8°): hip pitch −0.05 (16-21-21: onto its toes, tilt 15–17°, a catch
  step at 5.0–5.4 rad/s: the robot's e-stop; the sim has none, so it recovers there; re-run
  12-09: 5.05), ±0.05, −0.08, knees −0.05,
  ankles +0.05, COM ±2 cm, toes 2 cm shorter, IMU ±3.3°, the bundle. The heavy bundle
  (backlash 4°, compliance K 50, ...) falls in the PD hold before the policy, as with
  every policy. Full gait schedule 35 s, 7 cases (nominal, hip pitch ±0.05 / −0.08,
  COM +2 cm, IMU +3.3°, the bundle): all OK, joints ≤ 4.2 rad/s. Run 19-13-15's
  checkpoint 3999 (stands, doesn't walk) passes the same standing cases.
- Tests: 344 passed, 2 skipped, 1 xfailed with it as the latest run (the `home`
  xfail no longer applies: its default pose is `stand`). README step 8 runs it;
  policies/README row; status row. The export is uncommitted.
- **Next (user):** Bring-up step 8 with it (same start: homing, `--pose stand`, 0.5 s
  takeover; a new `--record` name each run). unitree_rl_mjlab `bab0d6a`, `6a0c12f`
  are local, not pushed.

### 2026-12-08 (s) — `Dodo-Flat` retrained around `stand`, wider calibration DR, the e-stop as a termination: done, see log (t)
- **User:** do a thorough diagnosis; retrain if something in the policies is the cause.
  The cause is in them (log (r)), so: unitree_rl_mjlab `bab0d6a` (branch `dodo`, local,
  not pushed): default pose `stand` (scene.xml key: action offset, observation
  reference, spawn), encoder bias ±0.08 rad (was ±0.03), IMU tilt ±4° (was ±2°), and a
  `joint_speed_estop` termination at 5.4 rad/s (from iteration 1500, not in an
  episode's first 0.5 s; −200 like any termination). Everything else as log (j).
  Checked first (256 envs): spawn in `stand`, zero actions hold it with no DR (0 falls,
  0 e-stop terminations, z 0.358); with DR the PD alone falls often (it doesn't balance).
- Started 19:13: run `2026-12-08_19-13-15`, log `logs/train_dodo_flat_20261208_191310.log`,
  ~1.5 s/it, ~1 h 50 min. Then export, the checks of log (q), and the sim cases of log
  (r) that broke the 12-08 policy.
- Here, ready for it: `test_mjlab_policy` takes a `stand` default pose (the keyframe the
  contract's default pose matches; `stand` required for runs from 2026-12-08_19 on; the
  `home`-unholdable xfail only for a `home` default; the blend test starts from the
  other keyframe).

### 2026-12-08 (r) — both robot runs of the 12-08 policy fell within ~1 s: diagnosis
- **User:** after homing, `run_policy --pose stand` (log (q)): both runs fell "really
  quickly"; recordings `run_1208_stand.npz` (0.96 s), `run_1208_step.npz` (1.14 s; falls
  before its step-in-place segment). `run2.npz` is NOT log (e)'s 25.6 s recording any
  more: the third run (log (f), 12-07 policy, by-eye zeros) re-used the name; 1.24 s.
- **All three falls are the same:** handed over in `stand` (joints within 0.02 rad of
  the keyframe, body level, observation ages ≤ 2 ms), the policy immediately drives a
  large posture change (thighs −0.3 rad, knees +0.3 rad), pitching the body forward to
  11–14° within ~0.6 s; at its end the forward pitch is stopped abruptly and reverses,
  roll/yaw rates spike (±1–2 rad/s), the knees diverge (one at its 5 Nm limit), the
  robot falls; the recordings end in the over-speed e-stop (motor_service only logs to
  its terminal; ZmqEnv raises on it).
- **Sim (same policy, same start, same recorder):** the first 0.5 s match the robot
  within 0.02 rad and nearly identical actions — the transition is the policy's own
  answer to `stand`, which it never met in training (trained around `home`, ±0.03 rad).
  In sim it decelerates smoothly at ~12° and stands. On the robot the body also yaws
  (+0.25 rad/s) during it (the feet pivot) and from IMU pitch + leg angles the feet
  were 4–8° toe-down at 0.6 s (sim: 2–4°): the robot rocked onto its toes.
- **What makes the sim fall like the robot** (sim2sim --pose stand, 10 s, private ports;
  faulty_sim_service): of 22 single differences only a 0.05 rad hip-pitch zero error
  fails — tip, jolt, a catch step at 5.43 rad/s: the e-stop on the robot; the COM 2 cm
  forward or the feet 2 cm shorter at the toe nearly (joint activity ×2.4, tilt 15–16°).
  Friction (floor 0.3, hips 1 Nm, knees/ankles 0.3 Nm), backlash ≤ 4°, compliance
  K ≥ 50, IMU +3°, knee/ankle zeros ±0.05: survived. A slower takeover (2 s) is no fix
  (rescues one case, breaks two). The 12-07 policy (stance ~8° instead of ~10°)
  survives all of those in sim but fell on the robot too.
- **Calibration** (static, t = 0, flat feet: IMU pitch vs −(thigh + knee + ankle)):
  homed zeros −0.8…+0.8°, by-eye zeros of the 3rd run +3.4…+4.3°. Either the by-eye
  zeros were ~4° off, or the IMU reads ~3.3° nose-down (phone checks) and the homed
  knee/ankle zeros are ~−0.05 rad off in sum: unresolved; the hips (Damiao) are still
  by eye. Either way ~0.05 rad — what breaks the policy in sim.
- **Cause, in the policies:** a `home`-trained policy started from `stand` (out of
  distribution) makes a fast, large posture change that is marginal even in sim; the
  robot's ~0.05 rad / few-degree / few-cm model errors tip it onto its toes; its catch
  step goes over motor_service's 5.4 rad/s e-stop, which training only penalized
  softly (above 4.5); and the DR (encoder bias ±0.03, IMU ±2°) is narrower than the
  calibration's uncertainty. → retrain, log (s). Hardware side unchanged.

### 2026-12-08 (q) — the retrain of log (j) is done: `2026-12-08_16-21-21` walks in sim, stands with symmetric hips
- **Done 18:08 (1 h 46 min), checkpoint 3999** exported to `policies/dodo_velocity/2026-12-08_16-21-21`
  (ONNX = actor; contract `joint_armature` 0.028 at the hips, dodo_assets `814c0b4`).
  Training ends as the 12-07 run did (last 200 iterations: mean reward 46.6 vs 46.7,
  episode 970 vs 977 steps, linear/angular tracking reward 0.46/0.75 vs 0.48/0.76).
- **Training sim** (`eval_dodo.py`, nominal; both policies on today's model): stands
  (~11° forward), steps in place 3.3 steps/s, walks 0.33 / 0.52 at 0.3 / 0.5, 0.11
  sideways (12-07: 0.15), −0.19 back, turns 0.22 at 0.6 (~1/3, as before); no falls;
  joint peaks ≤ 4.5 rad/s (a hip roll, stepping in place; 12-07 ≤ 5.0, at its start).
- **Through the stack** (`tools/sim2sim.py --pose stand`, floor, full schedule, private
  ports, the measured-hip scene; the 12-07 policy on the same scene in brackets): no
  falls, nothing trips; 0.30 / 0.47 (0.31 / 0.50), sideways 0.10 (0.15), back −0.15
  (−0.21), turn 0.23 (0.22); peak joint speed 3.8 (3.5) rad/s, hip torque ≤ 9.2 (7.1)
  Nm; mean joint speed walking 0.55 (0.41) rad/s: its hips work more (0.55–0.64 vs
  0.33–0.48). Standing 15 s: still (mean |vel| 0.016, both), max tilt 12.7° (9.2°).
- **Stance** (last 5 s of 15 s standing, sim): hip roll +0.19 / −0.20 (symmetric, legs
  splayed ~11°; inside the homed stops minus 0.1 rad), hip pitch 0.52 / 0.51, knees
  −1.00 / −1.16 and ankles 0.30 / 0.48 (uneven by 0.17), body pitch 9.7°, roll 1.5°. The
  12-07 policy: hip roll +0.03 / −0.17 (lopsided, cf. the robot's left tilt in log (e)),
  hip pitch 0.63 / 0.48, pitch 7.6°.
- Tests: 343 passed with it as the latest run (its model matches the scene exactly, no
  allowance; the start from `stand` and the sim2sim checks pass). README Bring-up step 8
  runs it now; policies/README row; status row. The export is uncommitted.
- **Next (user):** on the robot, Bring-up step 8 with this policy (after homing; same
  start: `--pose stand`, 0.5 s takeover; `--record`). Open: the uneven knees/ankles, the
  ~10° forward pitch.

### 2026-12-08 (p) — homing committed on `main` (user)
- **User:** tested the full procedure (`odrive_calibrate` → `home` → stand): much better
  than the by-eye `straight`. Commit.
- Two commits on `main`, not pushed: first the hip armature/damping test allowance
  that was still uncommitted from log (h)–(j) (`958ec8f`), then the homing, log (k)–(o)
  (`home`, `--set-stop`, the homed stops in joint_calib.py, `HOMING_SETS_ZERO`, tests,
  docs).
- Left out: `run2.npz` (the recording of log (e), data), and
  `policies/dodo_velocity/2026-12-08_16-21-21/` (the export of log (j)'s retrain, which
  appeared meanwhile: not part of this work).

### 2026-12-08 (o) — third run (careful `straight`): the stops adopted; `home` sets the zeros, no `straight` any more
- **User:** option A: one more measure-mode run after a very careful `straight`.

  | joint | stops, run 2 | stops, run 3 (careful) | Δ | range 2 → 3 |
  |---|---|---|---|---|
  | foot_left | hi +1.762, lo −1.299 | +1.763, −1.299 | ≤ 0.001 | 3.060 → 3.061 |
  | foot_right | hi +1.741, lo −1.298 | +1.742, −1.298 | ≤ 0.001 | 3.039 → 3.040 |
  | lower_leg_right | lo −3.228, hi +1.657 | −3.198, +1.688 | +0.030 both | 4.886 → 4.886 |
  | lower_leg_left | lo −3.279, hi +1.489 | −3.279, **+1.570** | 0, **+0.081** | 4.769 → **4.849** |

- **Read:**
  - The ankles repeat to 0.001 at both stops.
  - The right knee moved by 0.030 at both ends with an identical range: the careful
    `straight` re-framing it, not the stops moving.
  - The left knee's fold (the homing stop, its zero) is −3.290 / −3.279 / −3.279 over
    three runs. Its swung-back stop moved 0.081 within one frame: not a hard stop at
    1.06 Nm. The left knee is the stiff one, and at the end of its back-swing it lifts
    the shank against gravity: a friction stall, or something soft (a cable, the foot).
    It doesn't touch the zero; it only loosens the range check on that knee.
- **Adopted** (user's option A; run 3 = the careful frame; the frames chain, since
  the park leaves the legs at the last frame's zero, so a mean of runs 2-3 would only
  dilute the careful correction): `calibrate_joints.py --set-stop` × 8 →
  `joint_calib.py` knees L [−3.279, +1.570], R [−3.198, +1.688]; ankles L [−1.299,
  +1.763], R [−1.298, +1.742]. The bands now: knees L [−3.179, +1.470], R [−3.098,
  +1.588]; ankles L [−1.199, +1.663], R [−1.198, +1.642]. The fold sides widened (the
  old stops were short); the knees' swung-back sides narrowed (the old ones lay past
  the real stops, log (n)).
- **Fixed in `--set-stop`:** raw_lo/raw_hi are the two raw readings SORTED (as
  `--limits`/`--home` write them); it wrote them per side, swapped for sign −1
  (foot_left). Rewritten; the test now covers a sign −1 joint. (Informational fields:
  motor_service and real2sim never read them.)
- **`fleet_config.HOMING_SETS_ZERO = True`**: `home` now sets the zeros from the
  stops; `zero=false` stays for re-measuring.
- Tolerances, against the now-measured ranges: `HOMING_TRAVEL_MARGIN_RAD` 0.8 → 0.3.
  `HOMING_RANGE_TOL_RAD` 0.3 → 0.15, not 0.1: the left knee's back-swing spread (0.08)
  must not trip it. Tighten to ~0.05 once that repeats.
- **The session flow from now on** (README *Bring-up* step 4): gantry, legs free,
  `odrive_calibrate` → `home` (~2 min; the legs end straight: check) → `enable` /
  `dodo_startup` / `run_policy`. `calibrate --pose straight` only as the fallback, or
  to re-measure after a repair.
- **Open:** what stops the left knee's back-swing early (look at it during the swing;
  a measure run at `current=2.0` would show friction: the stop moves with the push).
  Policy runs since 12-08 (b) used by-eye zeros; the frame is now fixed. The gait
  policy's restlessness was partly blamed on that.
- Tests: the measure-mode test now asks `zero=false` and checks the refusal with
  HOMING_SETS_ZERO patched False. Full suite with the new stops: 343 passed, 2 skipped,
  2 xfailed. Nothing committed.

### 2026-12-08 (n) — homing with both stops on the robot: repeatable to 0.01 rad; the ranges measured
- **User:** `motor_service` restarted (log (m)'s code), `calibrate --pose straight`,
  `home` (measure mode, far stops): ran through, no aborts. Angles in this session's
  `straight` frame (run 1 = log (l)):

  | joint | homing stop (run 1) | stored | far stop | stored | range | stored | by hand (12-01 (d)) |
  |---|---|---|---|---|---|---|---|
  | foot_left | hi +1.762 (+1.774) | +1.601 | lo −1.299 | −1.335 | 3.060 | 2.936 | 2.926 |
  | lower_leg_left | lo −3.279 (−3.290) | −2.781 | hi +1.489 | +1.705 | 4.769 | 4.486 | 4.747 (unreliable) |
  | foot_right | hi +1.741 (+1.740) | +1.601 | lo −1.298 | −1.326 | 3.039 | 2.927 | 2.931 |
  | lower_leg_right | lo −3.228 (−3.218) | −2.955 | hi +1.657 | +1.735 | 4.886 | 4.690 | 4.772 |

  Every homing stop pushed at exactly the cap (1.18 / 1.06 Nm).
- **Repeatable:** the homing stops agree with run 1 to ≤ 0.012 rad, all four. No
  shift on the left knee over two full folds and a back-swing (11-26's 0.29 would
  show). Unknown: whether the legs were re-posed by eye for this `straight`. If not,
  both runs share one frame: the homing's repeatability alone, not the by-eye spread.
- **The ranges** (frame-free, the firmest numbers so far): motor-pushed, they are
  0.11–0.13 rad longer than the hand-pushed ones (ankles, right knee). That is play
  and wind-up in the drivetrain, ~0.06 rad (~3.5°) per end: pushing, the motor
  turns past the link; a hand on the link leaves the motor behind. Homing always
  pushes the same way at the same current, so its readings are consistent; the motor
  encoder vs the link is ~±0.03 rad with the load direction (12-08 (c)/(d)'s
  suspicion).
- **The knees' swung-back stops lie INSIDE joint_calib's** (left +1.489 vs +1.705,
  right +1.657 vs +1.735). With `straight` + the stored stops, the left knee's band
  edge (+1.605) was past its real stop: commands there would push into it at full
  gains, and the over-travel check couldn't fire. Nothing commands a knee near +1.5
  (stand/gait ≤ −0.4), so no harm; homing's session limits are right every run.
- **The left knee's range is 0.12 shorter than the right's**, mostly the back-swing
  (+1.489 vs +1.657). It held firm (no creep at 1.06 Nm). Look at what stops it: the
  designed stop, or a cable / the foot.
- **Next (user's call):** (a) one more run with `straight` posed from scratch (phone
  on the sole, straight-edge along thigh + shank): within ~0.03 of these → adopt the
  mean; or (b) adopt run 2 now: `--set-stop` × 8, `HOMING_SETS_ZERO = True`,
  `HOMING_RANGE_TOL_RAD` 0.3 → 0.1 and `HOMING_TRAVEL_MARGIN_RAD` 0.8 → 0.3
  (joint_calib's ranges then measured). Either way, no `straight` after that. No code
  changed in this entry.

### 2026-12-08 (m) — homing also finds each joint's other stop; both are the session's limits
- **User:** add the other stops too. And the final version needs no `straight`
  calibration first, right (the point of homing)? **Yes.** The final flow is
  `odrive_calibrate` → `home` → `enable` (§3). Homing finds a stop's encoder position
  very precisely, but not its angle in the URDF frame; that angle needs the URDF zero
  pose ONCE. That is the measuring phase (`zero=false` after a careful `straight`, a
  few sessions, the means adopted with `--set-stop`, then `HOMING_SETS_ZERO = True`).
  Redo it only after something moves a stop or a transmission (repair, reprint, belt).
- **Built** (`motor_service._Homing`; ctl `home far=`, default
  `fleet_config.HOMING_FAR_STOPS = True`):
  - Per leg: foot to toe-down, foot to toe-up, foot back to tucked (≤ 1 rad/s) and
    held; knee folded, knee swung back; the leg to `straight`, limp. Both approaches
    use the same `_to_stop` (leading setpoint, stall, 0.3 s push, creep check).
  - The range between the two stops is checked against joint_calib.py's. Shorter by
    > `HOMING_RANGE_TOL_RAD` (0.3) = a false stop (friction, a cable, a foot in the
    way): e-stop. Longer than the range + `HOMING_TRAVEL_MARGIN_RAD` = no stop:
    e-stop. That margin went 0.3 → 0.8 because the stored knee ranges may be ~0.5
    short (log (l)), and a full sweep must not trip on that. Tighten both once the
    stops are adopted.
  - **Per-run limits:** at the park, each joint's two stops become its session limits
    (`_JointAdapter.set_stops`): the band and the over-travel check sit
    STOP_MARGIN_RAD inside the stops found this run. status `stops_rad`, `stops_from`
    ("homing" | "joint_calib"). With `far=false` in zero mode they stay the file's (the
    homing stop reads its stored angle by definition). `calibrate` and
    `odrive_calibrate` give the file's back (a new frame).
  - Results per joint: `stop_rad` / `far_rad` (in the frame the joint ends in:
    measure mode = the session's `straight` frame, the values to adopt), their stored
    values, `range_rad`, `limits_rad`. `dodo_startup.homing_table` shows both stops.
  - Time on the robot: ~2 min (far approaches at 0.3 rad/s: foot ~2.9 rad, knee
    ~4.9 rad).
- **Tests** (`test_motor_homing.py`, 13): the full run checks each far stop in the
  true frame, the range, and the session stops and band in status. Also: measure
  mode's far stops in the kept frame, a false far stop (1 rad short: e-stop "apart",
  the parked left leg kept), `far=false` (file limits), `far` refusal, and `calibrate`
  restoring the file's stops. Mutations caught: no range check; no session limits
  at the park. Suite: 343 passed, 2 skipped, 2 xfailed. Nothing committed.
- **Not on the robot yet.** Next run: the same `home` (measure mode, now with far
  stops). Watch the knees swing back (gantry, room behind the legs). The table then has
  each joint's two stops in the session's `straight` frame: adopt both from the
  sessions' means.

### 2026-12-08 (l) — first homing run on the robot (measure mode): all four stops found, the current cap works
- **User:** `motor_service` restarted with log (k)'s code, `odrive_calibrate`,
  `calibrate --pose straight` (by eye), `tools/dodo_ctl.py home`: ran through, no
  aborts. The user suspects the old left-knee slip and the limit e-stops had other
  causes (not sure).

  | joint | stop | joint_calib | today's `straight` frame | off | travel | push / cap Nm |
  |---|---|---|---|---|---|---|
  | foot_left | hi | +1.601 | +1.774 | +0.172 | 1.77 | 1.18 / 1.18 |
  | lower_leg_left | lo | −2.781 | −3.290 | −0.509 | 3.29 | 1.05 / 1.06 |
  | foot_right | hi | +1.601 | +1.740 | +0.138 | 1.74 | 1.18 / 1.18 |
  | lower_leg_right | lo | −2.955 | −3.218 | −0.263 | 3.22 | 1.06 / 1.06 |

- **The cap works on fw 0.6:** every push read exactly the cap (1.5 A × 0.02757 × N),
  where the PD asked ≥ 2.5 Nm. So Set_Limits caps the current, and Get_Torques is in
  motor-side Nm (`ODRIVE_TORQUE_IS_MOTOR_SIDE` right; joint-side would read ~N× off).
  No joint crept at its stop (≤ 0.01 rad while pushed at ~1.1 Nm): no slip at that force.
- **The left knee's full fold:** folded under power to −3.29 and unfolded to
  `straight` in closed loop without a runaway or wrong-way motion. So no sign of
  lost encoder counts / bad commutation at full fold (12-01 (b)). That was at the
  1.5 A cap, so not a test of the full-current runaway of 11-26.
- **The stored stops are short on the fold side, all four, by 0.14–0.51 rad.** That
  alone explains 11-26 (e)'s over-travel e-stop: a hand fold past "stop − 0.1" trips
  it. It is conservative for the command bands (they end well before the real stops).
  The knees' offsets: R −0.263 (expected ~0.1–0.2 from 12-01 (d)); L −0.509
  (expected ~0.38, 11-26).
- **One session can't be adopted yet.** Every value carries today's by-eye `straight`
  error (0.04–0.2 rad between sessions). All four are also 0.07–0.13 rad deeper than
  11-26's hand-pressed `sit` plateaus in that day's frame (knees −3.16/−3.15, ankles
  +1.64…1.67). Either today's `straight` differs from that day's, or the motor's push
  takes up the transmission's play/compliance (~2° play suspected, 12-08 (c)/(d)),
  which a hand push loads the other way. Either way, the motor-pushed values are the
  ones to store: homing reads its stops that way.
- Left/right agree to 0.07 (knees) and 0.03 (ankles): plausible by-eye noise on
  mirror-image joints.
- **Next (user):**
  1. Same session, `home` again: every `prev frame` should repeat to ~0.01 rad
     (repeatability; no slip or lost counts from the first fold).
  2. Two or three more sessions, each with a careful `straight` (phone inclinometer
     on thigh / shank / sole if possible); adopt each joint's mean with
     `calibrate_joints.py --set-stop` (service stopped), then `HOMING_SETS_ZERO =
     True`. The policy needs the zeros to ≲ 0.05 rad.
  3. Then the far stops (knee hi, ankle lo, Nov 5's frame) may sit off by the same
     frame error. A homing range check (touch both stops; far = fold + range) would
     fix them from one run: not built.
- No code changed in this entry.

### 2026-12-08 (k) — homing the knees/ankles against their stops, current-capped: implemented; tested on fake drives, NOT yet on the robot
- **User:** replace the by-eye `straight` with stepper-style homing. After
  `odrive_calibrate`, drive each knee and ankle into its stop, detect the stop by
  current, and take the zero from it; then the stand pose and the policy. Feet first: a
  tucked foot lets the knee fold 0.1 rad deeper (log 12-01 (d)). Per run, use the found
  stop minus a tolerance as the limit. **This reverses §3 "No powered homing, ever"**
  (the user's own 2026-07-06 decision). Its reason, overloading the printed parts and
  belts, is what the current cap addresses.
- **Findings (code + log review):**
  - The fold-side stops (knee lo, ankle hi = `sit`) repeat to ~0.003 rad at the knees,
    with a light or a firm push (log 11-26 (e)). The zero-free ranges repeat to ~0.013
    rad (12-01 (d)). Stall homing can work with stops like these.
  - The drive itself can cap the push: CAN Simple Set_Limits (0x0F: vel_limit turns/s,
    current_limit A, RAM only; check on fw 0.6 that it sets motor current_soft_max).
    1.5 A ≈ 1.06 Nm at a knee and 1.18 Nm at an ankle. For comparison, each knee holds
    1.2–1.4 Nm in the stand, and the push test held > 4 Nm. Get_Torques streams every
    10 ms on all four drives; Iq doesn't stream on the right knee. (Velocity mode was
    the first idea. Position mode with a leading setpoint was built instead: no
    integrator wind-up, and the gains motor_service already sets. Lowering the drive's
    vel_limit would starve the cascade: at the stall its torque is ≤ vel_gain ×
    vel_limit, so it is left at 100.)
  - **The accuracy then rests on each stop's angle in the URDF frame** (joint_calib
    sim_lo/sim_hi). Those come from by-eye poses: Nov 5 and Nov 26 differ by up to 0.38
    rad at the left knee's fold. Homing makes the zero repeatable, but an error in that
    number becomes the same bias in every session. Measure each homing stop once against
    a careful zero pose (inclinometer or jig).
  - "Limits per run": the homed stop is the reference, so its band edge follows it
    automatically (stop ± STOP_MARGIN). The other stop is only re-measured if homing
    touches both. Touching both also checks the range against joint_calib's: a false
    stall (friction, a cable, a slipped transmission) shows up as a short range.
  - **Risk: the left knee at full fold.** Both starts from `sit` e-stopped on it. The
    second ran away at full current 0.4 s after enable; the leading hypothesis is lost
    encoder counts at full fold breaking the commutation (12-01 (b)). Its transmission
    also slipped under hand handling (11-26 (e)), and neither is known to be fixed.
    The low current cap makes a runaway during homing weak, and a direction and speed
    check can abort it. But the unfold to `stand` afterwards runs at full current.
- **Implemented** (user: continue; the open choices took the defaults proposed above,
  each a one-line change in `fleet_config`):
  - `odrive_can_joint`: `set_limits` (Set_Limits 0x0F) and `restore_limits` (to
    `OD_JOINTS`' new `current_limit` 10 A and `vel_limit` 100, the drives' saved ones).
  - `fleet_config`:
    - `HOMING_STOPS`: foot_left hi, lower_leg_left lo, foot_right hi,
      lower_leg_right lo, in that order (= `sit`'s stops).
    - `HOMING_AFTER`: a knee needs its foot homed first and held.
    - `HOMING_CURRENT_A` 1.5, `HOMING_SPEED_RAD_S` 0.3, `HOMING_PARK_POSE` `straight`.
    - `HOMING_SETS_ZERO` False (below), `ODRIVE_TORQUE_CONSTANT`.
  - `motor_service` ctl `home` (`_Homing`, a generator stepped by the 200 Hz loop),
    while disabled, one joint at a time:
    1. Set_Limits cap, full PD gains, setpoint preset where the joint is, closed loop
       (refused NOT_CALIBRATED → "odrive_calibrate first").
    2. The setpoint leads at 0.3 rad/s, never > 0.1 rad ahead. Stall = ≥ 0.05 ahead
       and |v| ≤ 0.05 for 0.2 s.
    3. 0.3 s of the push: its mean reading is the stop, which must not creep
       (≤ 0.01 rad).
    4. zero=true: the stop reads joint_calib's angle. zero=false: the frame stays,
       and the stop is reported in it.
    5. Back off 0.1 rad and hold. After a leg's knee, the leg goes to `straight`
       (≤ 1 rad/s), IDLE, limits back; only then do its joints count as calibrated.
    - E-stop (all limp, limits back, an unparked leg uncalibrated) on: moving
      ≥ 0.1 rad the wrong way, no stop within range + 0.3 rad, creeping at the stop,
      > 2 rad/s, a drive fault or leaving closed loop, or a timeout.
    - `disable` cancels it without an e-stop. `enable` / `calibrate` /
      `odrive_calibrate` are refused while it runs. `enable` and shutdown always set
      the saved limits back (a homing cut short can't leave a weak drive behind).
    - `status` `homing` shows the phase and, per joint: stop, travel, push vs cap, and
      the stop in the joint's previous frame (`prev_frame_rad`, `prev_frame_off_rad`).
  - **`HOMING_SETS_ZERO = False`**: `home` only measures (zero=false, after
    `calibrate pose=straight`). joint_calib's knee folds are 11-05's with the foot
    untucked (−2.955 R, −2.781 L). The tucked fold is ~0.08 deeper (R, 12-01 (d))
    and maybe 0.38 (L, 11-26); a zero taken from them would be off by that much.
  - `calibrate_joints.py --set-stop JOINT lo|hi RAD` writes one measured stop (raw
    stop recomputed, the rest kept). `dodo_ctl home` follows the run and prints the
    table. `dodo_startup --home` homes in its startup (zeros, or after the
    `straight` calibration while measuring). sim_service answers `home` like
    `calibrate`.
  - Tests: `test_motor_homing.py` (11), the real service on the virtual bus against
    FakeFleet with a new opt-in motion model (setpoint tracking, hard stops,
    current-capped torque, Set_Limits recorded). It covers: order, the foot held
    tucked while its knee homes, each zero = the true one, the park, cap-before-move
    and restore, measure mode, each abort, disable, the refusals, `enable`'s limit
    restore, `--set-stop`, the config. Mutation check: dropping the sign from the push
    direction fails the run test. Suite: 341 passed, 2 skipped, 2 xfailed. Nothing
    committed.
- **Next (user, at the robot; gantry, legs free):**
  1. `motor_service` restarted with this code, `odrive_calibrate`, a careful
     `calibrate --pose straight` (jig/inclinometer if possible), then
     `tools/dodo_ctl.py home`. Watch the first joint closely; `dodo_ctl disable` stops
     it. Expect each stop's push ≈ its cap (1.06 / 1.18 Nm): that also checks that
     Set_Limits really caps the current on fw 0.6, never verified.
  2. Repeat over a few sessions. When a joint's `prev_frame_rad` agrees, adopt the
     mean with `--set-stop`, then `HOMING_SETS_ZERO = True`.
  3. Watch the left knee at full fold (the runaway of 11-26, the slip). The homing's
     checks catch a weak runaway or a slip; if they trip there, the far stops
     (`HOMING_STOPS` knee "hi", ankle "lo") avoid that fold.
- **Not done:** a range check touching both stops (would re-measure the far stop each
  run and catch a false stall); nothing run on the robot.

### 2026-12-08 (j) — `Dodo-Flat` retrain with the measured hips: started (results: log (q))
- **User:** start the retrain. Only the hips' values change against the 12-07 run:
  armature 0.028 / damping 0.22 (dodo_assets `814c0b4`) and the narrower DR of log (i).
  Same everything else: unitree_rl_mjlab branch `dodo` (`f1d95f4`), 2048 envs, 4000
  iterations, seed 42, default pose `home`. Not in it (still open, user's call): the
  stance (`stand`), wider encoder bias / IMU tilt, observation delay, a speed cap.
- Started 2026-12-08 16:21 (`python scripts/train.py Dodo-Flat --env.scene.num-envs=2048
  --agent.max-iterations=4000`, detached): run `logs/rsl_rl/dodo_velocity/2026-12-08_16-21-21`,
  log `logs/train_dodo_flat_20261208_162116.log`, ~1.6 s/it, ~1 h 50 min.
- **Then:** `scripts/export_dodo.py` into `policies/dodo_velocity/`, `eval_dodo.py`,
  `tools/sim2sim.py --pose stand` (floor; the full schedule), the test suite (a run from
  2026-12-08 must match the scene exactly: no allowance), README/policies README.

### 2026-12-08 (i) — the hips' measured damping in the model, narrower DR, unitree_rl_mjlab on the user's fork
- **User:** use the motors' damping, the value closest to the current one; shrink the
  randomization now that the values are surer; commit the mjlab work to the user's fork
  (github.com/victor-hucklenbroich/unitree_rl_mjlab).
- **Damping:** the hips' joint damping is 0.22 Nm·s/rad, the lowest of the four motors'
  Damp × 40² (0.22–0.30; the model had the export's 0.01). In dodo_assets' URDF and MJCF
  (both: the URDF has a damping field), `hip`/`upper_leg` only; the knees and ankles keep
  0.01. `check_models.py` OK; PD stand unchanged (`stand` holds, also a 5 N push; `home`
  and `straight` fall). dodo_assets `814c0b4`, pushed to `measured-mass-com` (PR #2).
- **DR per motor group** (unitree_rl_mjlab `env_cfgs.py`; before: damping 0.005–0.05 and
  armature ×0.5–2 on every joint): hip damping ×0.8–1.4 (0.18–0.31, the motors'
  0.22–0.30); knee/ankle damping 0.005–0.05 (not measured, unchanged); hip armature
  ×0.9–1.1 (0.025–0.031, measured 0.027–0.028 plus the gearbox); knee/ankle armature
  ×0.6–1.6 (0.003–0.008, the MN4004 estimate plus pulleys). Checked on the GPU (512 envs):
  those ranges, no NaN. `eval_dodo.py`'s DR list follows the new event names. `Dodo-Stand`
  unchanged (S26: no joint damping, armature 0.01).
- **unitree_rl_mjlab committed** (user): branch `dodo`, `f1d95f4`, pushed to the fork. It
  is based on `1425b15` (mjlab 1.2.0), what the 12-07 policies were trained with. The
  fork's `main` is 10 upstream commits ahead (mjlab 1.6.0, changes in the shared `mdp`
  files): merging needs conflict resolution and an mjlab upgrade (not done).
- Here: `test_mjlab_policy`'s allowance for pre-2026-12-08 policies now covers the hips'
  damping too (0.01 → 0.22); `sim_service.py` docstring, README. Uncommitted.
- **Next (user's call):** retrain `Dodo-Flat` with the measured hips.

### 2026-12-08 (h) — the armature is a placeholder; `damiao_probe.py --params` reads the hips' own rotor inertia
- **User:** what is the armature based on? Shafeef suggested the real motors' values
  from their datasheets, reflected through the gearing as mjlab's G1 does
  (`g1_constants.py`: rotor inertia × gear ratio², per gearbox stage).
- **Found: not done yet.** Every joint has 0.005 kg·m², the placeholder dodo_assets'
  `mjcf/scene.xml` came with (2026-11-03, "of the order of a Unitree Go1 hip motor",
  mjlab's Go1: 0.004; its comment and README say to replace it with rotor inertia ×
  gear ratio²). unitree_rl_mjlab copies it (`dodo_constants.ARMATURE`) and `Dodo-Flat`
  randomizes it ×0.5–2 (0.0025–0.01). The stand port keeps Isaac Lab's 0.01.
- **Hips (DM-J4340P, 40:1):** the manual's key parameters have no rotor inertia, but its
  register list has `Inertia` (12) and `Gr` (20), read only. mjlab's YAM arm uses
  0.032 kg·m² for the DM-4340 (no source given; its DM-4310, 0.0018 at 10:1, implies the
  same ~2e-5 kg·m² rotor): 6× the placeholder, above the training range.
- **Knees/ankles (MN4004 KV300, ×25.6/×28.5):** T-Motor publishes no rotor inertia (52 g,
  Ø44.35 mm). Estimate, a 15–20 g rotor at ~21 mm: 5–9e-6 kg·m² → ~0.003–0.006 (knee),
  ~0.004–0.007 (ankle), plus the transmission: the placeholder is about right there.
- Heavier hips were never tried in sim (the 12-08 (b) fault runs tripled only the knee
  and ankle armature: no effect while standing).
- **Added:** `tools/damiao_probe.py --params` (read only: register reads, nothing
  written or stored): each motor's Inertia, Gr → Inertia × Gr², plus Damp, KT_Value,
  GREF, NPP, Rs, Ls (Rs/Ls vs the manual's 880 mΩ / 360 µH check the units; the
  manual gives none for Inertia). `test_damiao_probe.py`: a fake controller.
- **Measured (user ran `damiao_probe.py --params`):**

  | motor | Inertia [kg·m²] | Gr | × Gr² = armature | Damp | × Gr² | Rs [Ω] | Ls [H] |
  |---|---|---|---|---|---|---|---|
  | hip_left 0x01 | 1.779e-5 | 40 | 0.0285 | 1.90e-4 | 0.30 | 0.698 | 3.27e-4 |
  | upper_leg_left 0x02 | 1.729e-5 | 40 | 0.0277 | 1.39e-4 | 0.22 | 0.712 | 3.34e-4 |
  | hip_right 0x05 | 1.682e-5 | 40 | 0.0269 | 1.37e-4 | 0.22 | 0.690 | 3.36e-4 |
  | upper_leg_right 0x06 | 1.775e-5 | 40 | 0.0284 | 1.64e-4 | 0.26 | 0.704 | 3.34e-4 |

  NPP 14 and Gr 40 as in the manual; Rs/Ls within 20 % / 10 % of its 880 mΩ / 360 µH:
  SI units, so Inertia is the rotor's in kg·m². **Hip armature ≈ 0.028 kg·m²** (all four
  within ±3 %): 5.6× the placeholder, 2.8× the top of the training range; mjlab's YAM
  0.032 is 13 % higher. KT_Value 0 and GREF 1 are unset/default (not model data).
  Damp is the firmware's identified viscous damping (rotor side, Nm·s/rad):
  ×1600 = 0.22–0.30 at the joint vs the model's 0.01 (DR 0.005–0.05); less certain
  (gearbox included or not is unknown).
- **What it does to the hips (scene model, `stand`):** a free leg's own inertia about the
  hip roll/pitch axis is 0.0093/0.0095 kg·m², so the real armature is 3× the leg: a
  swinging leg is 2.6× heavier at the hip (0.037 vs 0.014 kg·m²). Under kp 150 / kd 1.5
  its PD rings slower and longer: natural frequency 16 → 10 Hz, damping ratio
  0.51 → 0.32 (0.37 with the motors' damping).
- **Sim, the 12-07 gait policy with the measured hips** (sim2sim from `stand`, scratch
  fault harness, private ports): standing 15 s — no change (tilt 9.2°, mean |joint vel|
  0.017 → 0.016 rad/s). Full gait schedule (35 s) — still walks, tracking unchanged
  (0.31 / 0.49 m/s at 0.3 / 0.5), but the hips work harder: hip pitch mean |vel|
  +40 % (0.37/0.29 → 0.52/0.43 rad/s), peaks 1.95 → 3.44 rad/s (hip pitch) and
  2.47 → 3.48 (knees), all joints' mean +19 %; still under the 5.4 e-stop, now near
  the policy's 4.5 soft limit. Adding the motors' damping (0.26 at the joint) changes
  little (mean +14 %). So not a fall in sim, but a sim-to-real gap the policy never
  trained on: retrain with it.
- **Updated everywhere (user: "update the values correspondingly in all places"):**
  - dodo_assets (`measured-mass-com` `d97dfd9`, pushed: Atarilab/dodo_assets PR #2): the hips'
    armature 0.028 in `dodo_daimao.xml`'s `hip`/`upper_leg` joint classes (measured
    robot data; `scene.xml` can't set it per joint group — MuJoCo refuses a repeated
    default class); `scene.xml`'s default 0.005 now reaches only the knees and ankles
    (placeholder; MN4004 estimate 0.003–0.007); `check_models.py` (hips = 0.028 in the
    MJCF only, the URDF has no armature; scene: hips measured, one value for the rest);
    `pd_stand.py` prints the armature per joint; README. PD stand unchanged: `stand`
    holds (also a 5 N push), `home` and `straight` fall.
  - unitree_rl_mjlab (uncommitted, its own repo): `dodo_constants.ARMATURE` per group
    {hip, upper_leg 0.028; lower_leg, foot 0.005}; the training robot compiles with them.
    DR unchanged (×0.5–2 of the new values). The `Dodo-Stand` port keeps S26's 0.01 on
    every joint, like its S26 gains (it mirrors the Isaac Lab actuator).
  - here: `sim_service.py` docstring, README (mjlab contract's gains/limits);
    `test_mjlab_policy`: a policy trained before 2026-12-08 may differ from the scene
    in exactly the hips' armature (0.005 vs 0.028), nothing else.
  - Not changed: joint damping (0.01; the motors' Damp is less certain), the S26
    SimEnv (0.01, the Isaac Lab setup).
- **Next (user's call):** retrain `Dodo-Flat` with the measured hips (and, with it, the
  other open items: stance, encoder bias, IMU tilt, speed cap — log (e)).

### 2026-12-08 (g) — everything since `4ecb72c` committed on `main` (user)
- **User:** the CAN drive was the issue (log (f)), fixed. Then: one commit on `main` for
  everything since the last pushed commit, `4ecb72c` (2026-11-25): the log entries
  2026-11-25 .. 2026-12-08 (f) and their code, tests, tools, vendored policies and the
  two knee ODrive config backups. Left out: `run2.npz` (the robot recording of log (e),
  data, in the repo root, untracked). Not pushed. unitree_rl_mjlab's Dodo task is still
  uncommitted (its own repo).
- Also fixed here: *Resuming* pointed fresh clones at `merge-zmq-dev` (older than `main`)
  and at Atarilab's dodo_assets (no measured model, so the tests fail); §2 step 8 (the
  merge) marked done; README *Next steps* likewise.

### 2026-12-08 (f) — third policy run: a hard fall; afterwards both LEFT hip Damiaos are silent
- **User:** ran the policy again: a hard fall (the calibration, the user thinks). Then
  `motor_service.py` dies at start: `TimeoutError: Register 10 not received within
  1.0s` in `DamiaoJoint.__init__` → `ensure_control_mode("MIT")`. It doesn't say which
  motor (the first that doesn't answer).
- **Checked (receive only, plus one register read per Damiao; nothing enabled):**
  - `can_dm`'s USB adapter was re-created: its counters restarted (1 frame each way),
    so it was unplugged or reset in the fall; the udev rule brought it back up at
    1 Mbit. The bus is fine: ERROR-ACTIVE, no errors, frames are acknowledged.
  - ODrives (`can_od`): all four heartbeat, axis_error 0, IDLE.
  - **Damiaos (new `tools/damiao_probe.py`): hip_left (0x01) and upper_leg_left (0x02)
    NO REPLY; hip_right (0x05) and upper_leg_right (0x06) answer, MIT mode.** Both left
    hip motors at once: their shared power or CAN connection (the chain from the right
    pair to the left one, or the left pair's power), pulled or broken in the fall.
- **Next (user, robot powered down first):** the left hip's CAN and power connectors and
  cables, the two motors' LEDs, the left hip for mechanical damage; the USB cable of the
  Damiao adapter. Then `tools/damiao_probe.py` (all four answer), and before any policy:
  the calibration and `visualize_hardware.py` (a fall can shift a printed part).
- `tools/damiao_probe.py` (read only: one register read per motor; exit 1 if one is
  silent). Hardware-only, not in the test suite. Nothing committed.

### 2026-12-08 (e) — second policy run on the robot (recorded): it stands still like in sim; a push tips it over the heels and the catch step trips the over-speed e-stop
- **User:** `run_policy.py ... --pose stand --hold-until-enter --command 0 0 0 --steps 1500
  --record run2.npz`: it stood, "very tilted to its left", stable until a slight push
  (photos `../policy_stand1.jpeg`, `../policy_stand2.jpeg`). Recording: 25.6 s, 50 Hz,
  observation and state ages ≤ 2 ms.
- **It stands like in sim.** After ~2 s of settling, 22 s completely still (mean joint
  speed 0.002 rad/s, body ~0.2 deg/s). The stance is the policy's own: the same run in
  sim (`run_policy --record` on an in-process sim_service) holds the same joint angles
  within 0.01–0.07 rad (hip roll L/R +0.02/−0.16 robot, +0.03/−0.17 sim; the thighs split
  0.60/0.51 vs 0.63/0.48), roll +1.6° vs +1.3°. The "left tilt" is that stance (right
  leg out ~9°), not a robot fault. Pitch 9.5° vs sim 7.5°.
- **IMU pitch:** IMU pitch + the legs' pitch-chain sum = +3.3° here (sim, same stance:
  −0.3°), +3.4° and +1.5° in the two PD stands (logs (c), (d)), and the phone-levelled
  checks of 11-02/11-04 read 3.2–3.9° nose-down. So the IMU very likely reads ~3° nose-
  down: `imu_locate.py level`, then `measure --skip-position --exact` (§2). The policy
  tolerates ±4° in sim: not the failure, but cheap to fix.
- **The push** (~24.9 s): the body pitched back from +9.6° to −5.6° in 0.7 s while
  −(pitch-chain) went from +6° to +9..+14°: the legs bent forward, so the feet rolled
  back onto their heels (~20°). Knee and ankle torques stayed ≤ 2 Nm and ≤ 1 Nm. Then
  a fast catch step: **lower_leg_left 6.8 rad/s, foot_right 5.5 rad/s, over
  motor_service's 5.4 rad/s e-stop**: the recording ends there (e-stop, motors limp).
  Whether the step would have caught it is unknown. In training only transients went
  over 5.4 (12-07: spawn, a stop); nothing limits it.
- **What changed since the first run** (restless, fell in ~5 s, no recording): most
  likely the joint calibration (by-eye `straight`, 0.04–0.2 rad between sessions; in sim
  ~0.1 rad at the hip pitches or ankles makes it restless or fall, ≤ 0.05 doesn't).
- **Options (the user's calls):** a repeatable calibration (jig for `straight`, then the
  static check after each one); for push tests, a higher over-speed e-stop (the drives
  allow more: Damiao MIT encoding ±10 rad/s, ODrive vel_limit ~24 rad/s at the joint)
  or a retrain with a joint-speed limit; the retrain around `stand` (12-04 notes) with a
  symmetric stance, encoder bias ~±0.1 rad and IMU mount ±4°.
- Nothing committed; no code changed in this entry.

### 2026-12-08 (d) — second `imu_latency` run: motor_service is fast; the body moves where the encoders can't see
- **User:** PD stand `--pose home --stance 0.1 --legs-back 0.15 --squat 0.175` (a little
  straighter, so it could be rocked harder without tipping), rocking 6.8 deg/s rms. No
  `--save`.
- **motor_service pipeline** (drives' raw CAN frames → motor_states, receive only):
  median 2.4–4.6 ms, p95 ~5 ms on every joint that moved (knees, ankles; hip rolls with
  few frames). The large maxima (up to 0.9 s) are frames overwritten before a publish (two
  in one 5 ms period), matched to a later equal value: not delays. **No software delay.**
- **IMU vs joints:** "IMU late by" −39 ms (corr 0.77; was −54 at 3.9 deg/s), angles
  −46 ms (0.95). Per joint: hip pitch shares 0.01 (no signal), knees 0.03 / 0.10 (corr
  0.21 / 0.37), ankles 0.16 / 0.23 (0.58 / 0.67). **The joints carry 0.20 / 0.34 of the
  body's pitch motion** (sim rigid 0.55). The lag shrinks with firmer rocking (a delay
  wouldn't), and the static mismatch changed with the pose (+3.4° at legs-back 0.2,
  +1.5° at 0.15; zero errors wouldn't): **most of the body's rocking goes through
  something the encoders don't see** — compliance or play between motor and link
  (belts/gears, 3D-printed links) or the feet rocking (the stance stands them on their
  inner edges). Not a delay: the 12-08 (c) "joints late" reading was this.
- **Sim, a spring in series with each knee and ankle motor** (scratch fault model):
  100 Nm/rad: share 0.44, static +1.1°, lag +6 ms; 50: 0.36, +2.8°, +2 ms; 25: the PD
  stand itself falls. The policy stands still with 50 and 100. So linear compliance
  gives the static mismatch and part of the share, not the negative lag nor the
  failure: the robot's is less linear (play with friction, or the feet).
- **Ruled out now:** IMU delay, motor_service delay, IMU units/frames/tilt. **Left:**
  the mechanics the model doesn't have (compliance, play, feet) and the joint zeros,
  which the policy (rigid model, ±0.03 rad encoder bias) has little margin for.
- **Next:** (1) the policy again with `run_policy.py ... --record run2.npz` (caught as
  before): per joint target vs measured shows the real actuator response under the
  policy's own commands (delay, stiffness, play, saturation) and which joints start the
  oscillation. (2) On the gantry, PD stand in the air with `visualize_hardware.py`:
  push each shank and foot gently; a real link moving visibly more than the model's
  (which follows the encoders) is compliance or play in that transmission.
- Nothing committed; no code changed in this entry.

### 2026-12-08 (c) — `imu_latency` on the robot: no IMU delay; the joints lag the body; tool extended
- **User:** PD stand `dodo_startup.py --pose home --stance 0.1 --legs-back 0.2 --squat
  0.175` (= `stand`) on the floor, gentle rocking. Output: imu 67.7 Hz; rocking 3.9 deg/s
  rms (small); **"IMU late by" −53.9 ms** (corr +0.69, poor) and −65.0 ms from the angles
  (corr +0.92); gyro vs fused orientation gain 0.86–0.98, corr 0.92–0.99, lag ~0 (the
  IMU is consistent); **static pitch: IMU +5.16°, chain sum −1.78°, mismatch +3.38°.**
- **Static (user):** the nose was visibly down in that stand, so the IMU's 5° is real and
  the +3.4° is the legs' pitch-joint calibration (~0.06 rad summed per leg), not the IMU
  mount. In sim, play loaded to one side by the weight shows the same way (2° per knee
  and ankle: +2.2°), so part of it may be play.
- **Dynamic:** the IMU isn't late; the joints read the rocking ~55–65 ms after the IMU.
  In sim that is the signature of joint states arriving ~50 ms late (−42..−44 ms, corr
  1.00, every joint alike, at both rocking sizes), and the policy then falls in 2.4 s
  at 13.6 steps/s: the video. But on paper the pipeline is fresh: ODrive frames are
  drained by motor_service's reader thread, the Damiao feedback by damiao_motor's 1 ms
  poller, the ODrives' encoder bandwidth is 1000 rad/s (backups in `setup/odrive_config`)
  and their input mode is set to passthrough at every enable.
  - The backups store **`foot_right` with `input_mode` 3 (POS_FILTER, 20 rad/s)**, the
    others 1, and `vel_integrator_gain` 0.02 on both ankles: both overridden over CAN at
    enable, so not active, but worth saving as passthrough / 0.
  - The rocking was small and the soles stand on their inner edges (`--stance`): in
    sim only ~56 % of the body's rocking is in the joints (the rest its soft foot
    contact). Feet rocking on the floor would read as a "lag" without any delay.
  - Play alone doesn't do it: in sim, preloaded 1–4° of play at knees and ankles (or 2°
    on every joint) neither shifts the lag nor upsets the policy (it stands still).
- **`tools/imu_latency.py` extended:** per pitch joint its share of the body's rocking
  and its lag (where a delay comes from; the shares' sum flags foot rocking); **the
  motor_service pipeline timed from the drives' raw CAN frames** (receive only: can_od
  encoder estimates, can_dm feedback; per joint how long a new reading takes to reach
  motor_states; needs the robot moving); `--save` for the raw data. Checked in sim
  and on synthetic streams (`test_imu_latency.py`: a 2 ms and a 50 ms pipeline delay).
- **Next, on the robot:** the same stand, rocked firmly (≥ 10 deg/s rms) with the soles
  flat, `tools/imu_latency.py --seconds 15 --save rock2.npz`; a phone level on the body
  roof for the static pitch. The CAN timing says whether motor_service is late; the
  per-joint lags say where.
- Suite: 326 passed, 2 skipped, 2 xfailed. Nothing committed.

### 2026-12-08 (b) — first gait-policy run on the robot: restless legs, falls after ~5 s; which gaps do that in sim
- **User, on the robot** (`run_policy.py ... --pose stand`, on a table in the gantry
  frame; video `../velocity_policy_run.mp4`, 6.7 s): the soft takeover worked. Then
  the legs moved "somewhat uncontrollably", it stayed up a few seconds and fell; the
  user caught it at ~5 s. In the video: a fore-aft split stance (left leg back, right
  forward), the body rolling and dipping, the right foot shifting, a quick step at
  ~4.2 s and ~4.8 s, then the fall; held, the legs kept moving. In sim2sim the same
  run stands still (0.015 rad/s mean joint speed).
- **The live streams are healthy** (a passive listen to the running services, nothing
  sent): imu 68.4 Hz, evenly spaced (largest gap 18 ms), no lost messages, quaternion
  valid throughout, gravity from the quaternion and from the accelerometer within
  0.01°, gyro noise ~0.002 rad/s; motor_states 200 Hz. The velocity conversions
  (sign, gear ratio) match the positions' in code. So no stream, unit or frame bug.
- **Which robot-vs-sim gaps reproduce it** (sim2sim, private ports, `--pose stand`,
  standing still 15 s; scratch fault injection in sim_service; mean joint speed,
  nominal 0.015 rad/s):

  | injected | result |
  |---|---|
  | IMU tilt ±4° (pitch), 3° (roll) | stands |
  | knees ±0.1 rad off; hip roll 0.08 / 0.04 | stands (tilt up to 16°) |
  | 20 ms action delay; armature ×3, friction 0.3 Nm (knees/ankles); floor μ 0.3 | stands |
  | joint states AND imu 20–30 ms late | stands; 40 ms: trips (13.6 rad/s) |
  | joint states alone 30 ms late | stands, 19× the motion; 50 ms: falls |
  | **imu alone 10–20 ms late** | stands |
  | **imu alone 25 ms late** (or 68 Hz + 25) | **steps at 9–10 steps/s, falls in 1.2–4.4 s** |
  | **hip pitch zeros −0.1 rad** (−0.05, −0.07: stand) | **5 steps/s, falls in 2.4 s** |
  | ankles +0.1 rad (+0.05 stands); ankles −0.1 | restless (9×); −0.1: the PD stand itself tips |
  | imu 68 Hz + 15 ms late + hip pitch −0.05 + ankles +0.05 | trips (7.4 rad/s), restless |

  Training had none of the decisive ones: no observation delay (only 0–8 ms on the
  actions), encoder bias ±0.03 rad, IMU mount ±2°. The by-eye `straight` calibration
  of knees and ankles moves 0.04–0.2 rad between sessions (log 2026-11-26 (e)).
- **The IMU's real delay is unknown.** Polled request/response (~11 ms round trip,
  BHY2.update()) at 68 Hz, it is likely later than sim_service's (100 Hz, none); the
  cliff is ~15 ms later than that.
- **`tools/imu_latency.py`** (new; listens only): in the PD stand on the floor, rocking
  the robot by hand, it lines the gyro's pitch rate up with minus the legs' pitch-chain
  rate (upper_leg + lower_leg + foot: with flat soles the body's pitch is minus their
  sum). Reports how late the IMU is vs the joint states, the gyro against the fused
  orientation's rate (gain, corr, lag per axis) and the static pitch mismatch (IMU pitch
  + chain sum: 0 with flat soles on a level floor). In sim: +8..+10 ms with no IMU delay
  (soft foot contact), +33..+35 with 20 ms (+ the 100 Hz spacing); a 0.05 rad ankle
  error shows as +2.7°. `test_imu_latency.py`.
- **`run_policy.py --record FILE.npz`** (new): every policy step's observation, action,
  command, the joint states and IMU sample it used and their ages. Test against an
  in-process sim_service.
- **Next, on the robot:** (1) `dodo_startup.py --pose stand` on the floor, then
  `tools/imu_latency.py` while rocking it gently fore and aft: the IMU delay and the
  pitch mismatch. (2) The policy again with `--record`. Then, by the numbers: shorten
  the IMU path (stream from the firmware instead of request/response), recalibrate
  the zeros (the pitch mismatch: the legs' pitch chain or the IMU mount), and/or
  retrain with IMU/joint observation delay (mjlab: per term, in 20 ms steps), encoder
  bias ~±0.1 rad and IMU mount ±4°, around `stand` (training parameters: the user's
  call).
- Suite: 324 passed, 2 skipped, 2 xfailed. Nothing committed.

### 2026-12-08 — the gait policy's robot start: `stand` with a soft takeover (`run_policy.py --pose stand`)
- **User:** no retrain for now: test the two 12-07 policies first. Asked what to run
  for each, and assumed the gait policy needs the soft takeover. It does.
- **The stand policies stay sim only.** Both need kp 32 / kd 3 on every joint, which
  motor_service can't apply: `gains scale=s` gives s·kp and √s·kd of fleet_config's
  150 / 1.5 and 50 / 0.8, never more (log 2026-11-26 (b)). The 12-07 port also stands
  with its hip rolls held at their stops with 27 Nm, past motor_service's motor idle
  (21.6). Standing on the robot is the gait policy at a zero command.
- **`ZmqEnv(start_pose=, takeover_s=)`, `run_policy.py` and `tools/sim2sim.py`
  `--pose NAME --takeover S`:**
  - `--pose` (a dodo_assets keyframe): the startup ramp goes to it and the hold holds
    it, instead of the policy's default pose. `hold_default_pose` is now
    `hold_start_pose`.
  - `--takeover S` (0.5 with `--pose`, else 0): for S seconds the targets sent are
    held + smoothstep(k / n)·(policy's − held). Held = the targets last sent before the
    policy (the hold's), else the service's (status `target_rad`). Not the measured
    angles, as the 12-07 scratch wrapper had: for the ramp's reason, a sagging knee
    would drop the preload. The policy runs and observes throughout; its stats start
    at the takeover. `--backend sim` refuses both.
  - **Gains check** (`ZmqEnv.reset`, before anything moves): a policy that carries its
    PD gains (an mjlab contract) is refused when the service reports other kp / kd
    (±2 %). Bring-up step 4 starts motor_service at `--gain-scale 0.3`; the policy was
    trained at full gains.
- **sim2sim** (private ports; schedule: stand 5 s, yaw 0.15 10 s, step in place 5 s,
  stand 4 s):
  - Floor (`--pose stand`), gantry (`--gantry --pose stand`: ramp in the air, lower,
    release, hold 2 s) and floor with 10 ms latency + 2 % drops: all OK. Stands still;
    3.3–3.4 steps/s at yaw 0.15 (turning 0.04–0.06 rad/s) and with the switch;
    drift ≤ 0.03 m/s; tilt ≤ 10°; joints ≤ 2.2 rad/s (latency: 3.1); torques ≤ 9.4 Nm
    at the hip rolls, ≤ 3.8 at the knees.
  - The first 0.5 s after the takeover: joints ≤ 1.0 rad/s (blend 0.3 s: 1.5; 1 s:
    0.5). Straight from `stand` without it: 9.4 (log 2026-12-07).
  - The default tour (step in place, walk 0.3 / 0.5, turn, sideways, back) from
    `--pose stand`: OK, the 12-07 numbers, joints ≤ 3.6 rad/s.
- **The robot run** (README *Bring-up* step 8): motor_service at full gains,
  imu_service, `odrive_calibrate` + `calibrate --pose straight` (every power-up),
  `dodo_ctl enable` on the gantry, then `run_policy.py --backend zmq --policy
  policies/dodo_velocity/2026-12-07_12-15-47/exported/policy.onnx --pose stand
  --hold-until-enter --command 0 0 0 --steps 1500`. Press Enter once the feet carry it.
  Then the same with `--schedule "0:0,0,0; 5:0,0,0.15; 25:0,0,0" --steps 1750`. Every
  run ends (steps or Ctrl-C) by disabling the motors: take the weight on the gantry first.
- **Still open before it:** the IMU pitch (§2: ~3°; the policy's IMU-mount DR is ±2°).
- **Tests:** `test_mjlab_policy.py` `TestStartFromAPose`: the blend; against an
  in-process sim_service the ramp to `stand` and the blended targets step by step; the
  gains refusal; run_policy's options. And `test_sim2sim_starts_from_stand_with_a_soft_takeover`.
  Suite: 321 passed, 2 skipped, 2 xfailed (as on 12-07, plus these 5).
- Not done: anything on the robot; commits.

### 2026-12-07 — both policies retrained on the measured model: `Dodo-Flat` (gait) and the S26 stand task, ported to mjlab
- **User:** retrain the available gait and standing policies with the new model data
  (dodo_assets `measured-mass-com`, checked out next to the repos), every other
  training parameter exactly the same. One policy for standing, one gait-based velocity
  policy; with the latter, a small turning command should make it step in place.
  Whatever occupied the GPU could be killed: nothing did (only the desktop).
- **Stand policy: ported to mjlab, user's choice.** The S26 stand policy is dodo_rl's
  Isaac Lab `Dodo-Stand-v0`, and Isaac Lab isn't installed here. Installing Isaac Sim
  5.0 + Isaac Lab v2.2.1 (what the 06-30 run used, ~15–20 GB) needs NVIDIA's EULA
  accepted, which auto mode refused to do unasked. Asked: the user chose "port it to
  mjlab" (same rewards, observations, action, gains and pose, on the measured MJCF;
  MuJoCo instead of PhysX) over installing. As before, its kp 32 / kd 3 can't run
  under motor_service (log 2026-11-26 (b)). dodo_rl itself is unchanged.
- **`Dodo-Stand` (unitree_rl_mjlab, untracked like the rest of the Dodo task):**
  `src/tasks/velocity/config/dodo/stand_env_cfgs.py`, `stand_mdp.py`, `stand_rl_cfg.py`,
  `stand_runner.py`; README *1c*. Every task number is the 06-30 run's resolved
  config (its `params/env.yaml`, `agent.yaml`; `_STAGE = 0`, the stage it was trained
  in): obs 30 without noise, action scale 0.5 in Isaac Lab's PhysX joint order (an
  ordered joint action: mjlab's own always uses the model's order), PD 32 / 3,
  27 / 9 Nm, armature 0.01, no passive joint damping, default pose 0 / 0.2 / −0.5 /
  0.3, dropped from 0.5 m (±5 cm, yaw ±0.2), 5 ms × 4, 20 s, zero command, the 14
  reward terms with Isaac Lab's formulas and weights, body-contact termination,
  PPO 128/64/64, entropy 0.008, 256 envs, 1500 iterations, seed 42. Not carried
  over (no MuJoCo equivalent): PhysX's 6 rad/s joint velocity limit, static/dynamic
  friction 0.8/0.6 (one coefficient: 0.8), PhysX solver settings. The old USD had
  convex hulls of the CAD meshes (with the battery/computer/camera shells and the
  pads), and its left hip had mass 0; dodo_assets has boxes.
- **The port checks out:** trained on the CAD model (`40033e4`, extracted to a
  scratch dir, `DODO_ASSETS`) it reproduces the Isaac Lab run: reward 56.9 vs 58.6,
  joint deviation as small, and in SimEnv the same character as the Isaac Lab
  policy: stands with ≤ 2.5 Nm, holds with the body COM ±2 cm off, falls to a
  0.3 m/s push forward/backward (stage 0 has no pushes), not sideways.
- **On the measured model the S26 default pose can't stand:** body level, soles
  flat, the whole-robot COM is 28 mm BEHIND the heels (CAD: 41 mm in front). Same
  for `home` (−28.4 mm); `stand` +35.8 mm. Run `2026-12-07_12-30-22` (14 min) stands:
  0 of 50 fall in 30 s in the training sim, ~4° tilt, no drift; SimEnv the same,
  30 s. But it stands far from its default pose: both hip rolls held against their
  ±0.35 rad stops at the full 27 Nm (targets ±2 rad beyond the stops), legs
  staggered, left ankle −0.55 rad (toes up). The L1 joint-deviation penalty makes
  that cheaper than a symmetric crouch like `stand`. It falls with the body COM
  ±2 cm off or after a 0.3 m/s fore/aft push. On the robot those hip torques would
  also trip motor_service's motor idle (21.6 Nm), on top of the 32/3 gains it
  can't apply.
- **It can't take over from a PD-held default pose:** `test_e2e_zmq`'s stand test
  (sim_service holds the S26 default, then ZmqEnv) has the robot ~18° into a
  backwards fall at the hand-over. It stands when it acts from the drop (SimEnv,
  training).
- **This repo, for the port:** `run_policy.on_simenv_model(contract)`: `--backend sim`
  (SimEnv: the S26 joint order, software PD 32 / 3) now takes an ONNX contract with
  exactly that order and those gains, so the port runs there; other mjlab policies are
  still refused. `test_sim2sim_consistency.py`: the Isaac Lab yaml checks look only at
  Isaac Lab runs (`_latest_run(isaaclab_only=True)`), the stand ONNX checks take the
  newest stand run of either kind, and its behaviour test is xfail only for a run
  trained on the CAD model; new `test_mjlab_stand_contract_is_s26`.
  `test_mjlab_policy.py::test_the_mjlab_stand_port_runs_in_process`. `test_e2e_zmq`:
  the stand test's xfail reason (above). `policies/README.md`.
- **Gait policy: `Dodo-Flat` run `2026-12-07_12-15-47`**, vendored in
  `policies/dodo_velocity/` (2048 envs, 4000 iterations and seed 42 as the 11-25 run;
  the config file says 5001; 1 h 50 min). Changes, all forced by the model data:
  `dodo_constants.HOME_BASE_HEIGHT` 0.4168 → 0.4068 (`home`'s base height in the new
  scene.xml; the spawn and the `base_too_low` threshold follow), and the leg
  pseudo-inertia DR without the now massless `foot_sole_*` (a zero inertia crashed it).
  Default pose (`home`), DR (still sized for 4.7 kg), rewards and PPO are untouched. The
  12-04 notes (train around `stand`, rescale the DR) were NOT applied: the user asked
  for every other parameter to stay the same. The config is the repo's current one,
  so this is also the first run with the 11-26 additions (gait switch, gravity in the
  IMU frame, more DR, milder noise, 20 % zero commands): the 11-25 run had none of them
  (diff the two `params/env.yaml`).
- **Why retrain:** the 11-25 policy on the measured model (training sim, nominal) falls
  2–3 times in 12 s whatever the command, standing included; with today's code on the
  CAD model it stands, walks and turns without a fall.
- **Training sim** (`scripts/eval_dodo.py`, nominal): stands (0 steps/s, body pitched
  7.5° forward, left ankle 0.25 rad less dorsiflexed than `home`: its way of getting
  the COM over the feet), steps in place with the switch (3.3 steps/s), walks
  0.33 / 0.52 m/s at 0.3 / 0.5, sideways 0.16 at 0.2, backward −0.21 at −0.2, turns
  0.21 rad/s at 0.6 (a third, as before: no hip yaw). Joint speeds ≤ 4.1 rad/s. With
  DR + latency (64 robots): no falls, 0.28 / 0.46 m/s, turns 0.30 at 0.6; joint speeds
  over 5.4 rad/s in 9 of 64 robots (12 of 112 000 env steps), only in the first 3 s
  after the randomized spawn (up to 10.6) and at the final stop (6.9). (11-25, with
  less DR: 2 of 64.)
- **Stepping in place by turning (the user's use):** the clock runs when |v_xy| +
  |w_z| > 0.1. Yaw ±0.15 rad/s: 3.2 steps/s, turning ±0.05 rad/s, drifting ~2 cm/s;
  ±0.3: 3.2 steps/s, ±0.10 rad/s; 0.12: 3.3 steps/s. Under DR 3.3 steps/s, turning
  ±0.05–0.13 rad/s. **Exactly 0.1
  is the threshold:** the training sim stands there, the runtime steps
  (`rl_env.gait_on` compares the float32 command with a float64 0.1). Use ≥ 0.15, or the
  switch (`--step-in-place`).
- **sim2sim** (`tools/sim2sim.py`, private ports):
  - The default start (floor, `stand`, 5 s ramp to `home`, 2 s hold) falls in the ramp,
    before the policy acts. So do 0.5 / 1 / 2 s ramps (0.5 s + the 0.3 s settle: 41°
    at the handover) and `--gantry --hold 0` (on its back by the handover).
  - **`--ramp 0 --hold 0`** (the policy takes over from the PD-held `stand`): default
    schedule as in training: 0.31 / 0.49 m/s, sideways 0.16, backward −0.21, turns
    0.23 at 0.6, steps in place at 3.2 steps/s, tilt ≤ 10.8°. Small yaw: ±0.15 / ±0.3 →
    3.3 steps/s, turning ±0.03–0.04 / ±0.09 rad/s; 0.1 → 3.2 steps/s (the threshold,
    above). **But it trips:** its first targets move
    the joints from `stand` to its pose at up to 9.4 rad/s (upper_leg_left) 0.03–0.07 s
    after the takeover (e-stop 5.4). Afterwards < 0.35 rad/s standing, < 2.3 stepping.
  - Tried in a scratch wrapper, NOT in the repo: blending the policy's targets in from
    the joint angles at the takeover over 0.3–1 s (q0 + smoothstep(t / T)(target − q0))
    avoids it: peaks 0.8–1.8 rad/s, stands, steps in place, "OK". Deploying it would
    need that in run_policy / ZmqEnv (robot-facing), or a retrain around `stand`.
- **Tests:** `test_mjlab_policy.py`: the model-identity test passes on the new run;
  `test_sim2sim_stands_walks_and_turns` is xfail (strict) while the vendored policy is
  measured-model + `home` (`HOME_UNHOLDABLE`, reason above). Full suite: 316 passed,
  2 skipped (the step-in-place refusal: the new policy has the switch; the stale flat
  run), 2 xfailed (this one and `test_e2e_zmq`'s stand test).
- **unitree_rl_mjlab `scripts/eval_dodo.py`:** the steps/s now count contact rising
  edges. `compute_first_contact` compares a float32 contact time, summed from
  `data.time` (never reset), with dt: past ~16 s of sim time it misses touchdowns that
  start in an env step's first substep, with the gait locked to the clock all of one
  foot's (e.g. 1.6 instead of 3.2 steps/s). In training only `soft_landing` (weight
  −0.001) uses it; not changed.
- Not done: anything on the robot; dodo_rl; commits (both repos uncommitted).

### 2026-12-04 (b) — dodo_assets `measured-mass-com`: the model now has the measured mass and COM
- **User:** pose of the board test = `dodo_startup.py --pose home --stance 0.1
  --legs-back 0.2 --squat 0.175 --ramp 5`, cables hanging as usual, no gantry. Then:
  put the changes into dodo_assets and save them off this machine, for retraining.
- **dodo_assets, branch `measured-mass-com`** (from `imu-exact-fit`), commit `33ffe0b`,
  **pushed to the fork** `victor-hucklenbroich/dodo_assets` (no PR opened). Details in
  its README, "Mass and centre of mass":
  - `body` 2.660 kg (robot 4.02 minus the CAD legs + IMU, 1.360 kg).
  - Body COM x −60.1 mm (CAD +40.0), fitted so that the PD stand in `stand` (scene
    gains, settled) puts the whole-robot COM 41.0 mm in front of the heel.
  - Body COM z 43.6 mm and the inertia tensor are a parts estimate: two hip-roll
    Damiaos (0.375 kg, cylinders on the roll axes at x −73.5) plus 1.91 kg spread like
    the body shell, shifted to the COM. Diagonal 0.027 / 0.023 / 0.033 kg·m² (CAD
    0.0037 / 0.0030 / 0.0053); ixz −0.005. Unmeasured, maybe ±50 %.
  - The sole pads are gone: `foot_sole_*` are massless frames on the foot's underside
    (names kept: mjlab's FOOT_GEOMS, sole sites, LEG_BODIES use them), the foot boxes
    end there, every height is 10 mm lower (`home` 0.4068, `straight` 0.4368).
  - `body.STL`: the battery + tray, computer, camera, roof sensor + plate + screws
    removed (visual only).
  - New scene key **`stand`** = adjust_pose(home, legs_back 0.2, squat 0.175, stance 0.1),
    base 0.3651.
  - Model PD stand: `stand` stands (settles at 0.358 m, 2.3° tilt, survives 5 N);
    `home` AND `straight` tip over backwards. `straight` was never tried on the
    robot's floor.
  - `check_models.py` OK; the XML also parses with a strict parser (ElementTree). An
    XML comment must not contain `--`: MuJoCo accepts it, `assets.scene_pose` doesn't.
- **This repo, to match:**
  - `sim_service --start` and `tools/sim2sim.py --start` now default to `stand`
    (sim2sim choices + stand).
  - Updated tests: total mass 4.02, ≥ 9 view meshes, gantry hang 0.4368, the PD floor
    and gantry rehearsals through `--pose stand`. `test_home_is_behind_the_heel`
    (−28.4 mm) replaces the rear-half test; new `test_stand_key_is_the_floor_stand`
    (stand = the knobs; 35.8 mm rigid).
  - **xfail**: the two `dodo_velocity` checks (model identity, sim2sim walk), only
    while the vendored policy's training model has the CAD body (3.312 kg), and the
    S26 stand policy's two stand checks (trained on the CAD model; it falls).
  - Suite: 313 passed, 1 skipped, 4 xfailed. All 9 that failed passed on the old model
    (checked with `DODO_ASSETS` = a worktree of `imu-exact-fit`).
  - README (sim rehearsal).
  - `dodo_startup.py`'s default `--pose` is still `home` (robot-facing, unchanged).
    `--pose stand` = the floor-stand flags.
- **Before retraining (unitree_rl_mjlab, untracked Dodo config; not touched here):**
  - `dodo_constants.HOME_JOINT_POS` / `HOME_BASE_HEIGHT` (0.4168): train around
    `stand` (base 0.3651) or at least fix the height (`home` is 0.4068 now). In the
    measured model `home` tips over backwards, and the deployment ramps to the policy's
    default pose before it takes over.
  - `env_cfgs`: the DR is "scaled to a 4.7 kg robot". Rescale for 4.02. Also
    randomize the body's inertia (only legs get pseudo-inertia now): it's an estimate.
  - mjlab reads `../dodo_assets` as checked out: it is on `measured-mass-com` here.
    Shafeef's machine needs that branch (or the PR to Atarilab, which would also bring
    `imu-exact-fit`).

### 2026-12-04 — weighed: 4.02 kg; whole-robot COM measured: 41 mm in front of the heel
- **User:** fitted are the CAN adapters, the e-stop and the ODrive boards (all in the
  weight) and the IMU. NOT fitted: battery, onboard computer, camera, roof sensor, sole
  pads. So the 12-01 guesses hold, and the CAD carries 0.70 kg of parts that aren't on
  the robot.
- **Geometry (user, ruler):** hip pitch → knee 200 (model 200), knee → ankle 190–200
  (200), ankle → underside 43 (39 without the model's 10 mm pad, 49 with it), ankle →
  heel 34 (34), → toe 61 (61), hip pitch → roof 142 (144), → rear 110 (110), → front
  154 (152). Standing in pose A (below): the hip pitch axis is ~87 mm in front of the
  heel, about 1 cm behind the toe tip (model 88), and the knee 48 mm behind the heel
  (model 48). **The kinematics are right.** The 43 vs 39 is the only open question
  (4 mm).
- **Weight: 4.02 kg** on a precision scale. The 12-01 bathroom-scale 2.7 kg was wrong.
  4.02 kg fits the knee readings (the model needs ~4.0 kg for 2.85 Nm), so the 12-01
  doubt about the ODrive torque scale is mostly withdrawn (still not proven).
- **COM on a board:** an open box on two supports, the front one on the scale, which
  was tared with the box on it. W 4.02 kg, F 2.85 kg, L 220 mm, h 115 mm (rear support
  → heels). F × L / W − h = **41 mm in front of the heel (±4 mm)**: 7 mm in front of
  the ankle axis, 43 % along the 95 mm sole.
  - User: pose A (`dodo_startup.py --pose home --stance 0.1 --legs-back 0.2 --squat
    0.175 --ramp 5`), the cables hanging as in every floor stand, no gantry at all.
    So the 41 mm includes the tether's usual effect. The robot alone sits slightly
    further forward: lifting the cables tipped it a little forwards (11-26 (d)). A
    reading with the cables held up would give the robot alone.
  - The CAD model puts the COM at 105 mm from the heel in that pose, past the toe
    (95), so the real COM is **64 mm further back** (not 80 as 11-26 (d) estimated).
- **The model, made to match** (PD stand in sim at fleet gains; legs as in CAD, 1.41 kg;
  `body` = 2.61 kg with its COM x moved from +40 to −62 mm):
  - It reproduces the robot's three stands: pose A stands, B (`--legs-back 0.25
    --squat 0.2`) stands (COM 55 mm from the heel), `home` falls backwards.
  - It predicts ankles +0.26 Nm and knees 3.37 Nm. The robot read −0.36 / 2.85 on
    11-26. Those readings both fit a COM ~15 mm further back (26 mm from the heel).
    The cables hung the same way, so the likelier cause is the by-eye `straight` zero,
    which shifts between sessions by 0.04–0.2 rad (11-26 (e)). In the model, 0.05 rad
    at both ankles moves the COM 18 mm and pitches the body 2.9°; at both knees, 9 mm and
    2.9°. Joint friction is the other candidate. **Check:** in one session on the board,
    take the scale reading, `dodo_ctl status` and a phone level on the roof together.
- **The body/leg mass split stays unknown,** and a second pose can't measure it. With
  either split matching pose A, B/C/D differ by < 1 mm (legs 1.1…2.3 kg → body COM x
  −61…−84). Only weighing a leg would settle it; the CAD's legs are the default.
- **For the corrected model (dodo_assets, not done):**
  - Total 4.02 kg, body COM x ≈ −62 mm.
  - Body inertia: unknown (12-01: the CAD's doesn't match its mesh). Estimate it from
    the parts, then randomize.
  - Remove the sole pads, and the roof unit / camera / battery / computer shells from
    the visual mesh.
  - COM height: not measured. A tilted-board reading would give it.
  - Then re-find the default pose and fold it into the gait-switch retrain.
- **For the Pi (log 12-01 (e)):** 100 g at the front of the box moves the COM about
  5 mm forwards (it sits ~46 mm behind the hip axis in pose A). Weigh what goes on.
- Not changed: dodo_assets, code, policies. Scratch scripts only.

### 2026-12-01 (e) — onboard Raspberry Pi 5: plan and measurements (nothing built, no code changed)
- **User:** mount a Raspberry Pi 5 (4 GB, GeeekPi Armor Lite V5 cooler) to replace the 3
  USB cables (2 CAN adapters, Nicla). No battery yet: the Pi runs from the 24 V tether
  too. Has LM2596S adjustable buck modules. Wants control, and perhaps a policy, on it.
- **Recommended, not decided by the user yet:**
  - Power: LM2596 for a short bench test only (motors off). For the robot, a 5 V
    (5.0–5.2 V), >= 5 A converter rated for >= 36 V in, because the ODrives' trip lets
    the rail reach 30 V (e.g. Pololu D36V50F5). Pi 5 power boards limited to 24 V in are
    out. Tap 24 V BEFORE the e-stop, so it cuts the motors, not the Pi. Where the
    e-stop sits in the wiring isn't recorded: check.
  - Stock on 2026-12-02 (the user found no deliverable D36V50F5):
    - TME had 41 D36V50F5 (POLOLU-4091), per FindChips; TME's own page blocks scripts.
    - EXP-Tech had 30 D24V50F5 (6–38 V, 5 A; its live page). It also listed the
      D36V50F5 and the 5 V D42V55F5 (5–60 V, ±3 %, 5–8 A; Pololu item 5571, not 5572,
      which is 5.3 V) as orderable, stock not confirmed.
    - Fallback: Mean Well DDR-30G-5 (9–36 V, 5 V 6 A, DIN rail, ~120 g; ~€24 at
      Schukat, Farnell and TME).
  - OS: Ubuntu Server 24.04 (the PC's Python 3.12). Its Pi kernel 6.8.0-1068-raspi ships
    `gs_usb` and `cdc-acm` (package file list); 4 KB pages per Ubuntu's kernel config.
    Raspberry Pi OS has `gs_usb` too, but 16 KB pages.
  - All services AND the policy on the Pi. The PC only connects over SSH, with
    everything in tmux. Not the policy on the PC over Wi-Fi: a 0.5 s command gap is an
    e-stop. The PC's eno1 is free; its Wi-Fi is WPA-Enterprise.
- **Measured on this PC (i9-10900K; nothing measured on a Pi yet):**

  | what | result |
  |---|---|
  | `dodo_velocity` inference | ~70 us per step, with 1 thread or the default |
  | its CPU at 50 Hz, ONNX Runtime's default threads, or 4 threads on 4 cores | ~200 % (2 cores busy-waiting) |
  | its CPU at 50 Hz, `intra_op_num_threads = 1` | < 1 % of a core |
  | motor_service on FakeFleet (virtual CAN), 2200 ODrive frames/s | 2.5 % disabled, 5.5 % enabled; 200 Hz, 0 overruns |
  | the live motor_service (disabled) | ~5 % lifetime average at first; 21.5 % with the motors' 24 V off |

  So Python should be enough. Guess, not measured: ~30–40 % of one Pi core for
  motor_service (twice the FakeFleet figure for real CAN, then 3–4x slower).
  - The saved drive configs stream ~2230 frames/s; motor_service uses ~1230. Tighter
    `can_filters` would drop the rest in the kernel (~0.3 points in the benchmark).
  - **24 V off = error-frame flood:** `candump` counted ~10000/s (can_od) and ~7000/s
    (can_dm) "no-acknowledgement-on-tx", a frame being retried with nobody to ACK it;
    the likely cause of the 21.5 %. The same will happen on a Pi that stays on through
    an e-stop. `ignore_rx_error_frames=True` would hide them from the ODrive reader
    (untested).
- **Before any policy run started remotely (not fixed):**
  1. `run_policy.py --hold-until-enter` takes a CLOSED stdin for Enter: the policy
     would start at once with stdin on /dev/null (systemd, `ssh -n`), or when a plain
     `ssh pi 'cmd'` drops. `nohup` from a terminal crashes the check instead, before
     the runner's `finally` (no clean disable). An idle terminal (as in tmux) holds
     correctly. Tested on `entered()`'s expression alone, not the runner or real SSH.
  2. Nothing handles SIGHUP: an SSH drop outside tmux kills the runner with no clean
     disable, so the 0.5 s watchdog e-stops and the robot drops.
  3. `rl_env.OnnxPolicy`: set 1 thread (table).
- **If the Pi dies while enabled, no motor-side timeout is known to stop the motors.**
  `enable_watchdog` is false in all four saved ODrive configs; the Damiaos' CAN timeout
  (register 9) was never read. Expect them to hold the last command. The ODrive watchdog
  (reset by Set_Input_Pos, and on entering closed loop; expiry -> IDLE) may trip during
  `odrive_calibrate`, when nothing feeds it (a forum user saw that in index search): one
  drive on the bench first. `damiao_motor` clears LOST_COMM and re-enables a disabled
  motor on the next MIT frame: test that with register 9. A restarted motor_service
  assumes the motors are off but never sends a disable: `dodo_ctl disable` first.
- **Also found:**
  - The ZMQ ports bind 0.0.0.0 without authentication, and ufw is off here: whoever can
    reach them can send `enable`. On the Pi, let only SSH in.
  - docs/zmq.md §3 is wrong about `motor_commands`: the COMMANDER binds, the service
    connects (`dodo_ipc`). Policy on the PC, services on the Pi would need
    `DODO_ZMQ_HOST=<pi>` on the PC and `DODO_ZMQ_HOST_MOTOR_COMMANDS=<pc>` on the Pi.
  - `requirements.txt` would now install MuJoCo 4.1 (here: 3.17), which the robot
    programs don't import: the Pi needs a pinned list without it.
  - A `git clone` would miss the uncommitted work (17 modified files, 5 untracked
    paths), incl. `--hold-until-enter` and the mjlab policy: commit and push, or rsync.
    dodo_assets is on `imu-exact-fit`.
- **Robot:** no command sent; `candump` only listened. The ODrives went silent early in
  the session and both adapters went ERROR-PASSIVE: the motors' 24 V looks off (ask the
  user). The running motor_service was left alone.
- **Next:** bench the Pi on a USB-C supply. Run motor_service DISABLED on it with the
  robot powered, then compare `dodo_ctl status` `loop` (overruns, worst_late_ms) with the
  PC. Then FakeFleet on the Pi for the enabled cost, and only then the wiring. Mount it
  as far forward as possible (the COM is too far back), weigh what's added, and re-find
  the stand.

### 2026-12-01 (d) — stops measured by hand: the foot limits the knee's fold; left knee still open
- **Setup:** motor_service disabled, ODrives uncalibrated, `motor_states` at 200 Hz for
  452 s, no gaps. Angles are in that session's arbitrary frame: only DIFFERENCES count.
- **User:** feet first, then the knee, per side; the foot has to be tucked in for the
  knee to fold fully; the left leg is much stiffer (let go, the right drops at once).
- **The foot matters (right knee, one observation):** with the ankle at +0.16 the knee
  rested at -2.785; tucking the foot took it to -2.887, **0.102 rad deeper**. From ankle
  ~+1.3 on, more tucking changed nothing.
- **Zero-free ranges [rad]:**

  | joint | today | Nov 5 | (g)'s Nov 26 stop + Nov 5 far stop |
  |---|---|---|---|
  | knee R, foot tucked (3 folds, 3 extensions) | 4.772 (spread 0.013 / 0.0004) | 4.690 | 4.885 |
  | knee R, foot not tucked (1 hold) | 4.670 | 4.690 | |
  | ankle R, knee near straight | 2.931 | 2.927 | 2.995 |
  | ankle L, knee near straight | 2.926 | 2.936 | 2.979 |

  So Nov 5 fits a fold with the foot NOT tucked, and its ankles are confirmed. (g)'s
  right knee was ~0.11 and its ankles ~0.05-0.06 too far out: by-eye zero error. (g)'s
  "the ranges now agree, so Nov 5 stopped short" is refuted. If Nov 5's extension stop
  (+1.735) holds, the right knee's tucked stop is ~-3.037. Not written to joint_calib.
- **`sit` as "ankle = hi" isn't safe yet:** with the right knee folded, the ankle rested
  0.132 rad short of its free toe-down stop (knee folded first, foot tucked after; it
  stayed there for all 3 folds, so its repeatability is untested). Why it stopped there
  (contact or push) is unknown. The left one stayed at its free stop. `sit` needs a fixed
  order and the angles of the tucked pose itself, and "lo"/"hi" may not be those.
- **Left knee, unresolved:** folds -2.576 / -2.443 / -2.381, extensions +2.171 / +2.098
  (only 2). Either the reading shifted, or the later pushes stopped short on the stiff
  leg: the deepest fold to the furthest extension is 4.747, close to the right's 4.772.
  A flat reading doesn't prove contact there, because friction holds that leg.
- **Stiffness:** never enabled by the service in the recording, drives IDLE without
  errors before and after. IDLE doesn't power the motor, but shorted phases or a damaged
  output stage would brake it passively. The reported torque can't tell: it stays frozen
  while disabled (one value throughout). Compare with the power off, slow vs fast.
- **Power off (user, same session): the left knee is STILL stiff.** So the drive isn't
  actively powering it. A passive short (motor, phase wiring or the drive's output stage)
  needs no power, so it isn't ruled out; whether the drag grows with speed wasn't
  reported. Next, power still off: unplug the left knee's phase connector and compare.
  Until that's settled: no `odrive_calibrate`, no enable, and the left-knee stop test is
  postponed (none of the second test was done; the power-off at t = 715 s latched the
  silent-feedback e-stop). The ranges above are zero-free, so they stay valid. The
  right-leg tuck test needs only power and a restarted, disabled motor_service.
- **By-eye poses can't check for a shift:** the right knee's stops repeat, yet its start
  and end holds differ by 0.52 rad (the end pose wasn't `straight`).

### 2026-12-01 (c) — Nov 5 stops restored, `sit` blocked until re-measured
- **User approved both**, and measures the stops again with me (motor_service running,
  disabled, ODrives uncalibrated; `motor_states` recorded passively).
- `joint_calib.py` is the committed file again (the four sit-side stops of (g) are out).
  `fleet_config.BLOCKED_REFERENCE_POSES["sit"]`: motor_service's `calibrate` refuses it
  and `status` doesn't offer it. `dodo_startup.py --ref-pose` default is `straight`
  again; dodo_ctl and README too. The sit setpoint test unblocks `sit` for itself; a new
  test covers the refusal. 64 pass (calibration, watchdog, fleet_config, odrive_config).
- **A motor_service started before this change still offers `sit` and has the wide
  bands: restart it before calibrating or enabling.**
- Model mass/COM: the user is refining them; until then this task assumes the CAD's
  4.72 kg.

### 2026-12-01 (b) — `sit` -> `home` e-stopped twice (2026-11-26); corrections to (e) and (g)
- **Robot, 2026-11-26 15:17, gantry, gain scale 1.0:** odrive_calibrate (15:14:47), legs
  folded, `calibrate pose=sit`, `dodo_startup.py --pose home --stance 0.1 --legs-back 0.2
  --squat 0.175`. Both runs e-stopped on the LEFT KNEE's speed: 5.71 rad/s ~2 s into the
  ramp, then 6.02 rad/s 0.4 s after enable, still unparking. Last torque report +4.71 Nm.
- **Cause unknown. "The knee was held back until full torque, then let go" (told to the
  user) doesn't fit run 2:** by 0.4 s the setpoint had moved 0.017 rad, so holding the
  knee gives at most 0.86 Nm (4.71 needs 0.094 rad). Damping at 6.02 rad/s is 4.82 Nm, so
  the torque looks like a reaction to the speed. If both readings are from the same
  instant, + torque means the encoder was moving in -, INTO the fold stop. Not recorded
  at the time, so not proven. A hand on the leg can't explain run 2 by itself.
- **The left knee's 0.29 rad shift (log (e)) is not proven to be mechanical.** Lost or
  extra encoder counts (repaired wiring, flexed at full fold) look the same. Counts lost
  after odrive_calibrate also spoil the commutation: the motor can then push the wrong
  way whatever the setpoint, and no clamp or lower gain makes that safe. A hypothesis,
  but it must be excluded before another enable from the stops.
- **The new sit-side stops (log (g)) are provisional.** They come from ONE by-eye
  `straight` (not a careful one), the left knee's from one push on the joint that
  shifted. "Nov 5 stopped short of the metal" is an inference. They also widened the
  command bands and the over-travel e-stop by up to 0.38 rad (left knee), which matters
  with `calibrate pose=straight`: if Nov 5 was right, the band reaches past the real
  stop. Re-measure against an inclinometer once the left knee is fixed.
- **Damiaos at `sit` (user's question): save their angles, don't re-zero.** Their zeros
  survive a power cycle, and the sitting thigh has no stop to repeat against (soles
  parallel to the body puts it at ~+1.5 rad; its stops are +2.4). Still to do: record
  hip/thigh angles in the real sitting pose, and have the startup check the hips/thighs
  against them before it moves. The Damiao zeros (Nov 5) and the sit-side stops (Nov 26)
  rest on two different by-eye poses: check all 8 joints once in one measured pose.

### 2026-12-01 — the robot weighs ~2.7 kg (CAD 4.72): the model's `body` inertial is wrong; what to measure
**Superseded in part by 2026-12-04: the robot weighs 4.02 kg (the 2.7 kg was a bathroom
scale), the COM was measured, and the knee readings fit that weight.**
- **User:** ~2.7 kg (bathroom scale, with minus without the robot, so rough). Top of the
  head box: 505 mm standing in `--stance 0.1 --legs-back 0.2 --squat 0.175`, 580+ mm
  with straight legs.
- **The CAD body mesh has separate shells that look like parts not on the robot.** What
  they are is inferred from shape (`body` frame, x forward): 142×80×41 mm block at x −1
  (battery?), 95×105×40 mm at x −1 (computer?), 25×90×25 mm at x +139 (depth camera?),
  a 56×56×41 mm puck on the roof at x +123 (lidar?). The 11-05 photos show no puck. A
  battery and Jetson are planned "later" (§1; log 11-25 (b)). **Ask the user what is
  fitted.**
- **Heights fit the model without the puck (41 mm) and without the separate 10 mm sole
  pad** (`foot_sole_*`): 581 / 509 mm against 580–585 / 505 measured; with the pad
  591 / 519. So the leg lengths are plausible. Heights don't check horizontal positions,
  and whether the pad is really missing is unconfirmed.
- **Removing those parts doesn't explain the COM.** Going from 4.72 to 2.7 kg takes
  2.02 kg off `body` (legs as in CAD). To put the rest where the stand needs it, that
  mass would have to be centred at x ≈ +131 mm. The two big blocks are at −1; taking
  2.02 kg off there moves the remaining body COM FORWARD, to +104 mm. The model's
  inertia also rules out a 2 kg lump at +131: it needs a spread (std dev) of ≥ 114 mm
  along x, the inertial has 27 (x/y/z 27/30/14 mm; the mesh at uniform density
  75/64/52). The inertial doesn't match its own mesh: **replace it, don't subtract
  parts or shift its COM.**
- **Stand sweep at other masses** (legs as in CAD, `body` mass and COM x varied, same
  pose). The row where the ankles sum to the measured −0.36 Nm:

  | robot mass | body COM x | whole COM vs ankle axis | knee sum (measured 2.85; 2.54 in log 11-26 (f)) |
  |---|---|---|---|
  | 2.7 kg | ≈ −103 mm | ≈ −13 mm | ≈ 1.7 Nm |
  | 3.2 kg | ≈ −89 mm | ≈ −11 mm | ≈ 2.15 Nm |
  | 4.0 kg | ≈ −78 mm | ≈ −9 mm | ≈ 2.8 Nm |

  - So a whole-robot COM near the ankle (~80 mm behind the CAD's) still fits, but it
    rests on small ankle torques: friction of ±0.3 Nm is ±11 mm at 2.7 kg.
  - At 2.7 kg the body COM would be 7 mm from its rear wall (−110). That isn't
    plausible, so something else is off too: leg masses, geometry, cables or the weight.
  - At 2.7 kg the stand windows no longer pin the COM: both stands hold from −40 to at
    least −120 mm body COM (the sweep's end may be cut short), `home` falls throughout.
  - The knee readings would need ~3.7–4.0 kg, so they contradict the scale.
  - A cable pull counts 1.75× more than at 4.72 kg: ~16 mm of COM per N (it was ~9).
    Repeat the cable test.
- **Corrections to log 11-26 (d)** (and the same inference in (f)): `torque_nm` =
  kp × `err_rad` shows the gains are set, NOT that the Nm are right. Both go through the
  same torque constant and gear ratio, so a wrong constant or drivetrain losses don't
  show. Nor are its three indicators independent: the level body is the same joint sag
  that the torques report. If 2.7 kg is right, the real knee torque may be well below
  the reported one, and so may the 4.9 Nm cap. Check it with a known weight on a lever
  before relying on log (e)'s ~1.6× stand-up margin.
- **To measure next** (joint axes, not the ODrive motors, which sit in the thigh/shank):
  1. The weight on a kitchen or luggage scale, and whether cables, adapter and e-stop
     were included. Which parts above are fitted, and are there sole pads?
  2. Pivot to pivot: hip pitch (centre of the round hip motor housing) → knee (the
     outside pin) 200 mm; knee → ankle 200 mm. The ankle axis is midway between the two
     bolts on the foot's INNER side; the screw at the shank tip is 20 mm below it, not
     on it. Ankle → floor 49 mm (39 without pads), → heel 34, → toe 61 (sole flat). Hip
     pitch → roof 144, rear wall 110, front wall 152.
  3. Plumb lines in the stand: hip pitch +87 mm, knee −48 mm from the heel edge.
  4. Whole-robot COM: stand it on a board on two supports, one on a scale (gantry as
     backup), once with the cables hanging and once lifted. No torque readings needed.
- Not changed: dodo_assets, code, any policy. Scratch analysis only (the sweep and mesh
  scripts are not in the repo). **No floor test of a policy until the model's mass and
  COM are fixed:** they were trained at 4.72 kg.

### 2026-11-26 (g) — `sit` implemented; the sit-side stops re-measured
- **User:** limits saved (`--save`; the drive rebooted; odrive_calibrate + calibrate;
  standing still works). Update fleet_config, implement the sitting pose; the user then
  tests sit → `home` on the gantry, later standing up from the floor. motor_service
  was stopped; I could start one.
- **Right knee:** `limits --drive 7 --like 3` dry run after the save: 0 to write, cap
  4.94 Nm. `fleet_config.OD_JOINTS` vel_limit 18 → 100, comments; README; §2 step 6.
- **`sit` = {knees: "lo", ankles: "hi"}** in `fleet_config.REFERENCE_POSES`. A word
  resolves to that joint's measured stop (`real2sim.resolve_pose`; an unmeasured stop or
  an unknown word raises). motor_service's `calibrate` resolves against its adapters'
  own stops, so the calibrated reading at a stop IS the stop the band and the
  over-travel check use. `dodo_startup.py --ref-pose` default `straight` → `sit`, with a
  prompt that says what each pose means; dodo_ctl and README bring-up step 4 likewise.
- **The sit-side stops in `joint_calib.py` were short (Nov 5)**: calibrated at the old
  ones, the knees would have read 0.19 (R) / 0.38 (L) rad off the frame the robot
  stands in: −1.35 commanded = −1.54 / −1.73 real, asymmetric. Replaced with this
  morning's plateaus (log (e), session-1 `straight`, left knee rep 1 before its slip):
  knee L −3.1605 (was −2.7813), R −3.1497 (−2.9549); ankle L +1.6442 (+1.6013),
  R +1.6690 (+1.6015). Written with `calibrate_joints.write_calib` (merge, raw stops
  recomputed from the stored zero), not by hand. The far stops (knee hi, ankle lo) stay:
  with the new knee lo, the knees' full ranges agree (L 4.865, R 4.885 rad), with the
  old ones they didn't (4.486 / 4.690). So Nov 5 most likely didn't reach the metal at
  the fold; the right knee now also agrees with the URDF's −3.14. Bands now knee
  [−3.06 / −3.05, …], ankle […, +1.544 / +1.569].
- **Only away from the stops** — what guarantees it: `enable` presets each ODrive at
  its measured position (no step), then unparks to stop ± STOP_MARGIN (1.5 s,
  `start_move` from the measured position); every command is clamped to the band; the
  ramp to `home` is monotone (home is far from the sit stops; tested). New
  `test_from_sit_the_odrives_only_move_away_from_their_stops` (fake bus, every
  Set_Input_Pos recorded): calibrate sit, enable, a command 1 rad INTO the stops, a ramp
  to home. Each setpoint stays on the away side, the unpark is monotone, then nothing
  re-enters the margin. Mutations checked: no clamp at all, and unclamped commands
  only (fails: left knee sent 1.0 rad past its stop). Plus resolve_pose and sit-config
  tests. Suite: 313 passed, 1 known failure (joint-order guard), 1 skip.
- **Smoke test on the robot** (motor_service started by me, status only, stopped):
  offers `sit` and `straight`, the new bands; nothing calibrated or enabled.
- **Not covered:** calibrating at the wrong pose (e.g. `sit` while the legs hang)
  shifts the frame by ~3 rad and the band no longer protects the far stops. The
  prompt says what to do; the check after: legs hanging straight read ~0. And a
  transmission slip after calibrating (left knee) is invisible to the software.
- **Next (user):** gantry: knees/ankles pressed against the stops,
  `dodo_startup.py --pose home --ramp 5` (calibrates `sit`), check the hang-straight
  readings, the ramp to `home`, and the park back. Then the floor stand as before
  (its flags were tuned in the `straight` frame; the sit frame should match it to a
  few hundredths).

### 2026-11-26 (f) — the right knee's limits: `odrive_config.py limits`, dry run
- **User:** why do the knees' torque limits differ, and can't both have enough? It's
  the drives' saved settings, not the hardware: all four are ODrive Micros with the same
  motor constants. Agreed: prepare the change as a dry run, write in RAM first, save
  after a good test.
- **New `tools/odrive_config.py limits --drive D --like R [--write | --save]`:** copies
  only `LIMIT_KEYS` (motor/inverter current, torque_soft, DC/regen current, I_bus,
  bus-voltage trips, vel_limit(+tolerance)) from R (drive or backup .json) onto D.
  Never the node id, calibration results, index/encoder setup, gains or CAN rates. Shows
  the joint's torque caps before/after (current, torque_soft_max, velocity loop at
  motor_service's kd) and every other differing setting (not written). `--write` = RAM
  only, `--save` = keep (reboot). `test_odrive_config.py` (16 pass), README.
- **Dry run on the robot** (motor_service stopped; reads only), right knee
  396A347A3331 (node 7, fw 0.6.12) vs the left knee **396B34533331** (node 3, fw 0.6.11:
  not the 336437783432 of 11-13, so the board was swapped again since):

  | setting | right knee now | → left knee |
  |---|---|---|
  | motor current_soft_max / hard_max | 3 / 4.4 A | 10 / 18 A (inverter 7 / 7.9 A on both) |
  | dc_max_positive_current | 2.5 A | 2000 |
  | dc_max_negative_current | −inf | −2000 (both effectively unlimited) |
  | dc_bus_overvoltage / undervoltage trip | 25 / 20 V | 30 / 6 V |
  | vel_limit (tolerance) | 18 (1.111) | 100 (1.2) |
  | **joint torque cap** (kd 0.8) | **2.12 Nm** (current; vel loop 3.53) | **4.94 Nm** (current) |

  Also different, not written: the right knee's encoder index (use_index_gpio, gpio4
  mode, a valid index_offset), `enable_overspeed_error` on, CAN iq/powers/error/bus-
  voltage messages off and heartbeat 10 ms, calibration current 3 A / max voltage 2 V,
  trap_traj limits (unused).
- **Backups** `setup/odrive_config/lower_leg_{left,right}_*.json` (2026-11-26): the right
  knee's original limits, to undo with `limits --drive 7 --like <its file> --save`.
  The ankles' backups were re-read too but kept at 11-13: the only differences were
  session values (gains motor_service sets, this power-up's calibration results).
- **Floor stand, same session** (calibrated `straight`; `dodo_startup.py --pose home
  --stance 0.1 --legs-back 0.2 --squat 0.175 --ramp 5`; unknown whether the `--write`
  ran): stands, no faults. Knees hold **1.35 (L) / 1.19 (R) Nm** at 0.027 / 0.024 rad
  sag (= kp 50 × sag: gains and torque units check out), ankles −0.1 / −0.23 Nm, hip
  roll L +0.91 / R −0.06 Nm (weight more on one side?). **Under the right knee's old
  2.12 Nm cap, so this stand can't show the change.** The test that can:
  `pd_push_test.py --joint lower_leg_right` on the gantry (plateau ~2.1 Nm at 3 A, up
  to ~4.9 Nm after), the left knee as the control.
- **User: the `--write` had run** (RAM) before that stand. The robot leans slightly to
  its LEFT (< 1°), which fits the hip roll torques. **Push test on the gantry: both
  knees hold well over 4 Nm**, so the right knee's new limits work (was 2.12 Nm).
  Not saved yet: a power-off brings back 3 A / 25 V / vel_limit 18.
- **Next:** `limits --drive 7 --like 3 --save` (robot supported, motor_service
  stopped; the drive reboots, so `odrive_calibrate` + `calibrate` after). Then update
  `fleet_config` (OD_JOINTS vel_limit 18 → 100, the 3 A comments), README *Status* and
  §2 step 6. Then `--save`, and
  `fleet_config.OD_JOINTS` vel_limit 18 → 100 and the 3 A comments (fleet_config,
  §2 step 6). Copying the 6 V undervoltage trip is a choice: it matches the other three
  (a sagging supply then hits all four drives alike, not the right knee alone).

### 2026-11-26 (e) — a SITTING reference pose: first demonstration on the gantry
- **User:** switch the per-session ODrive reference pose from `straight` (set by eye)
  to sitting: knees and ankles pressed against their stops by hand, which should give
  the same zero every time. Later, a hardcoded stand-up from it (before velocity
  policies); gantry first. Today's flow stays: gantry → `home` in the air → placed on
  the floor by hand. **Requirement: from the stops, the ODrives may only be driven
  AWAY from them.**
- **Demonstration** (motor_service running, disabled, calibrated `straight` this
  session; `motor_states` recorded passively at 20 Hz; 3 reps per leg; ankle folded
  first, then the knee; between reps the legs were only moved back roughly, not to
  `straight`). Plateaus [rad, today's `straight` frame] vs `joint_calib.py`'s stops:

  | joint | reached at the stop | joint_calib stop | URDF limit |
  |---|---|---|---|
  | knee R | −3.146 … −3.160 (6 plateaus) | −2.955 | −3.14 |
  | knee L | rep 1 −3.157/−3.164, reps 2–3 −3.369/−3.449, −3.434/−3.447 | −2.781 | −3.14 |
  | ankle R | +1.659 … +1.675 | +1.602 | +1.57 |
  | ankle L | +1.641 … +1.671 | +1.601 | +1.57 |

  The right knee and both ankles repeat to ~0.02 rad, so sitting is repeatable there.
  But today's `straight` and Nov 5's (the frame the stops were measured in) disagree
  by 0.04–0.07 rad at the ankles and 0.2 rad at the right knee. **The LEFT knee doesn't
  repeat:** rep 1 stopped 0.28 rad short of reps 2–3 (which agree to 0.002), and its
  reading is 0.4–0.67 rad past its Nov 5 stop (more than any by-eye error).
- **Second test, same session: the left knee's transmission SLIPPED.** Legs hung
  straight again: right knee +0.024 (session start −0.020), **left knee −0.31**
  (session start −0.014). The stops, light vs firm push, ×3: left −3.431/−3.430/−3.431,
  right −3.147/−3.150 (ankles +1.641…+1.644 / +1.669). So from straight to the stop is
  3.15 (R), 3.15 (L rep 1) and 3.12 (L now) rad: the left knee's motor-to-joint relation
  moved ~0.29 rad (~1.2 motor turns) once, during rep 2 (t ≈ 219.7–221.1 s: the reading
  ran 0.29 past rep 1's stop in two smooth pushes), and stayed there. Something between
  the motor encoder and the shank slips under hand handling (belt tension or a pulley
  set screw?): the left leg was opened for the 11-12/13 repairs. Check that mechanically.
  **Sitting itself is very repeatable:** at a stop the knees repeat to 0.003 rad and show
  no light/firm difference (no compliance). The robot can't see a slip (one encoder, on
  the motor). One made after `calibrate` and reading > 0.1 rad too far OUT of the stop
  puts the command band inside the real stop. Cheap check every session: back at `sit`
  before disabling, the knees/ankles must read their stop values to ~0.01.
- **The demo latched an e-stop** while disabled: `lower_leg_right position -3.056 rad
  past its measured stops [-2.955,+1.735] (+0.1 rad)`. The overtravel check runs while
  disabled too. `dodo_ctl estop_reset` before the next enable.
- **Damiao positions in `motor_states` are stale while disabled** (`status`:
  feedback_age 316 s): nothing polls the hips then, so the demo has no thigh angles.
  `enable` re-reads them after its limp probe, so it doesn't hold stale targets.
- **Design (not implemented yet):** `sit`'s knee/ankle angles must BE the stops that
  the command band and the overtravel check use, so derive them from joint_calib's
  `sim_lo`/`sim_hi` rather than copying numbers. Calibrating at `straight` and then
  reaching −3.15 at a stop measured as −2.955 is exactly today's e-stop. Moving away
  from the stops already holds by construction: `enable` presets each ODrive to its
  measured position, then unparks to stop + 0.1 rad over 1.5 s (`start_move` from the
  measured position). Every later command is clamped to the band, `dodo_startup`'s
  ramp to `home` is monotone (knees up from lo, ankles down from hi), and the park
  ends 0.1 rad short of the stops. To add: a fake-bus test of exactly that sequence.
  This only holds if the stop itself repeats, hence the left-knee test first.
- **Standing up from the floor (model, quasi-static,** feet flat, COM over the sole
  centres, Mg/2 per foot): knee torque per leg, peaking in the crouch:

  | COM shift | knee −2.75 | −2.36 | −1.97 | −0.99 (≈ `home`) |
  |---|---|---|---|---|
  | CAD (0) | 4.66 | 4.33 | 3.86 | 2.16 |
  | −60 mm | 3.47 | 3.47 | 3.08 | 1.44 |
  | −80 mm (log (d)) | 2.75 | 3.07 | 2.77 | 1.18 |

  Ankles 0.31 Nm. From the fully folded sit (knee ≈ −3.1) no thigh angle puts the COM
  over the feet, so a floor stand-up starts from a partial crouch or rocks forward.
  The right knee's 2.1 Nm (3 A) can't do it; at the others' 4.9 Nm it's ~1.6× margin
  at −80 mm (quasi-static only; `tau = qfrc_bias − Σ Jᵀ F` with the ground force under
  the COM, a scratch script, not in the repo).

### 2026-11-26 (d) — the COM offset is the robot's own: ~80 mm behind the CAD model (model estimate)
- **User:** replugging the Nicla's USB fixed the IMU (log (c)). Lifting the cable bundle
  during the PD stand tipped the robot only slightly forwards, so the tether is a small
  part of it. The rest is the robot itself.
- **Model, PD stand dropped from rest onto the floor** (scene.xml, fleet_config gains,
  drive torque limits, 4 s). Whole-robot COM shifted along body −x through the `body`
  link's ipos:

  | pose (dodo_startup) | stands for a COM shift of |
  |---|---|
  | `home` | 0 … −30 mm (the robot tips over backwards: it's behind that) |
  | `--stance 0.1 --legs-back 0.2 --squat 0.175` | −60 … −90 mm |
  | `--stance 0.1 --legs-back 0.25 --squat 0.2` (current) | −70 … −100 mm |

  The robot stood in both of the last two, so **~−80 mm (−70 … −90)**. That holds if
  the joint zeros are right.
- **Ruling out joint zeros:** in the current pose, the CAD COM would stand only with
  both ankles 13–16° more toe-down than commanded, and the body would then stand
  9–14° nose-UP. A real COM offset stands at +1…+4° nose-down (−100 … −70 mm). Check:
  while dodo_startup holds that pose (no imu_service), run `imu_locate.py level`, plus
  a phone level on a flat body face. The phone level also settles the IMU's ~3° pitch
  question (§2).
- **Measure it finer:** the static ankle torques in that pose (`dodo_ctl status`,
  sum of both ankles, sim sign convention): model +1.40 / +0.66 / −0.10 / −0.82 Nm at
  −70 / −80 / −90 / −100 mm, so ~0.75 Nm per 10 mm. Weigh the robot (the CAD says
  4.72 kg).
- **Where it can come from:** not added mass. Moving the COM 80 mm back would take
  1 kg at 0.46 m behind it, or 0.5 kg at 0.84 m. So the existing mass sits
  differently. Matched on the `body` link alone (3.31 of 4.72 kg), its COM would have
  to be at x ≈ −74 mm instead of the CAD's +40 mm (its box spans −115 … +155 mm). A
  uniform-density CAD inertial over a light, printed front would do that: ask who
  made the model how the inertials were computed. Also check the feet: in the model
  the sole runs from 34 mm behind the ankle axis to 61 mm in front of it.
- **Consequence for the policy: retrain.** The policy tolerates ~30 mm (log (b)). Fix
  the model in dodo_assets (PR; Shafeef trains from it). That replaces the 11-25
  "don't edit the CAD body's inertial" proposal, which assumed the tether. Re-find the
  default pose in the corrected model (`home` tips over backwards there too), check it
  on the robot with dodo_startup, then fold it into the pending gait-switch retrain.
  sim_service, sim2sim and test_mjlab_policy follow from dodo_assets by themselves.
- **Measured (user, standing in `--stance 0.1 --legs-back 0.2 --squat 0.175`,
  `dodo_ctl status`):** the body is level within 1° (phone on the top face). Joint
  zeros are ruled out: they would put it 9–14° nose-up.
  - Ankles: −0.09 / −0.27 Nm, sum −0.36.
  - Knees: 1.51 / 1.34, sum 2.85.
  - Hip pitch: −0.13 / −0.16.
  - Hip roll: L +0.91, R −0.06.
  - Every ODrive's `torque_nm` = kp × `err_rad`. ~~So the torque units are right~~:
    wrong, see the 2026-12-01 log (it doesn't check the torque constant).

  Model in that pose (measured angles):

  | whole-robot COM shift | ankle sum | knee sum | body pitch |
  |---|---|---|---|
  | −70 mm | +0.41 Nm | 4.06 Nm | +2.1° |
  | −80 mm | −0.38 Nm | 3.40 Nm | +0.7° |
  | −85 mm | −0.73 Nm | 3.09 Nm | +0.1° |
  | −90 mm | −1.15 Nm | 2.74 Nm | −0.6° |

  So **≈ −80 mm** at the CAD's 4.72 kg, from the stand windows, the level body and the
  ankle torques (~~independent~~: the last two aren't, and the robot weighs ~2.7 kg, see
  the 2026-12-01 log). The knees read ~16 % under the model at −80. That's either
  friction or a lighter robot: mass ×0.9 gives 3.04 Nm. **Weigh it.**
  - The Damiao readings can't locate the mass. The model needs ±1.65 Nm at each hip
    roll in this stance, but the right hip roll holds with 0.0003 rad of error: the
    gearbox friction carries it. So hip pitch (−0.29 vs the model's −2.4) says
    nothing.
  - Geometry check with a ruler while it stands, from the heel edge horizontally,
    heights above the floor. Model: ankle axis +34 mm @ 49 mm; knee axis −50 mm @
    230 mm (behind the heel); hip pitch axis +87 mm @ 375 mm (just over the toe tip,
    95 mm). If these match, the error is the mass distribution. If the robot is also
    much lighter than 4.72 kg, suspect solid-density printed parts in the CAD.

### 2026-11-26 (c) — first policy run on the robot stopped by the IMU: the Nicla is in a reboot loop
- **User, on the robot:** `run_policy.py --backend zmq --policy …dodo_velocity… --command
  0 0 0 --hold-until-enter` ramped to `home` (13:14). During the hold it died: `imu
  stale (0.26s > 0.25s)`. Then motor_service's watchdog e-stopped, because a crash in
  the hold skips run_policy's `finally`/`env.close()`, so no clean disable. imu_service
  had logged `100 unparsable or empty IMU replies in the last 5 s`, with 99.7 %
  overruns. Since then imu_service, imu_sniff and visualize_hardware all get `no IMU
  response`.
- **Diagnosis (raw serial, 20 s at 921600 with an `L` every 2.5 s):** nothing holds the
  port, and the Nicla is **rebooting over and over**. `READY` (the boot banner) came at
  2.4, 7.5 and 17.4 s. It answered `L` once or twice right after each boot (valid
  data, plus one all-zero line just after boot), then nothing until the next reboot.
  The USB device has not re-enumerated since the PC booted (udev
  `USEC_INITIALIZED`), so the bridge kept its power: only the nRF52 target resets
  (crash/hang plus reset, or the BHI260 in a bad state). USB autosuspend is off.
  Nothing uses the CMSIS-DAP HID interface.
- **Next:** unplug the Nicla's USB for ~10 s (a cold reset, including the BHI260), then
  `imu_check.py`. If it still loops: another cable or port straight into the PC, and
  check the connector on the robot. Then reflash v2 (`firmware/README.md`; arduino-cli
  is not installed on this machine).
- **COM (log (b)), the plan:** first the cable test (lift the bundle while the PD
  stand holds), then route the cables to the gantry and re-find the stand. Any offset
  left over (measured, not guessed) goes into the gait-switch retrain below as the
  nominal COM, keeping its ±3 cm DR around it.

### 2026-11-26 — gait switch (stand still vs step in place), more DR, mild observation noise
- **User:** is the Dodo policy using the G1's gait-phase reward? The phase should be in
  the observation. A clock held at 0 should mean no stepping in place; a running clock
  should let it step in place or walk. Add domain randomization as event terms and
  mild observation noise.
- **Before:** yes, the G1's `foot_gait` (0.6 s, legs half a period apart, 56 % stance,
  weight 1.0) and the `phase` observation were there. Both were tied to the command:
  the clock read (0, 0) when |(vx, vy, wz)| < 0.1, and the gait rewards only applied
  when |v_xy| + |w_z| > 0.1. A zero command therefore always meant standing (the clock
  at 0, plus `stand_still` and the tight standing posture), and stepping in place was
  impossible to ask for.
- **Changed in `unitree_rl_mjlab`** (still uncommitted, like the rest of the Dodo task):
  - `mdp.GaitVelocityCommand` (`src/tasks/velocity/mdp/gait_command.py`): the
    velocity command plus a per-env `step_in_place` switch. The gait is on when the
    switch is on or |v_xy| + |w_z| > 0.1.
    - Gait on: the `phase` clock runs, and `foot_gait`, air time, clearance, slip and
      soft landing apply, plus the walking posture tolerance.
    - Gait off: the clock reads (0, 0), and `stand_still` and the standing posture apply.
    - Sampled at every resample: 20 % zero commands (was 10 %), half of them with the
      switch on. On the G1 (mjlab's plain command) every term keeps its original rule.
    - Play: a "Step in place" checkbox next to the velocity sliders.
  - DR events added: leg link mass/inertia ×0.90–1.11 (`dr.pseudo_inertia`), joint
    friction 0–0.1 Nm, damping 0.005–0.05, armature ×0.5–2 (scene.xml's 0.005 is a
    placeholder), IMU mounting tilt ±2° roll/pitch (`dr.site_quat` on the IMU site;
    the actor's gravity now reads in that frame, `mdp.imu_projected_gravity`, so it
    tilts together with the gyro; same term name, same contract), knee/ankle torque
    limits ×0.95–1.05 on top of the curriculum stage (inside
    `actuator_effort_stages`, so the two don't overwrite each other), initial joints
    ±0.03 rad / ±0.2 rad/s, base velocity ±0.1 m/s. Kept: friction, COM, payload,
    encoder bias, PD gains, pushes, latency.
  - Observation noise (actor), now Dodo-scaled and mild: gyro ±0.1 rad/s, gravity
    ±0.03, joints ±0.01 rad, joint velocity ±0.5 rad/s. The 2026-11-25 run used the
    G1's 0.2 / 0.05 / 0.01 / 1.5. Command, clock and last action stay exact.
  - Export metadata: `phase_gate` = `gait_switch` (no key = `command`, the 2026-11-25
    rule). `scripts/eval_dodo.py`: schedule entries `t:vx,vy,wz,step`; a default
    schedule with step in place from standing and from walking; a steps/s column.
- **Changed here:** `rl_env` (`PolicyContract.phase_gate`/`can_step_in_place`,
  `gait_on()`, `Env.set_step_in_place`, refused for a policy without the switch),
  `run_policy.py` (`--step-in-place`; schedule `t:vx,vy,wz[,step]`; the log says
  standing still / stepping in place), `tools/sim2sim.py` (the same schedule, the
  gait default schedule for a switch policy, Home toggles stepping in `--teleop`, a
  steps/s column), `sim_service` (counts foot touchdowns while enabled:
  `status.sim.while_enabled.touchdowns`). Tests: +4 (gait gate, the switch in the
  observation, the refusal, step rates in the sim2sim run).
- **Checked:**
  - Training sim, 32 envs: the clock is (0, 0) only with the gait off. `foot_gait` and
    air time are 0, and `stand_still` is nonzero, only when standing. Every DR term
    varies per env.
  - A 6-iteration smoke run (256 envs) trains and exports with `phase_gate=gait_switch`.
  - Through the deploy stack, on a scratch copy of the 2026-11-25 policy relabelled
    `gait_switch` (a plumbing test, not for the robot):
    | segment | steps/s | drift |
    |---|---|---|
    | stand | 0.0 | — |
    | step in place | 3.2 | 0.02 m/s |
    | walk | 3.6 | — |
    | step in place, after walking | 3.2 | — |
    | stand | 0.0 | — |

    Nothing would trip. The old network was never trained to step in place but
    already does: it ties the clock to stepping.
- **Not done:** the training run. The GPU was busy with another job (a G1 tracking
  fine-tune in `guided-research/mjlab`). Next:
  `python scripts/train.py Dodo-Flat --env.scene.num-envs=2048` (~1 h 45 min alone on
  the GPU), then `scripts/eval_dodo.py`, export, vendor it, `tools/sim2sim.py`. Watch
  for the stand-still collapse of 2026-11-25: the extra DR (knee torque ×0.95, joint
  friction) takes from the knees' small margin.

### 2026-11-26 (b) — before the robot: which policy can stand, and what it tolerates (sim only)
- **User:** run the standing policy on the robot, then `dodo_velocity` at yaw 0.1 (steps
  in place in sim2sim). Can the existing sim2real env do it? Yes: `run_policy.py
  --backend zmq` (README *Bring-up* step 8). Nothing was commanded on the robot. All
  runs below used private ports (sim2sim's `isolate_ports`), because motor_service was
  live.
- **The S26 stand policy (`policies/dodo_stand/2026-06-30_18-44-06`) must not run on
  the robot.** It was trained at kp 32 / kd 3 on every joint, 9 Nm knees, no DR. On
  `sim_service --scene` with the robot's gains (fleet_config 150/1.5, 50/0.8) it falls
  in 1.0 s, joints at 20–53 rad/s (e-stop 5.4). With `--kp 32 … --kd 3 …` it stands
  20 s (from `home`). From `straight` on the floor, 32/3 collapses during the ramp. So
  it's the gains: motor_service can't apply 32/3 (`gains scale=` scales kd by √s).
  **The standing test is `dodo_velocity` at command 0.**
- **`dodo_velocity` vs the robot's known deviations** (sim2sim, floor start in `home`,
  schedule `0:0,0,0; 8:0,0,0.1`, 20 s). The COM is shifted along body −x through the
  `body` link's ipos (×4.72/3.31 kg). The right knee is clamped through
  `DRIVE_TORQUE_LIMIT_NM`. Both are scratch wrappers around sim_service and sim2sim,
  not in the repo.

  | case | stand (cmd 0) | yaw 0.1 |
  |---|---|---|
  | nominal | still | steps in place, 3.4 steps/s |
  | COM −30 mm | still | in place, drifts −0.07 m/s |
  | COM −40 mm | walks backwards −0.29 m/s, turns | −0.13 m/s; nothing trips |
  | COM −50 mm | backwards −0.38 m/s | −0.63 m/s; foot_right 5.8 rad/s → **e-stop** |
  | COM −70 mm | **falls in 1.4 s**, 6 joints over-speed | — |
  | right knee 2.1 Nm (its 3 A) | **falls in 0.8 s** | — |
  | right knee 3.0 Nm | still | steps in place |

  With PD `home` held before the policy (`--ramp 1 --hold 0.5`), COM ≥ −50 mm and the
  2.1 Nm knee already fall during the hold. Those runs started the policy at once
  (`--ramp 0 --hold 0`).
- **So, before a floor test:** (1) the right knee's current limit (§2 step 6), if still
  3 A; (2) the COM: the robot's 50–90 mm (log 11-25 (b), most likely the tether) is past
  what this policy handles (~30 mm, its ±3 cm DR). Route the cables to the gantry, then
  check that PD `home` stands on the floor without `--legs-back`. Until then, run it
  only on the gantry with the ropes carrying part of the weight: press Enter at first
  foot contact, not after a full lowering (PD `home` tips over backwards). Also the
  IMU's ~3° pitch question (§2): a gravity bias makes the policy lean, like a COM shift.

### 2026-11-26 — `tools/sim2sim.py --teleop`: arrow keys in the viewer set the command
- **User:** sim2sim doesn't show the MuJoCo viewer; wants the arrow keys to set the
  velocity command.
- The viewer was never broken: it is `sim_service`'s, opened only with `--render`
  (the sim2sim default is headless).
- `--teleop` opens it and takes (vx, vy, wz) from keys pressed in its window until the
  window closes or Ctrl+C: Up/Down vx ±0.1, Left/Right wz ±0.2, Delete/PageDown
  vy ±0.1, End stops; clamped to the contract's `command_ranges`. MuJoCo's viewer
  reports presses (plus key repeat), never releases, so each press is a step, not
  hold-to-move. The plumbing: `sim_service` passes `key_callback` to
  `launch_passive` and serves the queue on a new sim-only ctl verb `keys`; sim2sim
  polls it every 50 Hz tick. With `--render` the camera tracks `body` now.
- sim_service now runs in its own session: Ctrl+C stops only sim2sim, which disables,
  reports and ends the sim. The run ends only when sim_service has exited (window
  closed); a slow `keys` reply counts as no keys.
- Checked: scripted presses (3× Up, 3× Left, End) walked 0.26 m/s at 0.3 and turned
  0.30 rad/s at 0.6; Ctrl+C and sim exit each end with a report and no leftover
  process; `test_mjlab_policy.py::test_sim2sim_teleop_keys` added. Full suite:
  295 pass, the known `test_behavior_wrong_order_falls`, and one
  `test_motor_watchdog` timing flake (passes alone). Not tried with real key presses
  in the window on my side (no X input tool here).
- Untouched, worth knowing: with the viewer open, sim_service's 1 kHz loop overruns
  ~1 % with up to ~20 ms late ticks (viewer.sync). That's fine for watching, but
  report numbers from headless runs.

### 2026-11-25 (c) — an mjlab walking policy (unitree_rl_mjlab `Dodo-Flat`), through this stack in sim
- **User:** train a locomotion policy with Unitree's gait style in
  [`unitree_rl_mjlab`](https://github.com/unitreerobotics/unitree_rl_mjlab) (mjlab) on
  `dodo_assets`' model, 2048 envs; test the exported ONNX in this repo's sim2sim, with
  the models consistent and the control structure of `dodo_startup.py --pose home --ramp 5`.
  (Isaac Lab's `unitree_rl_lab` was the first ask; switched to mjlab. Isaac Lab isn't
  installed here.)
- **Training repo:** `/home/dodo/git/unitree_rl_mjlab`, clone of upstream, changes not
  committed (the user's call where they go). Setup, task and numbers: its README
  *1b. Dodo*. Model from `../dodo_assets` (no copy); gains fleet_config's, torque limits
  the drives' (new `fleet_config.DRIVE_TORQUE_LIMIT_NM`), armature 0.005, physics 2 ms,
  policy 50 Hz, default pose `home`, obs without base_lin_vel (deployable), gait clock
  0.6 s + `foot_gait` (the G1's), 0-8 ms command latency, DR (friction, COM ±3/2/2 cm,
  payload −0.2…+0.5 kg, encoder bias ±0.03 rad, PD gains ±20 %, pushes), penalties
  keeping joint speed < 4.5 rad/s and hip PD torque < 18 Nm (motor_service trips at
  5.4 rad/s / 21.6 Nm).
- **What it took (dead ends, don't repeat):**
  - The G1 recipe as is (action scale 0.25 rad, the G1's reward weights): the policy
    settled into STANDING still within ~400 iterations (action std 1.0 -> 0.1).
    0.25 rad of exploration noise asks the stiff joints for 1.4-2.6x their torque limit.
  - Per-joint action scale (0.55 x effort/kp: hips 0.099, knees 0.054, ankles 0.061
    rad), a tighter velocity kernel (std 0.25), gait reward weight 1.0, half the
    posture weight, a feet-air-time reward: still standing at 4.9 Nm knees.
  - **The knees are the limit.** Static single support in `home` needs ~4.3 Nm at the
    stance knee (it sits ~9.4 cm behind the line through the centre of pressure; 4.72 kg)
    against the drives' 4.9 Nm: lifting a foot overloads it and the robot sinks
    (`base_too_low` terminations), so the policy learns not to step. The same config with
    the URDF's 9 Nm knees/ankles lifted its feet 3x as much and walked by iteration 200
    (0.13 m/s at a 0.3 command, in the training sim).
  - So `Dodo-Flat` trains with a torque curriculum: knees/ankles 9 Nm until iteration
    1000, annealed to the drives' 4.9/5.5 Nm by iteration 2200, the drives from there on.
    The model, the exported contract, play and sim2sim all use the real limits.
  - Training run: `unitree_rl_mjlab/logs/rsl_rl/dodo_velocity/2026-11-25_14-19-39`
    (2048 envs, 4000 iterations, 1 h 46 min); vendored: its last checkpoint (`model_3999`)
    in `policies/dodo_velocity/2026-11-25_14-19-39/` (`exported/policy.onnx` +
    `params/`). At iteration 1000 it walked at 7.5 Nm but fell at the real limits;
    after the anneal it walks at them.
- **Result, through this stack** (`tools/sim2sim.py`, floor start: `straight` → 5 s
  ramp → `home` → hold 2 s → policy; mean per segment after its first second):

  | command (vx, vy, wz) | sim2sim | training sim (mjlab, 2 ms) | +10 ms latency, 2 % drops |
  |---|---|---|---|
  | stand | 0.00 | 0.00 | 0.00 |
  | 0.3 m/s forward | 0.29 | 0.28 | 0.23 |
  | 0.5 m/s forward | 0.45 | 0.44 | 0.34 |
  | 0.6 rad/s turn | 0.16 | 0.17 | 0.24 |
  | 0.2 m/s sideways | 0.14 | 0.15 | 0.12 |
  | −0.2 m/s backward | −0.17 | −0.16 | −0.12 |
  | stop | 0.00 | 0.00 | −0.01 |

  - No falls; tilt ≤ 5.8°; the base rises from 0.412 to ~0.447 m while walking (the
    policy straightens its legs: the knees are at their 4.9 Nm most of a stride).
    Peaks under the policy: joint speed 3.4 rad/s, hip torque 7.5 Nm: nothing would
    trip. `--gantry` (hang, ramp in the air, lower, release, walk) gives the same.
  - **Consistency:** the same checkpoint in the training sim at 1 ms (sim_service's
    step) tracks identically to 2 ms; the scene model's pushed PD stand differs by
    0.23 mm / 0.06° between 2 and 1 ms, and not at all with 10/20 vs 100/50 solver
    iterations. So sim2sim ≈ training sim: the transfer gap left is the robot's.
  - **Weak turning:** about a third of the commanded yaw rate (no hip yaw: it turns by
    stepping). In training and sim2sim alike.
  - **Over-speed risk:** under the training randomization + latency (64 robots, 29 s
    each), 2 robots once exceeded motor_service's 5.4 rad/s e-stop (0.002 % of steps,
    a single step each; peaks 5.9 rad/s, knees/hips). The nominal model never got
    above 3.4. On the robot that one step would e-stop it: watch `--hold-until-enter`
    runs, and consider whether the 0.9 × 6 rad/s threshold is the right one (the URDF's
    6 rad/s is a nominal number) or train with a stricter speed penalty.
- **This repo:**
  - `rl_env.PolicyContract`: the policy's contract, read from the mjlab `policy.onnx`
    metadata (joint names/order, `home`, per-joint action scale, obs names/dims/scales,
    clock period, gains, effort limits, armature, trained command ranges, dodo_assets
    commit) or, for the S26 policies, the old constants (unchanged behaviour). `Env`
    owns the gait clock (`gait_phase`, mjlab's formula) and clamps commands to the
    trained ranges.
  - `ZmqEnv`: joints mapped by name from the contract (mjlab order is right-leg-first);
    the startup ramp now starts from the service's HELD targets (`status` `target_rad`)
    like `dodo_startup`, and refuses a default pose outside the command band;
    `hold_default_pose()` (dodo_startup's hold); peak |vel|/|torque| per joint.
  - `run_policy.py`: contract from the ONNX by itself; `--schedule "t:vx,vy,wz; ..."`;
    `--hold S` / `--hold-until-enter` after the ramp (robot procedure: ramp in the air,
    lower, Enter); end report against motor_service's trip limits.
  - `sim_service --scene`: actuators clamped to `DRIVE_TORQUE_LIMIT_NM` (knees 4.9,
    ankles 5.5 instead of the URDF's 9) and no scene.xml ctrlrange clamp (only the
    command band, like motor_service); peaks per joint in `status` `while_enabled`.
    The PD stand tests are unaffected (its knee needs 2.9 Nm).
  - `tools/sim2sim.py`: one command, private ports: sim_service --scene → enable →
    5 s ramp to `home` → hold (`--gantry`: lower until the feet carry it, release) →
    policy with a command schedule → report (tracking per segment, tilt, height,
    peak speed/torque vs trip limits), exit 1 on fall/trip.
  - `test_mjlab_policy.py`: contract vs fleet_config/dodo_assets, training model
    (`params/model_summary.json`) vs sim_service's scene model field by field
    (accepted: 2 vs 1 ms step, solver iterations 10/20 vs 100/50, foot priority),
    runtime obs assembly/clock/clamping, runner, and the sim2sim run (stand, walk,
    turn, no trip).
  - `policies/dodo_velocity/2026-11-25_14-19-39/`: the vendored policy (README there).
- **Suite:** before this work 278 passed, 1 known failure, 1 skip; now 295 passed, the
  same known failure, 1 skip (`test_mjlab_policy.py` adds 17, incl. the real-time
  sim2sim run, ~25 s).
- **Before the robot (not done):** the right knee's 3 A limit (§2 step 6) — the policy
  is trained for 4.9 Nm at both knees; the COM offset of the real robot (log (b)): the
  policy has ±3 cm COM randomization, the tether pull was 5-9 cm; walking needs the
  cables off the robot or routed to the gantry; first the stand (command 0) on the
  gantry with `--hold-until-enter`.

### 2026-11-25 (b) — the robot stands on the floor: `--stance 0.1 --legs-back 0.2 --squat 0.175`
- **User:** stable on the floor with
  `python3 tools/dodo_startup.py --pose home --stance 0.1 --legs-back 0.2 --squat 0.175 --ramp 5`
  (the rest of the bring-up as in the entry below).
- **Joint targets:**
  - hip_left +0.100, hip_right −0.100
  - upper_leg_* +0.825, lower_leg_* −1.350, foot_* +0.525
  - All inside the command bands. The pitch sum is 0: soles parallel to the body, but
    rolled 5.7° onto their inner edges by the stance.
  - The base is ~4.5 cm lower than in `home` (model: 0.365 vs 0.412 m).
- **What it says about the robot (model, as in the entry below):**
  - In the CAD model this pose puts the COM 105 mm in front of the heel, past the
    95 mm toe, so the sim tips forwards in it. Of that, the squat moves it −5.5 mm, the
    stance 0.
  - The model stands in this pose only with its COM moved back 50–90 mm (`home` tipping
    over already said ≥ 35). **The robot's COM sits ~50–90 mm further back over its
    feet than the CAD model's**, ~65–70 mm if this stand is centred.
  - The model at that offset needs: knee 2.0–2.4 Nm (the right knee's 3 A cap is
    2.1 Nm, if unchanged: §2), ankle < 0.7, hip roll 1.6 (the stance), hip pitch ≤ 1.
- **Which cause: the body's pitch while it stands tells them apart.**
  - Mass or a cable pull, joint angles right: the model stands in this pose 0–5°
    nose-DOWN (~2° centred).
  - Joint zeros: the ankles alone would have to sit 8–13° more toe-down than
    commanded; the robot then stands 2–10° nose-UP (~7° centred). Knee errors (4 mm/°
    against the ankle's 7) also lean it nose-up.
  - Read it with `visualize_hardware.py` while it stands. It shows the IMU pitch, and
    the model's soles lie flat on its floor only if the zeros are right. The IMU's ~3°
    pitch question (§2) can't hide a 7–9° difference.
  - It matters for the policy either way. A zero error is a joint-angle error the
    policy observes; a mass error is a dynamics mismatch. Tell Shafeef the pose and the
    offset.
- **Likely cause: the tether (user, with a photo).** Power and CAN cables, a CAN adapter
  and the e-stop hang off the back of the body down to the table. That will change
  once a battery and a Jetson (or similar) ride on the robot.
  - Their **weight** can't explain it. 0.4 kg hanging just behind the body moves the
    COM 14 mm, 1 kg 32 mm (model, this pose).
  - A **pull** can. A steady 5–8 N backwards at the back-bottom edge of the body acts
    like a 45–73 mm COM shift. A stiff bundle anchored to the table and the power
    supply pulls like that, and the pull changes as the robot moves.
  - **Check:** while it stands in this pose, lift the cable bundle (or hang it from the
    gantry). If it then tips forwards, it's the cables. Also check the gantry ropes are
    fully slack.
- **For training (proposed to Shafeef, not decided):**
  - Don't train for the tether, and don't put it in the URDF: it isn't part of the robot.
    Route the cables up to the gantry (strain relief on top, near the hip axis, with a
    slack loop) and mount the adapter and e-stop on the body or the gantry. Then
    re-find the stand: what's left is the robot's own offset.
  - Model what rides on the robot as explicit payload parts with weighed masses: CAN
    adapter and e-stop now, battery and Jetson later. Don't edit the CAD body's
    inertial.
  - Randomize COM (±2–3 cm), payload mass and pushes around that nominal.
  - Make sure the policy's default (zero-action) pose stands on the robot.
  - Re-find the stand after every hardware change (~10 min, it's the COM check) and
    record which configuration each policy was trained for.
  - Place the battery and Jetson so the COM sits over the middle of the feet (try the
    placement in sim first).
- Tests: `test_dodo_startup.py` checks this pose stays inside the command bands. Docs:
  README (status, *Bring-up* step 7), `dodo_startup.py` help.

### 2026-11-25 — first PD stand on the floor: `home` tips over backwards; `--legs-back`
- **User, on the robot:** the full bring-up works: ODrive calibration, `calibrate
  straight`, the push tests, gains to 1.0, `dodo_startup.py --pose home --ramp 5` (ramp,
  hold, park back to `straight`). The left knee's sign was corrected after its encoder
  wiring repair (`557587c`). Lowered onto the floor, the robot **immediately falls over
  backwards**. The user suggested a deeper squat, the thighs further back, maybe the
  hips rolled outward.
- **Analysis (MuJoCo, scene.xml, full gains):** the load goes onto the feet over 2 s,
  like the gantry, with the support acting at the whole-robot COM. COM positions are
  measured along the 95 mm sole from the heel edge of `foot_*_collision`.
  - The PD stand holds only while the **rigid** COM sits about 10–65 mm from the heel.
    Rigid means joints at their targets, soles flat. Under load the sag (knees ~0.05 rad)
    carries the COM ~10 mm further forward. Push margins peak at ~40 mm: ~9 N each way
    for 0.1 s.
  - In the model, `home` puts the COM 40 mm from the heel, so it stands: settled 57/38 mm
    heel/toe, 7 N forward / 9 N back. Moved back 30 mm, it still stands with 9 mm to
    spare. **So the real robot's COM sits ≥ ~35 mm further back over its feet than
    the model's.**
  - What moves the rigid COM over the flat feet:
    - **Legs back** (thigh +x, ankle −x): **+3.5 mm per 0.01 rad**.
    - **Squat** (thigh +x, knee −2x, ankle +x): ~0. The hips drop almost straight over
      the ankles (~2 cm per 0.1), and the knees need +0.4 Nm per 0.1.
    - **Hips rolled outward:** nothing fore-aft. Sideways push +1.5 N; the soles tilt
      onto their inner edges (there is no ankle roll).
    - The squat and roll ideas don't address the fall.
  - With the COM X mm further back than the model's, the best legs-back is ≈ X/350 rad
    (X = 30 → 0.075, 55 → 0.15, 80 → 0.225). It stands within ±0.075 rad of that, so
    steps of 0.05 can't jump over the window. Knee torque is ≤ 2.5 Nm anywhere in it,
    1.3–2 Nm at its centre (model `home`: 2.5–2.9).
  - **Candidate causes, none checked yet:**
    - The ODrive "straight" reference, set by eye. Each degree the ankles really sit
      more toe-down than commanded moves the COM 7 mm back; a degree more knee
      extension, 4 mm; hip pitch, 1 mm. ~5° at the ankles alone would do it.
    - The real mass distribution vs CAD (electronics, cables; never weighed).
    - A tether pulling back: ~5 N steady at the top of the body tips the model's `home`
      (2.6 Nm about the heel).
  - Whatever the cause, a policy trained on the CAD model will meet the same offset.
- **Changed: `dodo_startup.py --legs-back / --squat / --stance RAD`.** `adjust_pose`
  applies them on top of `--pose`. Each keeps the soles parallel to the body (per leg,
  pitch sum unchanged), so the body stays level on the floor. The defaults are 0, so
  `home` is unchanged.
  - A target outside the service's command band is **refused before anything moves**
    (`band_rad` from `status`, else `real2sim.command_band`): clamped, it would bend the
    pose.
  - The sim's COM is CAD's, so the sim tips forwards from legs-back ≈ +0.05. Don't
    expect a sim rehearsal to stand with the robot's value.
- **Fixed: `test_sim_scene.py` ran on the default ports.** Its `dodo_startup`
  subprocesses would have reached a `motor_service` on the same machine and enabled the
  real robot (`motor_service` was up while this was written). It now runs every topic
  on a free port (autouse fixture, as in the other ZMQ tests).
- Tests: `test_dodo_startup.py` covers the knobs, the band check, and the COM shifts
  against the model. `test_sim_scene.py`: the knobs reach the service through the CLI
  in the air, and an out-of-band pose is refused with nothing enabled. Suite: 277
  passed, 1 known failure, 1 skip.
- **Next (user at the robot):**
  1. `dodo_startup.py --pose home --legs-back 0.1 --ramp 5`, then lower slowly with the
     ropes just slack.
  2. Still tips back: +0.05 per try. Tips forwards: −0.025.
  3. Once it stands, nudge it gently both ways and centre it, then record the value and
     tell Shafeef.
  4. Meanwhile check the cause: in the air the soles should be parallel to the body.
     Standing (gantry just holding), `visualize_hardware.py` should show the model's
     soles flat on the floor and a 3–4° nose-down lean like the sim.
  - The right knee's 3 A limit (§2 step 6) still stands unless it was changed.

### 2026-11-13 — left knee: new ODrive board came with node id 7, and its encoder counts nothing
- **User:** the old board's phase connector couldn't be saved, so they replaced the left
  knee's ODrive Micro (its USB port is easy to reach, unlike the others'). Phases work.
  In odrivetool its calibration ends `NO_RESPONSE` ("the procedure component did not
  respond as expected"), and nothing that controls over CAN works.
- **Found on can_od:** bus clean (ERROR-ACTIVE, 0 errors), no node 3, and node 7 sent
  **two** heartbeat streams: **the new board came with node id 7**, the right knee's.
  Two drives on one id both obey every command, and node 7's position alternated between
  two encoders. That, plus node 3 missing, is why nothing runs.
- **odrivetool over CAN** (`--can can_od`, odrive 0.6.11) discovers drives by serial and
  reads/writes any setting, with no USB. When I connected to one of the two node-7 drives,
  its claim logic moved that drive to node 0, **until its next power-up** (RAM only,
  nothing saved).
- **Identification. I got it wrong first, and the user's `watch` test corrected it.** I
  guessed that the drive I had moved (396A347A3331, fw 0.6.12, the odd settings) was the
  new board. Moving the joints by hand showed node 0 = **right knee**, 4 = left ankle,
  8 = right ankle; the left knee moved no node's numbers. So:
  - right knee **396A347A3331**, fw 0.6.12, now node 0 (saved id presumably 7). Set up by
    `odrive_can_setup.py` (rates, gains), with encoder index search on (gpio4; the 11-05
    calibration's index search). Motor current 3 A soft / 4.4 A hard, DC +2.5 A, bus trips
    20–25 V, vel_limit 18.
  - **new left knee 336437783432**, fw 0.6.11, node 7. Its settings are the ankles' (10 A,
    no index, vel_limit 100); only pos_gain 60 and a few rates differ. Only the node id is
    wrong.
  - ankles 394434793331 (4) and 394534793331 (8), fw 0.6.11. All four hw 6.2 (Micro),
    INC_ENCODER0 cpr 20000, 12 pole pairs, torque_constant 0.0276 Nm/A.
- **The new board's encoder counts nothing:** `inc_encoder0.raw` = 0 since power-up (the
  ankle 44726, the right knee 43042 from being moved), no errors, config like the ankles.
  No encoder edge ever reached it: the encoder plug/cable/power on the new board. That is
  also the `NO_RESPONSE`: the encoder step turns the motor and sees no counts.
- **Torque limits, read from the drives:** ankles and new left knee: current 7 A
  (inverter) → **4.9 Nm at the knee, 5.5 Nm at the ankle**; vel_limit 100 → no binding
  velocity cap. **The right knee: 3 A → 2.1 Nm, under the 2.9 Nm `home` needs** (its
  vel_limit 18 → velocity cap 3.5 Nm). §2 updated.
- **New: `tools/odrive_config.py`:**
  - `list`: discovery only, no connections; flags duplicate and missing ids.
  - `watch`: encoder position per node, to identify a board by moving its joint.
  - `backup` → `setup/odrive_config/` (for now only the ankles: the knees' ids are wrong).
  - `set-node --serial S --node-id N`: the node id only.
  - `clone --from <node|serial|file> --to S --node-id N`: copies every setting except the
    target's calibration results.
  - Dry run by default. With `--write`: refuses an id another drive has, writes the id
    last (it takes effect at once), saves via CAN Reboot action 1, and checks the drive
    comes back on the new id.
  - Verified on the robot: list, watch, backup, dry runs, and the duplicate refusal.
    `--write` not run yet. `test_odrive_config.py`.
  - README *Replacing an ODrive board*. `odrive_can_joint.PROCEDURE_RESULTS[5]` →
    POLE_PAIR_CPR_MISMATCH (odrive.enums 0.6.11). fleet_config vel_limit: 100, right
    knee 18 (informational).
- **Re-plugging the encoder didn't help** (user): still 0 counts. New `pins --drive D`:
  samples the drive's pin levels over CAN (~2 kHz, get_gpio_states) while the joint is
  turned, and reports toggles and the count. Idle baseline: the right knee's board has
  gpio2/gpio3 high (levels changed between earlier reads, so probably encoder A/B); the new
  board has them low in every read so far (unpowered or unconnected encoder?). Still to run
  with the joints actually turning.
- **Later the same day:** after a power cycle, both knee boards (saved id 7 each)
  showed up at **node 63 (unaddressed)**, and `pins --drive 7/0` found nothing (use
  serials). RAM only, nothing was saved on any drive. The encoder wiring is hard to reach.
  **User's plan:** test the left knee's encoder on the OLD board (its encoder input worked
  on 11-05; phase connector not needed for this; saved id 3, no conflict), and try another
  board. Old board counts → cable/encoder OK → the new board's encoder input is bad. While
  the old board is on the bus: `odrive_config.py backup` = the original left-knee config.
- **Next (user at the robot):**
  1. Fix the new board's encoder connection; `watch` must show node 7 move with the left
     knee.
  2. `odrive_config.py set-node --serial 336437783432 --node-id 3 --write`.
  3. Power-cycle; `list` must show 3, 4, 7, 8, no duplicates.
  4. `odrive_check.py --joint lower_leg_left --repeat 3` with the leg closed.
  5. `backup` (the knees too).
  6. Decide on the right knee's 3 A limit before standing.

### 2026-11-12 — left knee: the motor phase contact is intermittent
- **User:** narrowed it to the left knee's motor phases. Re-seating the phase wires in
  the connector made it work (checked on the board with odrivetool), then it failed
  again once the leg was closed; opened again, `odrive_check.py` passed once and failed
  after wiggling the connector. A contact that fails on wiggling / closing: a worn or
  spread terminal, a poor crimp, a cracked joint, or cable strain from the cover.
- `odrive_check.py --motor-only [--no-wait]`: loops only MOTOR_CALIBRATION (the phase
  R/L measurement at calibration current, no rotation, ~4 s a run) to find the spot
  by wiggling one place at a time. Tested against the fake drives (state 4 handled
  like the full sequence there).
- Recommendation given (not done): locate first; then replace the terminal(s) or,
  better, take the small connector out of the phase path (solder, or a power motor
  connector such as MR30), with strain relief so closing the leg can't pull on it;
  verify with the leg CLOSED (`--repeat`), then the in-air bring-up steps.

### 2026-11-05 (k) — `tools/odrive_check.py`: testing a repaired motor connection
The user asked how to test the left knee's wiring after the repair (continuity alone
found last week's broken CAN lines, but a phase can conduct at milliamps and fail at
amps). README *Checking a knee/ankle motor connection*: power-off phase-to-phase
resistances (balanced, like another motor's, no short to the housing), then
`odrive_check.py` runs that one drive's calibration directly on the bus and logs the
steps, the DC bus current during the motor step (healthy ~0.12 A over ~4.2 s; the
open phase: 0.00 A, failed at 1.6 s), the rotor sweep and the result; `--repeat` to
wiggle the cable between runs, `--compare` a good drive first. It RTR-polls bus V/I,
Iq and Get_Error, which node 7 (that doesn't stream them) answers (checked on the robot,
read-only). Refuses while a ctl service answers. Tested against the fake drives
(`test_odrive_check.py`); not yet run on the robot as a tool (the same procedure as
the 11-05 (j) diagnosis, which was).

### 2026-11-05 (j) — robot: the LEFT KNEE's motor gets no current; the service fixed
- **User:** odrive_calibrate moved only the right leg noticeably, never ended in
  SUCCESS, and the service was always E-STOPPED.
- **Diagnosis (Claude, on the robot; the user had cleared it to run the process):**
  node 3 (`lower_leg_left`) reported `PHASE_RESISTANCE_OUT_OF_RANGE` + CALIBRATION_ERROR
  (0x40000000). Cleared and re-run alone: MOTOR_CALIBRATION, then that failure after
  1.6 s, rotor still, **DC bus current 0.00 A** throughout. The healthy left ankle
  (node 4), same step: 4.2 s at 0.12 A, then a 9.2 s encoder offset scan, SUCCESS. So
  **no current reaches the left knee motor: an open phase** (wires / connector between
  node 3's ODrive and its MN4004; cf. node 7's re-soldered connector, 11-04). Its
  encoder works (positions, the calibration's main pass). **Hardware fix needed.**
- The other three calibrate (measured, each alone): ankles 13.5 s, rotor 0.67 turns =
  8.4° at the ankle, back to the start; right knee (node 7, configured by
  odrive_can_setup.py: it also has an ENCODER_INDEX_SEARCH) 15.4 s, 1.17 turns = 16.4°,
  **ending 0.49 turns = 7° from its start**. Straighten the legs before `calibrate`.
- **Why always e-stopped:** a drive keeps its error latched (heartbeat axis_error) until
  Clear_Errors. motor_service e-stopped on that fault ~1 s after every start, disabled
  or not, and the e-stop's IDLE cancelled any calibration in flight. Confirmed on the
  robot before the fix.
- **Fixes:** a drive fault while the fleet is DISABLED is reported (status, log once),
  not an e-stop; enabled it still e-stops. `enable` refuses with any fault, and while
  any ODrive is busy (calibrating); `calibrate` refuses while one is busy (no joint
  zero mid-motion). `odrive_calibrate` and `estop_reset` send Clear_Errors (0x18)
  first. Error bits decoded (`odrive_can_joint.ODRIVE_ERRORS`, firmware 0.6), and
  PHASE_RESISTANCE_OUT_OF_RANGE says "no current flows: check its phase wires".
- **Checked on the robot through the fixed service:** no e-stop at start (the fault
  listed instead), odrive_calibrate → foot_left, foot_right SUCCESS at 13.8 s,
  lower_leg_right at 16.4 s, lower_leg_left failed at 1.8 s with the hint, nothing
  cancelled, never e-stopped; `enable` refused (joint calibration pending). Stopped
  there: `calibrate pose=straight` needs eyes on the legs.
- **Until the knee is fixed:** the other seven run with `motor_service.py --only
  hip_left,hip_right,upper_leg_left,upper_leg_right,foot_left,lower_leg_right,foot_right`
  (README *Bring-up* step 4): steps 5–6 in the air, the push test on three ODrives.
  Standing (step 7) needs the left knee.
- Tests: the fake drives fail like node 3 (open phase: PHASE_RESISTANCE_OUT_OF_RANGE,
  latched until Clear_Errors) and keep their last result through IDLE-while-IDLE
  (as the real ones did). New: a dead motor neither e-stops nor cancels the others,
  odrive_calibrate clears a latched error, the fleet runs without the dead joint,
  estop_reset clears drive errors, calibrate/enable refused while calibrating.

### 2026-11-05 (i) — robot: the ODrives refused closed loop (NOT_CALIBRATED); fixed
- **User at the robot, bring-up step 5:** with `demo_combined.py` no ODrive joint moved
  (even at --amp 0.95) and the push test read 0 Nm: the knees/ankles were limp.
- **Cause, read passively off can_od afterwards:** all four heartbeats: state IDLE,
  `procedure_result` 14 = NOT_CALIBRATED, axis_error 0 (Get_Error: active_errors 0,
  disarm_reason 0). The drives lose their motor/encoder calibration at every
  power-off (incremental encoders, which is also why their positions read 0 at boot)
  and refuse closed loop until it's redone. WS25's stack must have run it; our tools
  never did. `motor_service` never checked that a drive reached closed loop, so it
  reported "enabled" over four idle drives.
- **Fixes:** `OdriveCanJoint` parses the heartbeat's procedure_result and Get_Error,
  and has `request_calibration()` (FULL_CALIBRATION_SEQUENCE). `motor_service`:
  `enable` waits up to 1 s for every ODrive to REPORT closed loop, else disables
  everything and says why (NOT_CALIBRATED → run odrive_calibrate); an ODrive leaving
  closed loop while enabled is an e-stop; new ctl `odrive_calibrate` (disabled only,
  non-blocking, voids the joint zeros: calibrate pose=straight again); `status` shows
  each drive's state, procedure_result, errors. `dodo_startup.py --odrive-calibrate`,
  `dodo_ctl odrive_calibrate`; sim_service accepts it (no-op). README *Bring-up* step 4.
- **The calibration moves the motors:** motor R/L (a beep), then the encoder offset
  scan turns the rotor a fraction of a turn and back: ~10-15° at the knee/ankle (not
  measured yet). Legs hanging free.
- Tests: the fake drives refuse closed loop until calibrated, like the real ones.
  Enable fails closed (and disables the drives that did close the loop);
  odrive_calibrate → IDLE + SUCCESS → joint zeros void → calibrate → enable works;
  refused while enabled; a drive dropping out e-stops.
- Still unverified on the robot: everything after closed loop (gains over CAN, torque
  units, the vel_limit cap: the push test, §2 step 6).

### 2026-11-05 (h) — `tools/pd_push_test.py`: the ODrives' torque cap without USB
The user prefers not to use the drives' USB ports (they sit badly in the body). So the
cap (§2 step 6) is measured by hand: while motor_service holds a joint, push it slowly
and let `pd_push_test.py` read motor_states.
- **Stiffness** = torque/error at small errors vs the kp the service set: ~1 means the
  CAN gains took and the torque units are right; much stiffer means the drive's own
  gains (WS25's had an integrator) still run, or its torque is already joint-side (at
  ~the gear ratio); negative means an inverted torque sign.
- **Cap:** a torque plateau while the error grows = vel_gain × vel_limit (or the current
  limit), turned into the drive's vel_limit and the cap at full gains, against the
  stand's need. A second push at another gain scale tells the two apart (the velocity
  cap scales with √scale).
- **Fallback, checked in sim:** knee/ankle kd 1.5/2.0/3.0 instead of 0.8 doesn't change
  the stand (0.412 m, 3.8° lean; max 5.5/5.3/4.9° vs 5.8°) and raises the cap at
  vel_limit 10 to 3.7/4.9/7.4 Nm.
- `sim_service` reports kp/kd (and the gain scale) in `status` like motor_service, so
  the tool runs against the sim too: the knee pushed with up to 1.5 Nm on the gantry →
  stiffness 50.0 vs kp 50 (ratio 1.00), no plateau (the sim's PD has no velocity cap).
- Tests: `test_pd_push_test.py` (synthetic ODrive pushes: plateau → vel_limit 10 → 2.0
  Nm "NOT enough"; vel_limit 30 enough; lower bound without a plateau; joint-side
  torque; inverted sign; Damiao; moving samples ignored), and the tool against the sim
  in `test_sim_scene.py`. README *Bring-up* step 6 includes it.

### 2026-11-05 (g) — the calibration wired into `motor_service` (HANDOFF §2 step 5)
- **Joint units on the wire, raw units on the bus.** `_JointAdapter` maps every joint
  through `real2sim.JointCal`: positions, velocities, commands, clamps, the over-travel
  e-stop and the IDLE torque. The drivers' own software zero stays 0. Damiao: sign and
  zero from `joint_calib.py`, calibrated from boot. ODrive: sign from `joint_calib.py`,
  zero from `calibrate pose=<reference pose>` (`fleet_config.REFERENCE_POSES`, only
  `straight` so far); `set_zero` is now an alias for `calibrate pose=straight` (it used
  to re-zero the Damiaos by eye too). A joint whose `joint_calib` motor isn't the one
  of the same name is refused at startup.
- **Fail-closed enable:** refused unless every joint is calibrated (measured sign;
  ODrive calibrated this session) and has measured stops.
- **Clamps / e-stop:** commands 0.1 rad (`STOP_MARGIN_RAD`) inside the measured stops;
  e-stop 0.1 rad past them, judged only for calibrated joints. Velocity limit
  0.9 × 6 rad/s at the joint.
- **Gains:** `fleet_config.JOINT_KP/JOINT_KD` = scene.xml's 150/150/50/50 and
  1.5/1.5/0.8/0.8 (the Damiaos had 30/0.5). Damiao: in every MIT frame (own config
  copy per joint). ODrive: `real2sim.odrive_gains` → Set_Pos_Gain/Set_Vel_Gains over
  CAN at enable (knee pos_gain 62.5, vel_gain 0.0077; ankle 62.5/0.0062; integrator 0).
  `--gain-scale` and ctl `gains scale=` (kp × s, kd × √s; at most 1). `status` reports
  per joint `target_rad`, `err_rad`, `torque_nm`, `kp`, `kd`, `band_rad`, so
  err × kp ≈ torque checks both the gains and the torque units on the robot.
- **ODrive torque → joint Nm:** × gear ratio × sign (`ODRIVE_TORQUE_IS_MOTOR_SIDE`,
  assumed; if a drive's torque_constant included the gearing, joints would only IDLE
  too early).
- `fleet_config`: `BOOT_POSE_RAD` and `JOINT_LIMITS_RAD` removed (placeholders /
  July's raw frame); the node → joint comment now says the mapping is measured.
  `dodo_startup.py --ref-pose straight` (asks first unless `--yes`), `demo_combined.py
  --center current` (default: oscillates around the held target, no jump),
  `dodo_ctl.py gains`, `visualize_hardware.py`'s exit table compares with the measured
  stops.
- **On the real buses, disabled:** `motor_service` started with the real
  `joint_calib.py` (signs as measured, bands, kp/kd), 200 Hz with 0 overruns; `status`
  fine; `enable` refused ("no ctl `calibrate` this session" for the four ODrives).
  Nothing enabled, nothing calibrated (the legs' pose unknown).
- **Found: the ODrives' `vel_limit` caps the knee torque** (§2 step 6, open).
- Tests: the watchdog harness's fake fleet now reports positions/torques and records
  MIT frames, Set_Input_Pos and gains; `test_motor_watchdog.py` checks the wiring end
  to end on the virtual bus (angles, commands in raw units with signs, the clamp, gains
  and their scale, ODrive torque IDLE at the joint, enable refused until calibrated).
  `test_boot_calibration.py` → `test_motor_calibration.py` (the adapter, the gain
  conversion, the robot's own config is complete). Suite: 229 passed, 1 known failure,
  1 skip.
- `sim_service --scene` got ctl `gains` and `--gain-scale` (motor_service's rule), so
  README *Bring-up* steps 6–7 rehearse 1:1: gantry, scale 0.3, `home` in the air (0.005
  rad error), live to 0.6 and 1.0, lower 12 cm, release → 0.412 m, 3.5° (real CLI
  processes, no warnings).

### 2026-11-05 (f) — `visualize_hardware.py`: the visualizer shows the IMU too
`visualize_motor_state.py` → `visualize_hardware.py` (git mv; the user's request).
- The model's base got a free joint; its orientation follows the Nicla, polled in a
  thread like imu_service, through `imu_protocol` (firmware scales, AXIS_REMAP). Tilt
  only: roll/pitch from the fused quaternion's gravity direction (accelerometer
  without one, firmware v1). The heading is arbitrary without a magnetometer, so
  it's dropped unless `--imu-yaw`. Shown in the terminal (one line per source,
  rewritten in place) and in the viewer's overlay: nose-down / right-down degrees
  (imu_locate's words) and the gyro in body axes. Exit summary: readings, rate,
  largest tilt. `--no-imu` = the old tool; `--imu-only` opens no CAN bus (Mac too).
  An IMU that won't open (port held, permissions) is a warning, not a stop.
- Checked on the real Nicla (the hanging robot): firmware v2 ranges self-reported,
  67–69 Hz, |accel| 9.78 m/s², 1.6° nose-down / 0.9° left-down, gyro ~0. The main loop
  ran headless (stand-in viewer, `--imu-only`) against it: 60 Hz redraws, overlay,
  summary. Not yet looked at in the real viewer window with the motors.
- Tests: `test_visualize_hardware.py` (tilt math, heading dropped, accel fallback = quat,
  the fake Nicla mounted with the real AXIS_REMAP through `ImuFeed` → the model's body
  gravity = the robot's, a silent board). Suite: 215 passed, 1 known failure, 1 skip.

### 2026-11-05 (e) — the PD stand in sim, through the robot's own stack
Roadmap step 3 in sim (the user's plan: sim, then the robot, then a policy).
- **`sim_service.py --scene`:** `dodo_assets`' `scene.xml` as the virtual robot. Its
  MuJoCo position actuators (an implicit PD, like the drives' own loops) run at
  kp 150/150/50/50 and kd 1.5/1.5/0.8/0.8 (`--kp/--kd` per group). Physics is 1 ms × 5
  per 5 ms tick, so states stay at motor_service's 200 Hz; scene.xml says 2 ms. The IMU
  is the MJCF's chip-frame sensors through `imu_protocol`'s AXIS_REMAP (new public
  `board_to_base`, `board_quat_to_base`), so the deployment remap is exercised too.
  Keyframe start (`--start home|straight`); disabled = actuation off = limp. The
  default (stand-policy) model is unchanged apart from the two fixes below.
- **`--gantry`:** four ropes (limited spatial tendons) from fixed anchors to the
  body's top face, hanging the robot 3 cm above the floor with straight legs. ctl
  `gantry` lowers (`lower=<m>`), sets (`length=`) or `release`s them (`dodo_ctl.py
  --arg key=value`, new). `status` has a `sim` section: base height, tilt, gantry, and
  the worst height/tilt since enable.
- **Rehearsed with the real CLI processes:** hang limp (0.476 m, 4 ropes taut) →
  `dodo_startup.py --pose home` → `home` in the air (0.002 rad error) → lower 12 cm
  (ropes slack) → release → stands at 0.412 m, 3.6° forward lean (5.8° at most on
  landing), up to 0.05 rad knee sag under load. That is `pd_stand.py`'s result.
  The park after release ends limp on the floor (base 0.18 m): on the robot, re-take
  the weight first. `test_sim_scene.py` covers both rehearsals (floor and gantry).
- **Found: re-targeting a standing robot at its MEASURED angles tips it over.** Under
  load the joints sag below their PD targets (0.2–0.7°; ankles most). Commanding the
  sagged angles drops that preload, and the robot falls forward with no ramp at all.
  `dodo_startup` did exactly that (its ramp started from `states.pos`), and so did the
  sim's `enable` when already enabled. Fixed: both services report each joint's held
  setpoint as `target_rad` in `status` (motor_service: status-only, set where it
  already sets the setpoints, None while disabled/idled; tested on the virtual bus),
  `dodo_startup` ramps and parks from those, and a second `enable` is a no-op in the
  sim too (as in motor_service). On the gantry in the air the two agree, which is why
  the gantry procedure never showed it.
- **Found: the PD stand has little forward margin.** Settled, the whole-robot COM sits
  22 mm behind the toe edge in `straight` (foot 95 mm), and 38 mm from the toe / 57 mm
  from the heel in `home`. `home` survives a 0.1 s push of 6 N forward and 10 N back.
  +0.03 rad more toe-down at the ankles moves it to 56/39 mm (10 N forward, 6 N back);
  about +0.015 would center it. The real COM is CAD's (no cables; never weighed), so
  the real margin is unknown: `home` rather than `straight` for the first ground
  test, and watch which way it wants to tip.
- **Clamps (both models):** position commands now stop `fleet_config.STOP_MARGIN_RAD`
  (0.10) inside the measured stops, in sim radians (`real2sim.stops/command_band`). The
  old `JOINT_LIMITS_RAD × 0.9` was July's raw frame and clamped `home`'s
  upper_leg_right 0.45 to 0.26. motor_service still clamps the old way until step 5.
- `dodo_startup.py --pose <scene keyframe | default>` (default `home`, read from
  scene.xml by `assets.scene_pose`, no MuJoCo needed). Suite: 189 passed, 1 known
  failure, 1 skip.

### 2026-11-05 (d) — the robot model lives only in `dodo_assets`; `description/` deleted
Decided by the user: one robot model, in `Atarilab/dodo_assets`, as a step toward one
Atarilab repo.
- **`dodo_assets` (the user's fork, branch `imu-exact-fit`, commit `40033e4`; PR to
  Atarilab pending):** `imu_mount.json` is our 11-04 exact refit (it had the 11-02
  snapped record). The MJCF's `imu_link` body is now generated between `BEGIN/END
  imu_locate.py` markers like the URDF block, so one `imu_locate.py apply` writes the
  record's pose into both models, the README's two IMU rows (the hand-written
  square-mount matrix is gone) and our `AXIS_REMAP` (unchanged). Its
  `scripts/check_models.py`: OK. `pd_stand.py`: unchanged (the body-frame IMU readings
  are identical; only the chip-frame ones moved).
- **This repo:** `assets.py` holds every model path (sibling `../dodo_assets`, or
  `DODO_ASSETS`), with a clear error if it's missing. Nothing checks it at import, so
  `motor_service` and the bench tools don't need the checkout. `sim_env.URDF_PATH`
  re-exports it. `imu_locate.py` writes and checks the MJCF too (new `MJCF` check). Its
  MJCF/README defaults come from next to the URDF it's given, so a copy of the URDF
  can't write into another checkout's files. That nearly happened in this session: a
  stale test run wrote a fake mount into the real MJCF before the commit was checked;
  restored from the commit, and a test now guards it. `description/` deleted (git rm);
  its README had nothing `dodo_assets`' README lacks, except a "not verified on hardware"
  list that was out of date. Docs: README (*Machine setup*, *Tests*, Files),
  `docs/imu_locate.md`.
- Tests: `test_imu_locate.py` works on copies of `dodo_assets`' layout and passes every
  path. New: a stale MJCF is caught, the URDF and MJCF compile to the same IMU frame
  (to 1e-9, as `check_models.py` demands), the defaults stay in the URDF's checkout,
  and missing markers are refused. Suite: 181 passed, 1 known failure, 1 skip.
  `dodo_assets` stays clean through the full suite.
- The sim still builds its model from the URDF with the old stand policy's actuators
  (KP 32/KD 3, 5 ms). Loading `scene.xml`'s PD actuators for the stand is the next step
  (log 11-05 (c)).

### 2026-11-05 (c) — Shafeef's `dodo_assets`; PD stand in sim; plan to the robot
- **`Atarilab/dodo_assets`** (Shafeef), cloned next to this repo: the same URDF and
  meshes as `description/`, plus an MJCF, `scene.xml` (floor, PD position actuators,
  `home`/`straight` keyframes) and `scripts/pd_stand.py`. Its `imu_mount.json` is the
  11-02 *snapped* record, not our 11-04 exact refit (4.4° apart): irrelevant for the PD
  stand, sync before a policy. Its joint order is URDF order (right leg first), ours
  is Isaac Lab's.
- **PD stand in sim works** (`pd_stand.py --headless`, MuJoCo 3.17): kp 150/150/50/50,
  kd 1.5/1.5/0.8/0.8 (hip, upper_leg, knee, ankle), armature 0.005 (placeholder),
  implicit position actuators at 2 ms. `home` = 0, 0.45, −1.0, 0.55: stays up, 5.8° max
  tilt, knee tracking −2.8°. Peak torques: knee 2.9 Nm, ankle 1.3, hips ~1. With a
  5 N push: 6.8°. `straight`: 3.4° tilt, knee only 0.65 Nm. The `home` pose is inside
  every measured stop.
- **Our `sim_service` can't run those gains as is:** a software PD at a 5 ms step
  (KP 32/KD 3). `pd_stand.py`'s note says a Python-side PD at these gains is unstable.
  The motors run their PD inside the drive at kHz rates, so implicit position
  actuators are also the closer model of the hardware.
- **Gains on the hardware:** Damiao MIT kp/kd are output-side Nm/rad and Nm·s/rad, so
  150/1.5 go in as they are (range 0–500 / 0–5). The ODrive is a cascaded P-PI. For a
  PD, set `vel_integrator_gain` 0; then joint K = N²·pos_gain·vel_gain/2π and D =
  N²·vel_gain/2π. For K 50 / D 0.8: knee (N 25.6) vel_gain 0.0077 Nm/(turn/s), ankle
  (28.5) 0.0062, pos_gain 62.5 for both. That assumes `motor.config.torque_constant` =
  8.27/300. Whether pos_gain 62.5 runs without buzz depends on the encoder: find out
  in the air. To verify: firmware 0.6's CAN Simple may have Set_Pos_Gain/Set_Vel_Gains
  (0x1A/0x1B), which would let `motor_service` set the gains instead of USB.
- **Thermal:** 2.9 Nm at the knee is ~0.11 Nm at the MN4004, ~4 A held continuously.
  Check the drives' `current_lim` and the motor temperature on the first ground test.

### 2026-11-05 (b) — main pass + `--limits` done (user); the numbers reviewed
`joint_calib.py`: the main pass is in `b76ad25`, the stops were uncommitted when this was
written. Claude reviewed them against the URDF, the CAD meshes, July's raw ranges and a
passive bus snapshot. Nothing was commanded.
- **Consistent:** every joint is driven by the motor of the same name, so the ODrive
  node → joint map (3/4/7/8 = knee L, ankle L, knee R, ankle R) is now measured, not
  July's word. Every entry round-trips raw ↔ sim exactly and carries today's ratios.
  The ankles agree L/R within 0.6° at both stops and turn 13.32/13.28 motor turns stop
  to stop (July: 13.40/13.35), so those are repeatable metal stops; 168° of travel.
  The knee's + stop (foot back) agrees L/R within 1.7°. Knee and ankle ranges have the
  URDF's lopsided shape, so the front/back sense is right in absolute terms, not just
  L vs R. Hip pitch is +1/−1 (mirrored), as the mirrored CAD hip links predict, and
  the two ranges agree under those signs. The default crouch sits ≥ 32° inside every
  stop. Live (passive candump): all ODrives IDLE, axis_error 0; the hanging right leg
  reads ≈ 0 on all four joints. Suite: 174 passed, 1 skip (known failure deselected).
- **Suspect: `hip_right` sign −1.** Identical motors on a shared +x axis in mirrored hip
  assemblies (the CAD hip links are exact y-mirrors) should read with the same sign,
  and July measured +1/+1. Today's motor frames match July's (one stop each, within
  0.1° and 1.7°). July's raw ranges are mirror-symmetric only with equal signs (out
  34°/36°, in 58°/58°); with +1/−1 the right hip would reach 58° out against the
  left's 34°. With equal signs, the stops that repeat since July are both outward,
  and the ones that changed are both inward (today 42°/36°: the legs meeting?).
  Today's right-hip range is symmetric about zero (±36°), so it can't decide, and
  `--verify` can't either (it uses the same mental model as the nudge). Robot-left vs
  viewer-left already tripped the 11-04 IMU check. **Confirmed by the user in the
  visualizer; fixed:** `hip_right` sign +1, stops negated and swapped (−0.631 … +0.634).
  The zero and the raw stops are unchanged: q = 0 at the pose, so `zero` doesn't
  depend on the sign. Written through `calibrate_joints.write_calib`.
- **Bug in the zero-pose instructions (Claude, 11-04): URDF q = 0 is NOT a straight
  leg.** The knee axis sits 2 cm in front of the hip–ankle line: the thigh leans 5.7°
  forward and the shank 5.7° back (the meshes' long axes: 4.8°/3.8°). `POSE_HOWTO`
  said "hip, knee and ankle axes on ONE vertical line". That pose is upper_leg +0.100,
  knee −0.200, ankle +0.100 with soles level. A zero taken there biases those
  readings by that much (the crouch comes out deeper; the feet stay flat, since the
  errors sum to 0). **Resolved:** the user's side photo of the zero pose matches a
  render of the URDF at q = 0 (straight thigh and shank sections parallel, the knee
  housing jogged forward), not the axes-in-line render. The zero is good. The
  instruction text still needs fixing.
- **Asymmetries to look at:** knee fold stop L −159° vs R −169° (18.28 vs 19.11 motor
  turns); thigh forward stop L −51° vs R −63°. The knee fold stop is the planned
  per-session ODrive reference (BOOT_POSE knees at `sim_lo`), so test its
  repeatability before relying on it. The knee's + stop agrees L/R and is what `--home`
  uses; pick one convention.
- The real stops are tighter than the training URDF in two places: thigh forward
  (−0.90/−1.10 vs −1.57) and knee fold (−2.78/−2.96 vs −3.14). Give Shafeef the measured
  stops once the two checks above are settled.
- `fleet_config.JOINT_LIMITS_RAD`/`BOOT_POSE_RAD` still hold raw-frame/URDF numbers.
  Don't copy the sim-frame stops in before `motor_service` applies sign/zero (§2 step
  5); do both in one change.

### 2026-11-05 — gear ratios measured; persistence verdict (robot session, user)
- **"IMU not responding" = permissions, not the IMU.** None of the user's terminals had
  `dialout` (the desktop login predates `usermod -aG dialout`; a new terminal doesn't
  pick it up, only a fresh login). The tools said "no IMU response… is something holding
  the port?". `open_imu` now says "permission denied … log out and back in / `newgrp
  dialout`". The board itself passed `imu_check` (0.39 % off 1 g, 67 Hz). ModemManager
  is active but doesn't probe it (CDC protocol 0, no modem found).
- **Firmware v2's range readback is intermittently 0** ("VER 2 0 1000", then "VER 2 4
  1000" on the next query), long after boot, not only right after it as its comment
  says. `query_version` gave up on a 0, and every tool then used the v1 guesses (2× too
  large for v2, gyro included). It now retries a 0, and if it persists uses the ranges v2
  configures (±4 g / ±1000 °/s), flagged as not read back (`imu_check`'s SCALE verifies).
- Tests no longer depend on the live `GEAR_RATIO` (they broke once real ratios were in).
  Suite: 174 passed, 1 known failure, 1 skip.
- **Gear ratios** (`calibrate_joints.py --ratio`, phone on the moving link): knees
  **25.6**, ankles **28.5**, in `fleet_config.GEAR_RATIO` (same value left and right). In
  the visualizer the knees/ankles now turn by about the right amount (full `--verify`
  pending). Against July's stop-to-stop turns that means ~169° of real ankle travel
  (URDF: 150°) and ~200° for the left knee (URDF: 260°).
- **Persistence (`--check-persistence`): Damiao zeros survive a power cycle; ODrive
  zeros don't** (boot-relative), as expected. So the ODrive joints need a reference pose
  every session; the user proposes a "tuck" against the hard stops (§3).
- **The left leg reads inverted** in the visualizer (identity map, no `joint_calib.py`
  yet): expected to come out as sign −1 in the main pass. Mind hip roll: July found +1 on
  both hips, and their ranges are symmetric with +1/+1 (`fleet_config.py`).
- **To check before trusting the ODrive torque IDLE:** `OdriveCanJoint` reads Get_Torques'
  estimate, which is MOTOR-side Nm (Iq × torque_constant) unless the drives'
  `motor.config.torque_constant` was set to include the gearing (8.27/KV = 0.0276 Nm/A
  means motor-side). `motor_service` compares it with 0.8 × 9 Nm, a JOINT torque: at
  25–28:1 that check can't fire. Fix with the calibration wiring (§2 step 5).

### 2026-11-04 (b) — real2sim: one reading→angle map, gear ratio, meshed visualizer
Roadmap step 1 tooling (§1). Software only; the visualizer was smoke-tested on the real
ODrive bus (listen + RTR, nothing enabled).
- **`real2sim.py`**: `q = sign·(raw − zero)·scale`, scale 1 (Damiao) or 2π/ratio
  (ODrive), as `JointCal`. `load()` builds every joint's map from `joint_calib.py` +
  `fleet_config.GEAR_RATIO`, identity where there's no usable entry, never a guess.
  `calibrate_joints.py`, `visualize_motor_state.py` and `motor_service.py` (unit scale
  only, so far) all go through it; before, each had its own copy and none knew the ratio.
- **`fleet_config.GEAR_RATIO`** per knee/ankle, `None` = unmeasured = treated as 1 (same
  behavior as before) with a warning everywhere. Each `joint_calib.py` entry now records
  the ratio it was made with, and is refused once `GEAR_RATIO` differs.
- **`calibrate_joints.py --ratio <joint>`**: the ratio measured with a phone on the
  moving link (|Δturns|·360/|Δdeg|), also re-checking which node moved.
  **`--pose zero`** (now the default): the main pass's reference is the URDF zero, legs
  hanging straight down and soles level, which a phone / plumb line / `imu_locate.py
  level` can check, instead of an all-joints crouch by eye (`--pose crouch` keeps July's
  way). `--out` defaults to the repo's `joint_calib.py`, the one `real2sim` reads.
- **The July `joint_calib.py` is deleted** (in git at `0ecb5c7`): its ODrive zeros were
  boot-relative and stale, upper_leg missing, `lower_leg_right` broken (node 7's loose
  connector). With `GEAR_RATIO` unset its entries still "matched", so the visualizer was
  quietly applying them. `real2sim` now also warns that an ODrive zero only holds until
  the next power cycle.
- **Visualizer**: the URDF's STL meshes (parsed in memory with
  `discardvisual="false"`; the file and the physics models are untouched, so no lost
  MJCF needed), collision boxes hidden (`--boxes`, or geom group 3 in the viewer), fresh
  feedback only, short labels in policy order, ! past the URDF range, and on exit the
  range each joint reached next to the URDF and `fleet_config` limits. Clean shutdown (it
  raced the reader thread, then core-dumped in GLFW teardown).
- **Live readings (motors powered, idle, not calibrated):** knee_L −0.094, knee_R +1.845,
  ankle_L 0.000, ankle_R −0.514 motor turns since power-up. ankle_L at exactly 0 is fine
  if nobody moved it since power-up; check it moves.
- Tests: `test_real2sim.py` (the map, ratio refusal, `--ratio` maths, write/read round
  trip, `motor_service`'s scale, the meshed model). Suite: 168 passed, 1 known failure,
  1 skip.

### 2026-11-04 — new robot machine; silent-joint watchdog fixed; IMU refit exact
Moved to `TUM770035243-11` (§0). Full review of both repos; no motor was enabled.
- **Hardware (user): node 7's driver (`lower_leg_right`, per the config) had loose
  cables and connector. Refitted and re-soldered; a major issue, fixed.** That likely
  explains July's `lower_leg_right` "never moved" (stops 0.03 turns apart), and it is
  exactly the failure the old watchdog would have missed. The node → joint mapping is
  still the July calibration's word only (it agreed with `fleet_config.py` for all four
  ODrives); a hand-move check against `candump` would settle it in minutes.
- **First IMU live check (user, phone level), exact fit:** level step 3.9° (3.8°
  nose-down, 0.6° right-down) — FAIL; nose-down PASS (+55° about +y); left-down FAIL
  only because the robot wasn't rolled in time (+3° about x). The snapped remap would
  have read 7.7° on the same data. Today's and 11-02's phone-levelled poses differ by
  3.8° in pitch and agree in roll: open question, §2 step 1. Tooling: `imu_locate.py
  level` (live tilt readout while levelling), and the live check now says "re-run" for a
  tilt that never got there, keeping "re-measure" for one that went the wrong way.
- **Second live check:** nose-down PASS, left-down PASS (the first had been rolled to
  the user's left, i.e. the robot's right; the gantry cable under the hip makes a clean
  sideways tilt awkward). With a proper rotation, x and y right means all three axes
  right: signs/axes are verified. Level 3.2° (2.9° nose-down, 1.3° right-down), against
  3.9° (3.8°/0.6°) the first time. The Nicla is firm in its housing (< 1° of play). CAD
  check: the top plate and base plates of `body.STL` are exactly parallel to the body
  frame, so the top plate is the right phone reference; the remaining suspect is the
  phone's own bias, which differs with how it lies (§2 step 1).
- **Safety bug, fixed: the per-joint feedback watchdog could never fire.** `has_feedback`
  meant "has ever reported": the ODrive driver keeps its last encoder frame, `damiao_motor`
  1.0.6 never clears or timestamps its state (and its polling thread exits *silently* on any
  bus error), and `_safety_check` refreshed the watchdog timestamp every tick. A dead
  joint, bus or polling thread would have kept publishing frozen numbers flagged as live.
  Now both drivers have `feedback_age()` (DamiaoJoint timestamps the library's
  `decode_sensor_feedback`), `has_feedback` means younger than
  `fleet_config.FEEDBACK_FRESH_S` (0.1 s), and the watchdog e-stops when an ODrive that
  has streamed, or a Damiao while enabled, is silent for > `FB_WATCHDOG_S`. A silent
  ODrive also loses its calibration: a rebooted drive re-zeroes its encoder. Disabled
  Damiaos are silent by design and now show `has_feedback: false`; `demo_combined`'s
  default joint list no longer depends on it. Watchdog timing moved to the monotonic
  clock. `test_motor_watchdog.py` runs the real service, drivers and `damiao_motor` on
  python-can's `virtual` bus against a fake fleet; mutating any of the four pieces makes
  it fail.
- **`calibrate_joints.py` couldn't see a silent motor, and never polled.** `Fleet.read()`
  returned the cached value (0.0 before any frame), so `online()` always said 8/8 and
  `--check-persistence` would have called an offline drive "BOOT-RELATIVE". It also sent
  nothing, so the Damiaos (which only answer frames) were frozen at their enable reply
  unless they stream on their own. Unknown which, but it may explain part of the July
  run. It now pokes every motor before reading (zero-gain MIT frame / RTR, like
  `read_motor_state.py`) and returns None for one without fresh feedback.
  `read_motor_state.py`'s Damiao ONLINE uses freshness too.
- **IMU: 2026-11-02 quality numbers** (they are in `imu_mount.json`, never logged): level
  vs z axis 4.44°, snapped vs exact 4.73°, cross-check 0.43°. The level pose says the
  board sits ~4.4° off square, and it looks tilted. Snapped, a level robot would have read
  3.6° nose-down and 2.6° right-side-down, and the live check's level test
  (`g_z < −0.97`, ~14°) let it through. Now: `imu_locate.py refit [--exact]` re-solves
  from the record's stored poses (no IMU), and the live level step fails above 2°. The
  record is refit **exact** (chip x→left 3.0°, y→forward 4.0°, z→down 4.4° off square;
  `imu_joint` rpy −3.0785 −0.0449 1.5980). Not yet confirmed by a live check (§2 step 1).
  The two files not pushed on 11-02 came in as `1c826a4`.
- **Sign evidence re-read** (`fleet_config.py`, README): mirrored hip-ROLL ranges are
  expected (both hips share +x, so + is outward on the left and inward on the right),
  which fits July's +1/+1. The hip-PITCH pair is the real evidence of an inverted motor,
  and July never measured it. The 2026-07-16 knee-ratio remark was backwards (corrected
  there).
- **CAN udev rule committed as `setup/99-dodo-can.rules`** (the old robot PC's was never
  committed): adapter `0027…3438` → `can_dm`, `0038…3438` → `can_od`, each brought up at
  1 Mbit by the rule. Verified on the robot, motors powered, nothing enabled: ODrive
  nodes 3/4/7/8 stream on `can_od` (all IDLE, axis_error 0, encoder estimates at
  100 Hz); Damiao 1/2/5/6 answer a register read (MST_ID) on `can_dm` with feedback ids
  0x11/0x12/0x15/0x16, as in `fleet_config.py`. `odrive_can_scan.py` now defaults to
  `can_od`.
- **The ODrives aren't configured alike.** Node 7 streams exactly what
  `odrive_can_setup.py` sets (heartbeat, encoder, torques at 100 Hz). Nodes 3/4/8 send
  heartbeats at 10 Hz plus motor_error, iq, bus_v_i, torques and powers (node 8 also
  temperature) at 100 Hz each, presumably WS25's config. That's ~2200 frames/s, ~28 % of
  the 1 Mbit bus, before `motor_service`'s 4 × 200 Hz commands. Fine for now; if the bus
  gets tight, run `odrive_can_setup.py` (USB) on 3/4/8. Only encoder estimates and
  torques are read; heartbeats (axis state/error) are too.
- Small: `rl_env.py` / `dodo_rl` `dodo.py` said +0.2 `upper_leg` = "thigh forward"; it's
  back. `dodo.py` claimed kp 30 / kd 0.5; the actuator is 32 / 3. `read_motor_state.py`
  docs said can0/can1.
- Suite on Python 3.12: 153 passed, 1 known failure, 1 skip.

### 2026-11-02 — `imu_locate.py` cleared to run from the Mac
The robot PC had an issue, so the IMU session moves to the dev Mac. Nothing in the tool
is Linux-specific (pyserial, file edits, MuJoCo). Checked on the Mac in a fresh
Python 3.10 `.venv`: full suite 140 passed, 1 known failure, 1 skip; a complete
`measure` (poses, position, write, static + live check) against a fake Nicla on a macOS
pty passed. Not checked: macOS at 921600 baud with the real board (a pty can't set custom
bauds; `open_imu` falls back to 115200 if it fails). Docs: "Or on a Mac" in
`docs/imu_locate.md`; the port hint now names `/dev/cu.usbmodem*`.

### 2026-11-01 — `imu_locate.py`: measure the IMU pose and write it everywhere
Prep for the bench session on 2026-11-02. Not run on the real IMU yet.
- **Why:** the IMU pose was a manual recipe (`imu_sniff --axes` → paste `AXIS_REMAP` →
  hand-write `imu_link`/`imu_joint` → convert to rpy → check in MuJoCo → README). That is
  five places to get a sign wrong, two of which must agree exactly.
- **What:** `imu_locate.py measure | apply | check [--live]`. The record
  `description/imu_mount.json` is the single source; the URDF block (between
  `BEGIN/END imu_locate.py` markers), `AXIS_REMAP` and the README rows are generated from
  it.
  - Orientation from three resting poses. Level gives z. Nose-down and left-side-down each
    give the heading, and their disagreement is a cross-check that catches a pose done
    the wrong way round. The result is snapped to the nearest square mounting; it refuses
    above 10° (`--exact` keeps the fit).
  - Position from four ruler readings: offsets from the hip-pitch axis, whose x/z come
    from the URDF, and a left/right mirror pair for y.
  - `check` compares the record, URDF, `AXIS_REMAP`, MuJoCo's import and `sim_env`'s
    model. `--live` tilts the robot through the deployment path (`imu_protocol` →
    `imu_service` scales → `ZmqEnv` projected gravity).
- **`imu_sniff.py --axes`** now runs `imu_locate`'s solver (read-only), so there is one
  implementation.
- **Tests:** `test_imu_locate.py`, against a fake Nicla, covers all 24 square mountings
  including gimbal lock, wrong-way and skipped poses, an angled board, the files,
  MuJoCo, and the live check. Mutating the solver signs, the y formula, the URDF rotation
  or the live-check signs makes it fail. Suite: 140 passed, 1 known failure, 1 skip.
- **Rehearsed:** the full `measure` CLI against a fake Nicla on a pty, plus the partial
  re-measures, `apply`/`check`, hand-edit detection and `imu_sniff --axes`. With a
  measured, gimbal-locked mounting written into a repo copy (no `dodo_rl`), the whole
  suite still passed (137 passed, 4 skips): the stack accepts a non-identity
  `AXIS_REMAP` and an `imu_link`.
- **Open:** the IMU mass (5 g) is a guess. Untested against real-sensor noise.

### 2026-10-30 (b) — zmq_dev and main merged; repo made self-contained
On branch `merge-zmq-dev`, pushed to origin, not yet merged into `main`. `zmq_dev`
(2026-07-06) and main (to 2026-07-17) had diverged, and the ZMQ services still carried
their pre-07-16 config.
- **Merge** of `zmq_dev` (`582c32e`). Textual conflicts only in the README and HANDOFF.
- **`motor_service` ← `fleet_config`.** It hunted ODrive nodes 7–10 (the bus has 3/4/7/8),
  defaulted both motor types onto one `can0` (the robot has `can_dm`/`can_od`), and clamped
  the Damiao joints to URDF limits instead of the measured ranges. `BOOT_POSE_RAD` moved to
  `fleet_config`. `sim_service` now clamps with the same limits as the robot.
- **`imu_service` ← `imu_protocol`.** The ZMQ version couldn't read the flashed v2
  firmware: it opened the port at 115200 instead of 921600, would have scaled v2's
  ±4 g / ±1000 °/s counts with v1's ±8 g / ±2000 °/s (doubling `base_ang_vel`), and ignored
  the quaternion. Now it auto-detects v1/v2, takes the ranges from `'V'`, and applies
  `AXIS_REMAP` to accel, gyro and quaternion (a new test checks the quaternion-remap math
  for non-identity mountings). Firmware v1/v2 moved under `firmware/`; `imu.cpp` (a copy of
  v1) and `firmware/imu_stream_nicla` were dropped and remain on `zmq_dev`.
- **ROS2 nodes deleted** (`motor_controller`, `observer`, `real_env`).
- **Self-contained:** the robot description lives in `description/` (it was `../dodo_files`),
  with its path spelled once (`sim_env.URDF_PATH`). `visualize_motor_state` now defaults
  to the URDF. The reference stand policy is vendored in `policies/` (from `dodo_rl` @
  `52b01db`), so the acceptance tests also run without `dodo_rl`; checked in a copy of the
  repo with no sibling folders.
- **Flaky test fixed:** `test_step_detects_dead_service` failed about 1 run in 6, also on
  `zmq_dev`. After its 0.4 s pause a parked message legitimately delays detection by up to
  `max_state_age_s`; the test allowed 3 steps.
- **Docs:** README consolidated (main's measured hardware facts + the ZMQ architecture + one
  bring-up sequence). `ZMQ_MIGRATION.md` → `docs/zmq.md` (spec only). `firmware/README.md`
  rewritten.
- **Found, not fixed:** `99-dodo-can.rules` was never committed; `odrive_can_scan.py`
  defaults to `can0`; `joint_calib.py` is still the incomplete July run. The
  `dodo_rl_hardware_S26 copy/` folder on the dev Mac is content-identical to `zmq_dev`
  and can be deleted.

### 2026-10-30 — hardware repaired; URDF restored for Shafeef
- **Hardware (user report):** all motor drivers have power again and the CAN daisy chain
  has full continuity. No motor has been commanded since.
- **New plan:** Shafeef Omar trains the next policy himself, so `dodo_rl` (Isaac Lab) is
  mostly set aside. Work here is sim2real + hardware. He needs an up-to-date URDF
  including the IMU.
- **URDF restored** (it was never in a repo; `sim_env`/tests expected it as a sibling
  `../dodo_files`, since moved into `description/`). Source:
  `liambansbach/legged-robot_rl_genesis` @ `1cfa733`, `ressources/robots/dodo_daimao`
  (urdf + STL meshes). `dodo_rl`'s USD is byte-identical to the one stored there.
  `test_sim2sim_consistency.py` gives 17 pass / 1 fail / 1 skip with it, the same as on the
  robot PC.
- **URDF changes:** added `<mujoco><compiler fusestatic="false"/>`. Without it, MuJoCo's
  URDF import fuses fixed links and an `imu_link` silently vanishes. `imu_link`/`imu_joint`
  are pending the measured IMU pose (§2).
- **Finding:** `dodo_rl`'s USD has `hip_left` mass 0 in its physics layer. PhysX falls back
  to about 0.44 kg from the convex hull, so the impact on past training was small. Don't
  reuse that USD; regenerate it from the URDF.

### 2026-07-16 — calibration tool; first (incomplete) run; the ODrive joints are geared
`calibrate_joints.py` was written and works. The calibration itself is **not done**: the
first run produced a `joint_calib.py` that is incomplete and must be redone (don't command
motion from it).
- **The knee/ankle drives are geared, not direct.** `foot_left` and `foot_right`
  independently measured **13.402** and **13.346** motor turns between their hard stops
  (agreeing to 0.4 %, so real, repeatable stops). As `1 turn = 2π rad` that would be an
  84 rad ankle. Against the URDF's ankle range it is roughly **32:1**; `lower_leg_left`
  implies ~19.7, so the ratio is not yet trustworthy. *(Corrected 2026-11-04: this said
  "likely because the knee's real stops sit outside its URDF limits", which is backwards.
  inferred = true ratio × real range ÷ URDF range, so 19.7 against a true 32:1 means the
  knee's real travel is ~2.8 rad, INSIDE the URDF's 4.54 rad; or the knee has its own
  ratio.)* With the wrong conversion the ODrive joints under-travel
  ~32× ("nothing moves", not "drives into the stop").
- **Known bad in `joint_calib.py`:** `upper_leg_left`/`upper_leg_right` missing entirely;
  `lower_leg_right` never moved (stops 0.03 turns apart); both hips under-measured on one
  side; both hips came back `sign=+1` (no mirroring — contradicts the July 6 suspicion;
  re-measure). The `--check-persistence` verdict was not recorded.
- The calibration flow is zero-first (~17 prompts): pose the crouch once, nudge each joint;
  `--verify` proves the signs; `--limits` is an opt-in stop-walking pass.
- ODrive node ids measured off the live bus: 3/4/7/8 (the drives are still on WS25's ids;
  the web GUI never reached them). `fleet_config.py` became the single source of truth.
- IMU firmware v2 flashed and verified (`imu_check.py`: scale 0.5 % off 1 g, gyro bias
  ~1 °/s, 60 Hz).

### 2026-07-06 (b) — real IMU firmware wired in; homing replaced by boot-pose startup
*(On `zmq_dev`. The IMU parts are superseded: since 2026-10-30, `imu_service` uses main's
v2 firmware + `imu_protocol.py`, and `imu.cpp` / the streaming firmware are gone.)*
- IMU firmware committed (`imu.cpp`, Nicla Sense ME, poll-based `'L'` → `ALL …` raw
  int16 counts). `imu_service.py` converted raw → SI with guessed ±8 g / ±2000 °/s. A
  streaming firmware (`firmware/imu_stream_nicla/`, fused quaternion) was provided as a
  recommended upgrade.
- **No homing routine, ever** (user decision: a homing drive could overload the 3D-printed
  structure and belts). Startup convention: power on with the ODrive joints folded all the
  way back against their stops, then `dodo_ctl calibrate` maps turns-since-boot onto
  `BOOT_POSE_RAD` (knees −3.1416 / ankles +1.57 rad = placeholders until the stop angles
  and signs are bench-verified). Supporting changes: the drivers' `set_zero(current=…)`
  ("joint is AT angle X"); `DamiaoJoint.send_limp()` (zero-gain MIT frame, since Damiaos
  only report while enabled); a bumpless fail-closed `enable` (refuses silent joints,
  presets setpoints at the measured positions, unparks out-of-band joints to the
  safety-band edge over 1.5 s); a pre-start ramp in `ZmqEnv` (`run_policy --startup-ramp`,
  on by default for zmq); `ZmqEnv` disables on close; and `tools/dodo_startup.py`
  rehearses the whole ritual, including folding back down on exit.

### 2026-07-06 — ZMQ migration implemented (Phases 0–2); ROS2 retired
*(On `zmq_dev`; merged 2026-10-30.)* The team chose **ZMQ, not ROS2** for the real-time
framework, implemented and tested on the dev Mac. The spec is in `docs/zmq.md`.
- `dodo_ipc.py` (topics/ports, binary schemas, canonical joint order, CONFLATE
  latest-value subscriber, ctl REQ/REP, rate loop); `motor_service.py` (safety layer
  carried over verbatim, no auto-enable, per-joint flags, keeps publishing while
  e-stopped); `imu_service.py`; `zmq_env.py` + `run_policy.py --backend zmq`;
  `sim_service.py` (MuJoCo as a real-time virtual robot, which fixes the instructor's
  "sim2sim isn't real time"); `tools/` (`zmq_echo`, `zmq_hz`, `dodo_ctl`); tests
  `test_ipc.py` + `test_e2e_zmq.py`.
- Measured (dev, separate processes): states 200.0 Hz and IMU 100.0 Hz with 0 drops, the
  policy loop at 50.0 Hz with 0 overruns, state age at read 0.21 ms on average.

### 2026-07-06 — height domain randomization added to the stand policy (sim only)
`dodo_rl/.../stand_env_cfg.py` now randomizes standing height for robustness: the initial
crouch varies across a ~±5 cm band (`_HEIGHT_JOINT_SCALE=(0.7,1.3)`, STAGE 1), and the
leg-joint pose anchoring is relaxed (new `joint_deviation_legs`; `joint_deviation_all`
re-scoped to the hips), so the policy tolerates small standing-height / zero-calibration
offsets on the real robot. Robustness only: height is not commanded or observed, so the obs
stays 30-dim and the hardware side is unchanged. Retrain STAGE 1 (or resume from a STAGE-0
checkpoint) to bake it in. Tuning: `REWARD_TUNING.md` §9 in `dodo_rl`.

### 2026-07-01 (b) — safety layer implemented (then in motor_controller.py)
- **Physical joint limits** (`JOINT_LIMITS_RAD`, `RATED_TORQUE_NM`, `JOINT_VEL_LIMIT_RAD=6`)
  are the single source of truth; `_JointAdapter` converts them to each motor's native
  units, and position commands are clamped with a 0.9 margin.
- **Torque → IDLE (professor's spec):** `|torque| > 0.8 × rated` disables that ONE motor;
  the fleet keeps running.
- **Full e-stop** (disable all) on: motor fault, over-speed (> 0.9 × 6 rad/s), measured
  position past the hard limit (+0.10 rad margin), a stalled command stream
  (`CMD_WATCHDOG_S=0.5`), or a live joint going silent (`FB_WATCHDOG_S=0.5`).
- Caveat (biped): IDLE-ing one leg motor makes the robot fall — run on a gantry.

### 2026-07-01 — sim side verified; hardware bring-up prep
- **MuJoCo sim2sim works** for `dodo_stand`. The root cause of the earlier fall/shake was
  stale PD gains in `sim_env.py` (KP 30 / KD 0.5) vs the trained ImplicitActuator
  (stiffness 32 / damping 3.0, see `params/env.yaml`). Fixed to KP=32, KD=3.0. The same
  mismatch exists on the real side (Damiao kp=30 kd=0.5) — an open bench task.
- **`read_motor_state.py` added:** read-only diagnostic, marks each motor ONLINE/OFFLINE
  and streams pos/vel/torque; Damiao read LIMP so joints are backdrivable.
- Deployment gaps identified then: the IMU module as a hard dependency (since solved),
  per-joint zero/sign calibration (still open), doc/code reconciliation of the safety spec
  (done the same day).

### 2026-06-18 — CAN migration implemented
Both motor types moved behind one config-driven controller over CAN, with the
`step()`/`get_observation()` hook: `odrive_can_setup.py` (USB tool that puts a drive on
CAN), `odrive_can_joint.py` (CAN Simple driver), the unified motor controller (later
ported to `motor_service.py`), a CAN bench demo, and `damiao_joint.py` recreated from spec
(the original was never committed). `odrive_position_control.py` stays the USB
gain-tuning tool.

---

## 5. Technical notes (settled — don't re-litigate)
- **SocketCAN gives every open socket its own copy of every frame**, so two motor types can
  share a bus with one filtered socket each. `damiao_motor` 1.0.6's
  `DaMiaoController.__init__` doesn't accept `can_filters`; apply them afterwards with
  `bus.set_filters(...)`. Its frame router dispatches 8-byte frames by `data[0] & 0x0F`,
  not by arbitration id, so on a shared bus the filter is mandatory.
- **CAN Simple:** `arb_id = (node_id << 5) | cmd_id`. In use: `0x07` Set_Axis_State, `0x0B`
  Set_Controller_Mode, `0x0C` Set_Input_Pos, `0x01` Heartbeat (RX), `0x09`
  Get_Encoder_Estimates (RX), `0x1C` Get_Torques (RX). Axis states IDLE=1,
  CLOSED_LOOP_CONTROL=8; POSITION_CONTROL=3; input mode PASSTHROUGH=1.
- **Node ids on a shared bus:** 3/4/7/8 are collision-safe; node 0 (`0x000–0x01F`) swallows
  every Damiao id, and node 63 collides with `0x7FF`.
- **ODrive tuning (USB):** a buzz means `vel_gain` too high; slow oscillation means
  `pos_gain` too high. Recipe: zero `vel_integrator_gain`, raise `vel_gain` to just before
  the buzz then halve it, raise `pos_gain` to just before overshoot then back off, restore
  the integrator ≈ 0.5 × `vel_gain`. Starting point: `pos_gain≈15–20`, `vel_gain≈0.05`,
  `vel_integrator_gain≈0.1`. `save_configuration()` reboots the drive and drops USB
  (handled in `OdriveJoint.save()`).
- **The ODrive web GUI can't use the USB-CAN adapters**: `gs_usb` owns them ("Could not
  claim interface 0"), and the GUI defaults to 125 kbps anyway. Use SocketCAN.
- **Nicla:** USB-CDC doesn't reset on port open, so the first command after opening is
  reliably dropped (`query_version` retries). At 115200 baud the poll capped at ~41 Hz;
  v2 runs at 921600.
- **Feedback is only as good as its age.** Both drivers cache their last frame forever;
  check `feedback_age()` against `fleet_config.FEEDBACK_FRESH_S`, never the cached
  numbers alone. A Damiao only answers frames (enable, MIT command, limp probe, register
  read), so it is silent while disabled by design. `damiao_motor`'s polling thread exits
  silently on any bus exception. ODrives stream cyclic frames whether enabled or not.
- References that were on the OLD robot PC (not on `TUM770035243-11`):
  `~/Downloads/can_simple_utils.py`, `~/Desktop/dodo_ros2/dodo/dodo/odrive_interface.py`,
  `~/Documents/ros_odrive-main/odrive_node/src/odrive_can_node.cpp` (full cmd-id table).

## 6. Environment / gotchas
- Robot machine (`TUM770035243-11`): Python 3.12, repo `.venv` from `requirements.txt`
  (pyzmq, mujoco, onnxruntime, python-can, `damiao_motor==1.0.6`, pyserial).
  `odrive==0.6.11.post0` only for the USB tools. `damiao_motor`'s source, for reading its
  internals: `.venv/lib/python3.12/site-packages/damiao_motor/core/`. The user needs to be
  in `dialout` for the Nicla (README *Machine setup*).
- Old robot PC, for the record: system `python3` 3.10, an editable `damiao_motor` 1.0.7b2
  in the uv cache next to the regular 1.0.6.
- Group changes (`dialout` for the Nicla) apply to sessions started after a fresh
  login: log out of the desktop and back in. Until then `newgrp dialout` per terminal.
- CAN bitrates are set at OS level, never by python-can: `setup/99-dodo-can.rules`
  brings both buses up at 1 Mbit when the adapters appear (by hand: `ip link`).
- `can0`/`can1` are enumeration order, not identity: use the udev names
  `can_dm`/`can_od`.
- The direct-CAN tools (`read_motor_state`, `calibrate_joints`, `visualize_hardware`,
  `odrive_can_scan`) and `motor_service` all open the buses: run one at a time. The
  Nicla's port, likewise: `imu_service`, `imu_check`, `imu_locate`, `imu_sniff` and
  `visualize_hardware` (unless `--no-imu`).
- Pausing the policy runner (a debugger, a viewer) stops the command stream, and
  `motor_service` e-stops after 0.5 s by design. `dodo_ctl estop_reset` recovers.
