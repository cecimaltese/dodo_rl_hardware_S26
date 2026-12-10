"""
replay.py — play a recorded policy run (`run_policy.py --record <name>.npz`) back in
the MuJoCo viewer: the robot's measured joint angles, posed by its IMU tilt, standing
on a floor, with the policy's own targets as a translucent orange ghost.

Nothing is simulated: every frame is one recorded policy step, put straight into qpos
(like visualize_hardware.py). So what you see is what the robot reported, not physics:
  * joints: the measured angles (`pos`, motor_states as the policy received them);
  * body tilt: the IMU's fused quaternion (its accelerometer if it had none), roll and
    pitch only: the heading has no magnetometer and drifts (--keep-yaw shows it anyway);
  * height: the lowest collision box rests on the floor (--no-floor: base at the origin);
  * position: the base never moves sideways or forward; there is no odometry;
  * ghost: target = default_pos + action_scale * action, the policy's raw target. The
    first --takeover seconds of a run were blended from the held pose (ZmqEnv), so
    there the ghost is the policy's wish, not what was sent.

The overlay shows the time, the command, the tilt and, per joint, the measured angle,
the target, the speed and the torque; '!' marks a joint over the soft speed penalty
(4.5 rad/s), 'E-STOP' over motor_service's trip limit.

Keys (click the viewer window first):
  Space        pause / play
  Right/Left   playing: +/- 1 s;  paused: +/- one step (20 ms)
  Up/Down      speed x2 / /2 (1/16 .. 4)
  Home         back to the start
  End          ghost on / off

    python3 tools/replay.py run_1210_step.npz
    python3 tools/replay.py run_1210_step.npz --start 12 --speed 0.25   # slow motion
    python3 tools/replay.py run_1210_step.npz --summary                 # no viewer
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mujoco  # noqa: E402

from rl_env import projected_gravity_from_quat  # noqa: E402
from visualize_hardware import (LABELS, base_qpos_adr, base_quat,  # noqa: E402
                                build_view_model, hinge_map, tilt_from_gravity)

SOFT_VEL_RAD = 4.5          # the gait policy's joint-speed penalty starts here (training)
GHOST_RGBA = (1.0, 0.55, 0.1, 0.35)   # orange, translucent
SPEEDS = (1 / 16, 1 / 8, 1 / 4, 1 / 2, 1, 2, 4)

KEY_SPACE, KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 32, 262, 263, 264, 265
KEY_HOME, KEY_END = 268, 269


@dataclasses.dataclass
class Recording:
    """One run_policy --record file, every per-joint array in `joints` (wire) order."""
    path: str
    t: np.ndarray            # (n,) s since the first step
    joints: List[str]
    pos: np.ndarray          # (n, 8) measured [rad]
    target: np.ndarray       # (n, 8) the policy's raw target [rad]
    vel: np.ndarray          # (n, 8) [rad/s]
    torque: np.ndarray       # (n, 8) [Nm]
    quat: np.ndarray         # (n, 4) IMU, body frame, (w, x, y, z); zeros: none
    accel: np.ndarray        # (n, 3)
    command: np.ndarray      # (n, 3) (vx, vy, wz)
    step_in_place: np.ndarray
    control_dt: float

    @property
    def n(self) -> int:
        return len(self.t)

    def base_quat(self, i: int, keep_yaw: bool = False) -> np.ndarray:
        reading = {"accel": self.accel[i]}
        if np.linalg.norm(self.quat[i]) > 0.5:
            reading["quat"] = self.quat[i]
        return base_quat(reading, keep_yaw=keep_yaw)[0]

    def tilt_deg(self, i: int) -> Tuple[float, float]:
        """(nose-down, right-down) [deg]."""
        p, r = tilt_from_gravity(projected_gravity_from_quat(self.base_quat(i)))
        return math.degrees(p), math.degrees(r)


def load_recording(path: str) -> Recording:
    d = np.load(path)
    wire = [str(j) for j in d["wire_joints"]]
    policy = [str(j) for j in d["policy_joints"]]
    target_policy = d["default_pos"][None, :] + d["action_scale"][None, :] * d["action"]
    target = target_policy[:, [policy.index(j) for j in wire]]
    return Recording(path=path, t=np.asarray(d["t"], float), joints=wire,
                     pos=np.asarray(d["pos"], float), target=np.asarray(target, float),
                     vel=np.asarray(d["vel"], float), torque=np.asarray(d["torque"], float),
                     quat=np.asarray(d["quat"], float), accel=np.asarray(d["accel"], float),
                     command=np.asarray(d["command"], float),
                     step_in_place=np.asarray(d["step_in_place"], bool),
                     control_dt=float(d["control_dt"]))


def vel_trip_limit() -> Optional[float]:
    try:
        from run_policy import trip_limits
        return float(trip_limits()[0])
    except Exception:                       # noqa: BLE001 (only a label)
        return None


def summary(rec: Recording) -> List[str]:
    """Where to look: the command segments, each joint's peaks, the tilt."""
    lines = [f"{rec.path}: {rec.n} steps, {rec.t[-1]:.2f} s "
             f"({1 / rec.control_dt:.0f} Hz policy)"]
    lines.append("command (vx, vy, wz):")
    start = 0
    for i in range(1, rec.n + 1):
        if (i == rec.n or not np.array_equal(rec.command[i], rec.command[start])
                or rec.step_in_place[i] != rec.step_in_place[start]):
            c = rec.command[start]
            lines.append(f"  {rec.t[start]:6.2f} - {rec.t[i - 1]:6.2f} s  "
                         f"({c[0]:+.2f}, {c[1]:+.2f}, {c[2]:+.2f})"
                         f"{'  step in place' if rec.step_in_place[start] else ''}")
            start = i
    lim = vel_trip_limit()
    lines.append(f"peaks (e-stop at |vel| > {lim:.1f} rad/s):" if lim else "peaks:")
    for k, j in enumerate(rec.joints):
        iv = int(np.argmax(np.abs(rec.vel[:, k])))
        it = int(np.argmax(np.abs(rec.torque[:, k])))
        lines.append(f"  {j:16s} |vel| {abs(rec.vel[iv, k]):4.2f} rad/s at {rec.t[iv]:6.2f} s"
                     f"   |torque| {abs(rec.torque[it, k]):5.2f} Nm at {rec.t[it]:6.2f} s")
    tilts = np.array([rec.tilt_deg(i) for i in range(rec.n)])
    mag = np.hypot(tilts[:, 0], tilts[:, 1])
    im = int(np.argmax(mag))
    lines.append(f"tilt: largest {mag[im]:.1f} deg at {rec.t[im]:.2f} s "
                 f"({tilts[im, 0]:+.1f} nose-down, {tilts[im, 1]:+.1f} right-down); "
                 f"at the end {tilts[-1, 0]:+.1f} / {tilts[-1, 1]:+.1f}")
    return lines


def lowest_point(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    """The lowest z of any collision box (the soles, unless the robot lies down)."""
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    z = math.inf
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
            continue
        corners = (signs * model.geom_size[g]) @ data.geom_xmat[g].reshape(3, 3).T
        z = min(z, float(data.geom_xpos[g][2] + corners[:, 2].min()))
    return 0.0 if z == math.inf else z


class Poser:
    """Puts one recorded step into a model's qpos: joints, base tilt, height."""

    def __init__(self, model: mujoco.MjModel, rec: Recording, floor: bool, keep_yaw: bool):
        self.model, self.rec, self.floor, self.keep_yaw = model, rec, floor, keep_yaw
        hinges = hinge_map(model)
        missing = [j for j in rec.joints if j not in hinges]
        if missing:
            raise SystemExit(f"the model has no joint(s) {missing}")
        self.qadr = np.array([hinges[j][0] for j in rec.joints])
        self.base = base_qpos_adr(model)

    def pose(self, data: mujoco.MjData, i: int, which: str = "pos",
             base_from: Optional[mujoco.MjData] = None) -> None:
        q = getattr(self.rec, which)[i]
        data.qpos[self.qadr] = q
        b = self.base
        if b is not None:
            if base_from is not None:
                data.qpos[b:b + 7] = base_from.qpos[b:b + 7]
            else:
                data.qpos[b:b + 3] = 0.0
                data.qpos[b + 3:b + 7] = self.rec.base_quat(i, self.keep_yaw)
                if self.floor:
                    mujoco.mj_kinematics(self.model, data)
                    data.qpos[b + 2] = -lowest_point(self.model, data)
        mujoco.mj_forward(self.model, data)


def overlay(rec: Recording, i: int, speed: float, paused: bool, ghost: bool,
            vel_lim: Optional[float]) -> Tuple[str, str]:
    c = rec.command[i]
    nose, right = rec.tilt_deg(i)
    labels = ["time", "command", "tilt", "joint"]
    values = [f"{rec.t[i]:6.2f} / {rec.t[-1]:.2f} s   x{speed:g}"
              f"{'   PAUSED' if paused else ''}{'' if ghost else '   (ghost off)'}",
              f"vx {c[0]:+.2f}  vy {c[1]:+.2f}  wz {c[2]:+.2f}"
              f"{'   step in place' if rec.step_in_place[i] else ''}",
              f"{nose:+5.1f} nose-down   {right:+5.1f} right-down",
              "pos / target [rad]   vel [rad/s]   torque [Nm]"]
    for k, j in enumerate(rec.joints):
        v = rec.vel[i, k]
        flag = ("  E-STOP" if vel_lim and abs(v) > vel_lim
                else "  !" if abs(v) > SOFT_VEL_RAD else "")
        labels.append(LABELS.get(j, j))
        values.append(f"{rec.pos[i, k]:+.2f} / {rec.target[i, k]:+.2f}   "
                      f"{v:+5.2f}   {rec.torque[i, k]:+5.2f}{flag}")
    return "\n".join(labels), "\n".join(values)


def add_ghost(model, ghost_data, opt, scn) -> None:
    """The ghost's legs into `scn` (the viewer's user_scn), tinted. The base body is
    left out: the ghost shares its pose, so it would only tint the real one."""
    first = scn.ngeom
    mujoco.mjv_addGeoms(model, ghost_data, opt, mujoco.MjvPerturb(),
                        mujoco.mjtCatBit.mjCAT_DYNAMIC, scn)
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    for g in range(first, scn.ngeom):
        geom = scn.geoms[g]
        on_base = (geom.objtype == mujoco.mjtObj.mjOBJ_GEOM
                   and model.geom_bodyid[geom.objid] == base)
        geom.rgba[:] = (0, 0, 0, 0) if on_base else GHOST_RGBA


class Player:
    """The playback clock: which recorded step to show, from the wall clock and the
    keys pressed. `step(now, keys)` -> the index into the recording."""

    def __init__(self, rec: Recording, i0: int, i1: int, speed: float = 1.0,
                 loop: bool = False, ghost: bool = True):
        self.rec, self.i0, self.i1, self.loop, self.ghost = rec, i0, i1, loop, ghost
        self.speed = min(SPEEDS, key=lambda s: abs(math.log(s / max(speed, 1e-3))))
        self.paused, self.play_t, self.last = False, float(rec.t[i0]), None

    def step(self, now: float, keys=()) -> int:
        rec, t0, t1 = self.rec, float(self.rec.t[self.i0]), float(self.rec.t[self.i1])
        for key in keys:
            if key == KEY_SPACE:
                self.paused = not self.paused
                if not self.paused and self.play_t >= t1:
                    self.play_t = t0
            elif key in (KEY_RIGHT, KEY_LEFT):
                sign = 1 if key == KEY_RIGHT else -1
                self.play_t += sign * (rec.control_dt if self.paused else 1.0)
            elif key in (KEY_UP, KEY_DOWN):
                k = SPEEDS.index(self.speed) + (1 if key == KEY_UP else -1)
                self.speed = SPEEDS[min(max(k, 0), len(SPEEDS) - 1)]
            elif key == KEY_HOME:
                self.play_t = t0
            elif key == KEY_END:
                self.ghost = not self.ghost
        if not self.paused and self.last is not None:
            self.play_t += (now - self.last) * self.speed
        self.last = now
        if self.play_t > t1:
            if self.loop and not self.paused:
                self.play_t = t0
            else:
                self.play_t, self.paused = t1, True
        self.play_t = max(self.play_t, t0)
        i = int(np.searchsorted(rec.t, self.play_t + 1e-9, "right")) - 1
        return min(max(i, self.i0), self.i1)


def play(model, rec: Recording, player: Player, poser: Poser, launch,
         frame_s: float = 1 / 60) -> None:
    """The viewer loop until its window closes. `launch` is
    mujoco.viewer.launch_passive (tests: a fake)."""
    data, ghost_data = mujoco.MjData(model), mujoco.MjData(model)
    vel_lim = vel_trip_limit()
    keys: List[int] = []
    keys_lock = threading.Lock()

    def on_key(key: int) -> None:         # the viewer's thread
        with keys_lock:
            keys.append(key)

    with launch(model, data, key_callback=on_key) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                                       "body")
            viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 1.2, -12, 140
        while viewer.is_running():
            with keys_lock:
                pressed, keys[:] = list(keys), []
            i = player.step(time.monotonic(), pressed)
            with viewer.lock():
                poser.pose(data, i)
                viewer.user_scn.ngeom = 0
                if player.ghost:
                    poser.pose(ghost_data, i, "target", base_from=data)
                    add_ghost(model, ghost_data, viewer.opt, viewer.user_scn)
            viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                              *overlay(rec, i, player.speed, player.paused, player.ghost,
                                       vel_lim)))
            viewer.sync()
            time.sleep(frame_s)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", help="a run_policy.py --record .npz")
    ap.add_argument("--start", type=float, default=0.0, help="start here [s]")
    ap.add_argument("--end", type=float, default=None, help="stop here [s]")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="playback speed (1 = real time; 1/16 .. 4)")
    ap.add_argument("--loop", action="store_true", help="start over at the end")
    ap.add_argument("--no-ghost", action="store_true", help="hide the policy's targets")
    ap.add_argument("--no-floor", action="store_true",
                    help="no floor: the base stays at the origin")
    ap.add_argument("--keep-yaw", action="store_true",
                    help="show the IMU's heading too (no magnetometer: it drifts)")
    ap.add_argument("--boxes", action="store_true", help="show the collision boxes")
    ap.add_argument("--summary", action="store_true", help="print the summary, no viewer")
    args = ap.parse_args(argv)

    rec = load_recording(args.recording)
    print("\n".join(summary(rec)), flush=True)
    if args.summary:
        return

    i0 = int(np.searchsorted(rec.t, args.start))
    i1 = rec.n - 1 if args.end is None else int(np.searchsorted(rec.t, args.end, "right")) - 1
    i0, i1 = min(max(i0, 0), rec.n - 1), min(max(i1, 0), rec.n - 1)
    if i1 <= i0:
        raise SystemExit(f"--start {args.start} / --end {args.end}: nothing to play")

    import mujoco.viewer
    model = build_view_model(boxes=args.boxes, floor=not args.no_floor)
    poser = Poser(model, rec, floor=not args.no_floor, keep_yaw=args.keep_yaw)
    player = Player(rec, i0, i1, speed=args.speed, loop=args.loop, ghost=not args.no_ghost)
    print("keys: Space pause/play, Right/Left +/-1 s (paused: one step), Up/Down speed, "
          "Home start, End ghost", flush=True)
    try:
        play(model, rec, player, poser, mujoco.viewer.launch_passive)
    except KeyboardInterrupt:
        pass
    # The GLFW viewer can crash in interpreter teardown (visualize_hardware.py, run_policy.py).
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
