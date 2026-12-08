"""
sim2sim.py — run a trained mjlab policy (policies/dodo_velocity/) through the deploy
stack against a real-time MuJoCo robot, the way it would start on the hardware, and
check it.

    1. sim_service.py --scene      dodo_assets' scene.xml: the model the policy was
                                   trained on (test_mjlab_policy.py compares them),
                                   PD in the "drives" at 1 kHz, drive torque limits,
                                   states 200 Hz, IMU in the chip frame + AXIS_REMAP
    2. enable                      bumpless (floor: already holding its start pose;
                                   --gantry: hanging limp, enabled in the air)
    3. ramp                        tools/dodo_startup.py's: smoothstep from the held
                                   targets to the policy's default pose (`home`; --pose:
                                   that keyframe) over --ramp s at 50 Hz, then settle
                                                                     (ZmqEnv.reset)
    4. hold                        command that pose for --hold s; with --gantry the
                                   rope is paid out until the feet carry the robot,
                                   then released                     (ZmqEnv.hold_start_pose)
    5. policy                      50 Hz through ZmqEnv/run_policy's loop, commands
                                   from --schedule, or from the arrow keys in the
                                   viewer window with --teleop; with --takeover (0.5 s
                                   with --pose) its targets blended in from the held ones

i.e. `dodo_startup.py --pose home --ramp 5`, with the policy taking over where
dodo_startup would hold. `--pose stand` is `run_policy.py --pose stand`, the start for
a policy whose default pose tips over under PD (dodo_assets' measured model). Then a report: velocity tracking per schedule segment
(sim-only ground truth), steps per second (foot touchdowns, both feet: ~0 standing
still, ~3.3 at the 0.6 s gait clock), falls, and the peak joint speed / torque
against what motor_service trips on (over-speed e-stop, motor idle). Exit status 1
if it fell or anything would have tripped.

A policy trained with the gait switch (phase_gate "gait_switch") steps in place on
a zero command with the switch on: schedule entries "t:0,0,0,step". Its default
schedule has a step-in-place segment from standing and one from walking.

EVERY TOPIC RUNS ON FREE PORTS chosen here (also for the sim_service child): this
tool can never reach a motor_service running on this machine.

    python3 tools/sim2sim.py --policy policies/dodo_velocity/<run>/exported/policy.onnx
    python3 tools/sim2sim.py --policy ... --gantry --render
    python3 tools/sim2sim.py --policy ... --gantry --pose stand    # the robot's start
    python3 tools/sim2sim.py --policy ... --schedule "0:0,0,0; 2:0.4,0,0; 8:0,0,0"
    python3 tools/sim2sim.py --policy ... --schedule "0:0,0,0; 3:0,0,0,step; 8:0,0,0"
    python3 tools/sim2sim.py --policy ... --extra-latency-ms 10 --drop 0.02
    python3 tools/sim2sim.py --policy ... --teleop      # drive it from the viewer

--render opens MuJoCo's viewer (sim_service's; the camera follows the robot, Esc
frees it). --teleop opens it too and takes the command from keys pressed in its
window (click it first) until the window is closed, Ctrl+C, or --duration:

    Up / Down          vx  +/- 0.1 m/s        (forward / backward)
    Left / Right       wz  +/- 0.2 rad/s      (turn left / right)
    Delete / Page Down vy  +/- 0.1 m/s        (sideways left / right)
    End                stop (0, 0, 0), stand still
    Home               step in place on / off (a policy with the gait switch)

Every press is one step (holding a key repeats it); the command stays clamped
into the policy's trained ranges.
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

import dodo_ipc as ipc  # noqa: E402
from rl_env import OnnxPolicy, PolicyContract  # noqa: E402
from run_policy import check_stats, command_at, parse_schedule  # noqa: E402

DEFAULT_SCHEDULE = ("0:0,0,0; 3:0.3,0,0; 9:0.5,0,0; 13:0,0,0.6; 17:0,0.2,0; "
                    "21:-0.2,0,0; 25:0,0,0")
DEFAULT_DURATION_S = 29.0
# A policy with the gait switch: stand, step in place, walk/turn/sideways/back, step
# in place (from walking), stand. Same as unitree_rl_mjlab's scripts/eval_dodo.py.
DEFAULT_SCHEDULE_GAIT = ("0:0,0,0; 3:0,0,0,step; 7:0.3,0,0; 11:0.5,0,0; 15:0,0,0.6; "
                         "19:0,0.2,0; 23:-0.2,0,0; 27:0,0,0,step; 31:0,0,0")
DEFAULT_DURATION_GAIT_S = 35.0
FALL_TILT_DEG = 45.0
FALL_BASE_Z = 0.25
SETTLE_S = 1.0          # per segment, ignored when averaging the tracking

# --teleop: GLFW key codes as the viewer reports them (presses and key repeat only,
# never releases: so every press steps the command instead of holding it).
KEY_DELETE, KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 261, 262, 263, 264, 265
KEY_PAGE_DOWN, KEY_HOME, KEY_END = 267, 268, 269
TELEOP_STEPS = {            # key: (command index, step); command = (vx, vy, wz)
    KEY_UP: (0, +0.1), KEY_DOWN: (0, -0.1),
    KEY_DELETE: (1, +0.1), KEY_PAGE_DOWN: (1, -0.1),
    KEY_LEFT: (2, +0.2), KEY_RIGHT: (2, -0.2),
}
TELEOP_HELP = ("Up/Down: vx +/-0.1 m/s   Left/Right: turn +/-0.2 rad/s   "
               "Delete/PageDown: sideways +/-0.1 m/s   End: stop")
TELEOP_HELP_GAIT = "   Home: step in place on/off"


def teleop_command(cmd, keys, ranges=None) -> tuple:
    """(vx, vy, wz) after the viewer's key presses `keys`, each component clamped
    into the policy's command `ranges` ((lo, hi) per component) when given."""
    c = list(cmd)
    for key in keys:
        if key == KEY_END:
            c = [0.0, 0.0, 0.0]
        elif key in TELEOP_STEPS:
            i, step = TELEOP_STEPS[key]
            v = c[i] + step
            if ranges:
                v = min(max(v, ranges[i][0]), ranges[i][1])
            c[i] = round(v, 3)
    return tuple(c)


def teleop_step(step: bool, keys) -> bool:
    """The step-in-place switch after the viewer's key presses: Home toggles it, End
    (stop) turns it off."""
    for key in keys:
        if key == KEY_HOME:
            step = not step
        elif key == KEY_END:
            step = False
    return step


def viewer_keys(ctl, sim: subprocess.Popen):
    """Keys pressed in sim_service's viewer since the last call ([] if its ctl was
    slow to answer); None once sim_service has exited, which it does when its
    viewer window is closed."""
    if sim.poll() is not None:
        return None
    try:
        return ctl.request("keys", timeout_s=0.5)["keys"]
    except TimeoutError:
        try:
            sim.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            print("[sim2sim] sim_service's ctl didn't answer `keys` in 0.5 s")
            return []
        return None


def isolate_ports() -> dict:
    """A free port for every topic, in os.environ (inherited by the sim_service
    child), never the defaults."""
    ports = {}
    for topic in ipc.DEFAULT_PORTS:
        while True:
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                port = s.getsockname()[1]
            if port not in ipc.DEFAULT_PORTS.values() and port not in ports.values():
                break
        ports[topic] = port
        os.environ[f"DODO_ZMQ_PORT_{topic.upper()}"] = str(port)
    return ports


def start_sim(args, log_path: Path) -> subprocess.Popen:
    cmd = [sys.executable, str(REPO / "sim_service.py"), "--scene", "--start", args.start,
           "--log-level", "WARNING"]
    if args.gantry:
        cmd += ["--gantry", "--require-enable"]
    if args.render:
        cmd += ["--render"]
    if args.extra_latency_ms:
        cmd += ["--extra-latency-ms", str(args.extra_latency_ms)]
    if args.drop:
        cmd += ["--drop", str(args.drop)]
    log = open(log_path, "w")
    # Its own session: Ctrl+C stops only this script, which then disables and ends
    # the sim itself (finally in main).
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=REPO,
                         start_new_session=True)
    ctl = ipc.CtlClient()
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20.0:
            if p.poll() is not None:
                raise SystemExit(f"sim_service exited ({p.returncode}): see {log_path}")
            try:
                if ctl.request("status", timeout_s=0.5).get("ok"):
                    return p
            except Exception:
                ctl.close()
                ctl = ipc.CtlClient()
            time.sleep(0.2)
        p.kill()
        raise SystemExit(f"sim_service didn't answer within 20 s: see {log_path}")
    finally:
        ctl.close()


def segments(schedule, duration):
    """[(t0, t1, cmd, step)] of a run_policy schedule cut at `duration`."""
    out = []
    for i, (t0, cmd, step) in enumerate(schedule):
        t1 = schedule[i + 1][0] if i + 1 < len(schedule) else duration
        if t1 > t0:
            out.append((t0, t1, cmd, step))
    return out


def step_rate(track: np.ndarray, t0: float, t1: float) -> float:
    """Touchdowns per second (both feet) in [t0, t1) from the (t, ..., touchdowns)
    rows of the status polls; nan with fewer than two polls."""
    sel = (track[:, 0] >= t0) & (track[:, 0] < t1)
    if sel.sum() < 2:
        return float("nan")
    rows = track[sel]
    return float((rows[-1, 3] - rows[0, 3]) / (rows[-1, 0] - rows[0, 0]))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", required=True, help="an mjlab policy.onnx")
    ap.add_argument("--schedule", default=None,
                    help='"t:vx,vy,wz[,step]; ..." (t in s after the policy took over; '
                         '`step`: step in place on a zero command). Default: a tour of '
                         'the trained commands, with step in place if the policy can')
    ap.add_argument("--duration", type=float, default=None,
                    help=f"seconds of policy (default {DEFAULT_DURATION_S:.0f}, "
                         f"{DEFAULT_DURATION_GAIT_S:.0f} with the gait schedule; "
                         "--teleop: until the viewer is closed)")
    ap.add_argument("--start", default="stand", choices=["stand", "straight", "home"],
                    help="keyframe the robot starts in (floor: standing in it). With the "
                         "measured COM (dodo_assets 2026-12-04) only `stand` stands under "
                         "PD on the floor; use --gantry for the others")
    ap.add_argument("--gantry", action="store_true",
                    help="start hanging limp from the gantry: enable, ramp in the air, "
                         "lower until the feet carry it, release, then the policy")
    ap.add_argument("--ramp", type=float, default=5.0,
                    help="ramp to the policy's default pose (--pose: that pose) [s]")
    ap.add_argument("--hold", type=float, default=2.0,
                    help="hold that pose this long before the policy [s] (--gantry: "
                         "after the release)")
    ap.add_argument("--pose", default=None,
                    help="ramp to and hold this keyframe instead of the policy's default "
                         "pose, as run_policy.py --pose: `stand`, the floor stand")
    ap.add_argument("--takeover", type=float, default=None, metavar="S",
                    help="as run_policy.py --takeover: blend the policy's targets in "
                         "from the held ones over S seconds (default 0.5 with --pose, "
                         "else 0)")
    ap.add_argument("--render", action="store_true", help="open the MuJoCo viewer")
    ap.add_argument("--teleop", action="store_true",
                    help="open the viewer and take the command from the arrow keys "
                         "pressed in it instead of --schedule (keys: see above)")
    ap.add_argument("--extra-latency-ms", type=float, default=0.0,
                    help="sim_service: outbound latency on states + imu")
    ap.add_argument("--drop", type=float, default=0.0,
                    help="sim_service: probability of dropping each outbound message")
    args = ap.parse_args(argv)
    if args.teleop:
        args.render = True

    contract = PolicyContract.from_onnx(args.policy)
    policy = OnnxPolicy(args.policy)
    if policy.obs_dim != contract.obs_dim:
        raise SystemExit(f"{args.policy}: obs_dim {policy.obs_dim} != contract {contract.obs_dim}")
    gait_default = args.schedule is None and contract.can_step_in_place
    if args.duration is None and not args.teleop:
        args.duration = DEFAULT_DURATION_GAIT_S if gait_default else DEFAULT_DURATION_S
    schedule = parse_schedule(args.schedule or (DEFAULT_SCHEDULE_GAIT if gait_default
                                                else DEFAULT_SCHEDULE))
    if any(step for _, _, step in schedule) and not contract.can_step_in_place:
        raise SystemExit(f"{args.policy}: this policy wasn't trained to step in place "
                         f"(phase_gate '{contract.phase_gate}'): drop `step`")
    hold = args.hold
    takeover = args.takeover if args.takeover is not None else (0.5 if args.pose else 0.0)
    if takeover < 0:
        raise SystemExit(f"--takeover {takeover}: must be >= 0")
    start_pose, pose_label = None, "the policy's default pose"
    if args.pose:
        import assets
        try:
            start_pose = assets.scene_pose(args.pose)
        except (KeyError, FileNotFoundError) as e:
            raise SystemExit(str(e))
        pose_label = f"`{args.pose}`"

    ports = isolate_ports()
    log_path = Path(tempfile.gettempdir()) / f"sim2sim_sim_service_{os.getpid()}.log"
    print(f"[sim2sim] {Path(args.policy)} (dodo_assets {contract.metadata.get('dodo_assets', '?')})")
    print(f"[sim2sim] private ports {ports}; sim_service log {log_path}")
    sim = start_sim(args, log_path)

    from zmq_env import ZmqEnv
    ctl = ipc.CtlClient()
    env = None
    samples = []        # (t, cmd(3), lin_vel(3), gyro_z)
    track = []          # (t, base_z, tilt_deg, touchdowns (both feet))
    t_policy = 0.0
    try:
        print(f"[sim2sim] enable, ramp {args.ramp:.1f}s to {pose_label} "
              f"({'gantry' if args.gantry else 'floor, from ' + repr(args.start)})")
        rep = ctl.request("enable")
        if not rep.get("ok"):
            raise SystemExit(f"enable failed: {rep}")
        env = ZmqEnv(obs_cfg=contract, command=(0.0, 0.0, 0.0),
                     control_dt=contract.step_dt, startup_ramp_s=args.ramp,
                     start_pose=start_pose, takeover_s=takeover)
        env.reset()

        # Gantry (test_sim_scene's procedure): pay out 2 cm of rope every 0.25 s; once
        # two settled readings in a row find every rope slack, the feet carry the
        # robot: release, and hold --hold s more. (Not the reply to `lower` itself:
        # right after paying out, the robot is still dropping and the ropes read slack.)
        g = {"released_at": None, "next": 0.5, "slack": 0}

        def lower(k: int) -> None:
            t = k * env.control_dt
            if not args.gantry or g["released_at"] is not None or t < g["next"]:
                return
            g["next"] = t + 0.25
            if ctl.request("gantry").get("taut", 1) == 0:
                g["slack"] += 1
                if g["slack"] >= 2:
                    ctl.request("gantry", release=True)
                    g["released_at"] = t
                    print(f"[sim2sim] feet on the floor: gantry released at t={t:.2f}s")
                return
            g["slack"] = 0
            if t > 15.0:
                raise SystemExit("the feet never carried the robot (15 s of lowering)")
            ctl.request("gantry", lower=0.02)

        tick = {"k": 0}

        def done() -> bool:
            tick["k"] += 1
            if not args.gantry:
                return False
            r = g["released_at"]
            return r is not None and tick["k"] * env.control_dt >= r + hold

        print(f"[sim2sim] hold {pose_label} {hold:.1f}s"
              + (" after the feet carry the robot" if args.gantry else ""))
        env.hold_start_pose(hold if not args.gantry else float("inf"),
                            on_tick=lower, until=done)
        st = ctl.request("status")["sim"]
        print(f"[sim2sim] standing: base z {st['base_z']:.3f} m, tilt {st['tilt_deg']:.1f} deg;"
              " policy " + (f"for {args.duration:.0f}s" if args.duration else
                            "until the viewer is closed or Ctrl+C")
              + (f", blended in over {takeover:.2f}s" if takeover else ""))
        if args.teleop:
            print(f"[sim2sim] teleop (click the viewer window first): {TELEOP_HELP}"
                  + (TELEOP_HELP_GAIT if contract.can_step_in_place else ""))
            viewer_keys(ctl, sim)       # drop the presses from before the policy
            schedule = []               # the commands as driven, for the report

        obs = env.get_observation()
        n = int(round(args.duration / env.control_dt)) if args.duration else None
        current = None
        k = 0
        try:
            while n is None or k < n:
                t = k * env.control_dt
                if args.teleop:
                    keys = viewer_keys(ctl, sim)
                    if keys is None:
                        print(f"[t={t:5.2f}s] sim_service exited ({sim.returncode}): "
                              "viewer window closed")
                        break
                    prev_cmd, prev_step = current or ((0.0, 0.0, 0.0), False)
                    cmd = teleop_command(prev_cmd, keys, contract.command_ranges)
                    step = (teleop_step(prev_step, keys) if contract.can_step_in_place
                            else False)
                else:
                    cmd, step = command_at(schedule, t)
                if (cmd, step) != current:
                    env.set_command(cmd)
                    env.set_step_in_place(step)
                    obs = env.get_observation()
                    current = (cmd, step)
                    shown = [round(float(x), 3) for x in env.command]    # clamped
                    if args.teleop:
                        schedule.append((t, tuple(shown), step))
                    gait = ("" if any(shown) else
                            "  (stepping in place)" if env.gait_on else "  (standing still)")
                    print(f"[t={t:5.2f}s] command {shown}{gait}")
                obs = env.step(policy(obs))
                imu = env._imu
                samples.append((t, *env.command.tolist(), *imu.lin_vel, imu.gyro[2]))
                k += 1
                if k % 10 == 1:
                    s = ctl.request("status")["sim"]
                    downs = s["while_enabled"].get("touchdowns", {})
                    track.append((t, s["base_z"], s["tilt_deg"], sum(downs.values())))
                    if s["tilt_deg"] > FALL_TILT_DEG or s["base_z"] < FALL_BASE_Z:
                        print(f"[t={t:5.2f}s] FELL: base z {s['base_z']:.3f} m, "
                              f"tilt {s['tilt_deg']:.1f} deg")
                        break
        except KeyboardInterrupt:
            print(f"\n[t={k * env.control_dt:5.2f}s] stopped (Ctrl+C)")
        except (RuntimeError, TimeoutError):
            # The viewer closed between two key polls: sim_service is going away.
            try:
                sim.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass
            if not (args.teleop and sim.poll() is not None):
                raise
            print(f"[t={k * env.control_dt:5.2f}s] sim_service exited "
                  f"({sim.returncode}): viewer window closed")
        t_policy = k * env.control_dt
    finally:
        stats = dict(env.stats) if env is not None else {}
        loop = env._loop.stats_str() if env is not None else ""
        if env is not None:
            env.close()                       # disables
        ctl.close()
        sim.terminate()
        try:
            sim.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            sim.kill()

    # --- report --------------------------------------------------------------
    a = np.array(samples, dtype=np.float64).reshape(-1, 8)
    tr = np.array(track, dtype=np.float64).reshape(-1, 4)
    fell = bool(len(tr) and ((tr[:, 2] > FALL_TILT_DEG).any() or (tr[:, 1] < FALL_BASE_Z).any()))
    print(f"\n[sim2sim] {t_policy:.1f}s of policy; {loop}")
    print("tracking per segment (mean after the first "
          f"{SETTLE_S:.0f}s; vx/vy from the sim's ground-truth IMU velocity, wz the gyro):")
    print("   t [s]       command (vx, vy, wz)        measured (vx, vy, wz)    max tilt"
          "   steps/s")
    for t0, t1, cmd, step in segments(schedule, t_policy):
        sel = (a[:, 0] >= t0 + SETTLE_S) & (a[:, 0] < t1)
        if not sel.any():
            continue
        m = a[sel][:, [4, 5, 7]].mean(axis=0)
        tsel = (tr[:, 0] >= t0) & (tr[:, 0] < t1)
        tilt = tr[tsel, 2].max() if tsel.any() else float("nan")
        rate = step_rate(tr, t0 + SETTLE_S, t1)
        print(f"  {t0:5.1f}-{t1:5.1f}  ({cmd[0]:+.2f}, {cmd[1]:+.2f}, {cmd[2]:+.2f})"
              f"   ->   ({m[0]:+.2f}, {m[1]:+.2f}, {m[2]:+.2f})      {tilt:5.1f} deg"
              f"   {rate:4.1f}{'   step in place' if step else ''}")
    if len(tr):
        print(f"base height {tr[:, 1].min():.3f}-{tr[:, 1].max():.3f} m, "
              f"max tilt {tr[:, 2].max():.1f} deg")
    lines, ok = check_stats(stats)
    print("peak joint speed / torque under the policy "
          f"({'nothing would trip' if ok else 'WOULD TRIP on the robot'}):")
    print("\n".join(lines))
    verdict = "FELL" if fell else ("TRIPS" if not ok else "OK")
    print(f"[sim2sim] {verdict}")
    return 0 if verdict == "OK" else 1


if __name__ == "__main__":
    sys.exit(main())
