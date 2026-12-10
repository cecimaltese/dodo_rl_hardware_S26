"""
dodo_startup.py — rehearse the full power-on routine, WITHOUT a policy.

The startup convention: the ODrives zero their encoders at power-up, so each
session their angle comes from a reference pose the knees and ankles are put in by
hand (fleet_config.REFERENCE_POSES: `straight`, legs hanging straight; `sit`,
folded against the hard stops, is blocked for now), or from homing them against
their stops (--home: motor_service `home`, the drive's current capped). This tool
then:

    1. status      sanity: who is there, what do they read
    1b. odrive_calibrate   with --odrive-calibrate, once per power-up: the drives'
                   own motor/encoder calibration (THE KNEE/ANKLE MOTORS MOVE:
                   8-16 deg and back; legs hanging free). Without it they refuse
                   closed loop, and `enable` says so.
    2. calibrate   the ODrives' zero from a reference pose the knees/ankles are
                   in (--ref-pose, default `straight`: legs hanging straight);
                   skipped if already calibrated. With --home: homing instead
                   (fleet_config.HOMING_SETS_ZERO), or, until the homing stops are
                   re-measured, after it, measuring them (the frame stays)
    3. enable      bumpless; the service slowly unparks joints into the
                   safety band
    4. ramp        smoothstep all joints to the stand pose (--pose: a dodo_assets
                   scene.xml keyframe, `home` by default, or `default` = the
                   vendored stand policy's rl_env.DEFAULT_JOINT_POS), adjusted by
                   --legs-back / --squat / --stance (adjust_pose)
    5. hold        stand there, printing state, until Ctrl-C / --hold-secs
    6. park        ramp gently BACK toward the boot pose, then disable —
                   the legs fold instead of collapsing (skip: --no-park)

This is exactly what `run_policy.py --backend zmq` does in reset() (steps 4–5
become the policy); rehearse here first. Works against sim_service too.

    python3 tools/dodo_startup.py                 # full ritual, asks first
    python3 tools/dodo_startup.py --ramp 8 --yes  # slower, no questions
    python3 tools/dodo_startup.py --pose straight # any scene.xml keyframe
    python3 tools/dodo_startup.py --legs-back 0.1 # `home`, legs swung back 0.1 rad:
                                                  # COM ~35 mm forward over the feet
    python3 tools/dodo_startup.py --pose stand --hip-steps 0.04
                                                  # HANGING: the hips' step test, each
                                                  # hip joint 0.04 rad and back, recorded

On the floor the PD stand only holds with the COM over the middle of the feet: in
dodo_assets' model, from ~10 to ~65 mm in front of the heel (feet 95 mm long). `home`
tips over BACKWARDS on the robot (2026-11-25) although the model puts its COM there,
so the real robot's sits further back. --legs-back moves it forward; steps of 0.05
(~17 mm) can't jump over that window. HANDOFF log 2026-11-25.

The robot's floor stand (2026-11-25; the sim, with the CAD model's COM, tips forwards
in it):

    python3 tools/dodo_startup.py --pose home --stance 0.1 --legs-back 0.2 --squat 0.175
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import assets  # noqa: E402
import dodo_ipc as ipc  # noqa: E402
import fleet_config  # noqa: E402
import real2sim  # noqa: E402
from rl_env import DEFAULT_JOINT_POS  # noqa: E402


# What each reference pose means at the robot, for the `calibrate` prompt.
REF_POSE_HOWTO = {
    "sit": ("sit: BOTH knees folded fully and BOTH ankles folded fully toe-down, each "
            "PRESSED against its hard stop and held still. Press firmly but don't slam "
            "a joint into its stop: the left knee's transmission has slipped that way "
            "(HANDOFF 2026-11-26 (e))."),
    "straight": ("straight: legs hanging straight down, thigh and shank in line (the "
                 "knee housing juts forward), soles level."),
}


def stand_pose(name: str) -> dict:
    """{joint: rad} for --pose: `default` = the vendored stand policy's default pose,
    anything else a keyframe of dodo_assets' scene.xml (Shafeef's `home`, `straight`)."""
    return dict(DEFAULT_JOINT_POS) if name == "default" else assets.scene_pose(name)


def adjust_pose(pose: dict, legs_back: float = 0.0, squat: float = 0.0,
                stance: float = 0.0) -> dict:
    """`pose` with three adjustments [rad] for standing on the floor. Each keeps the
    soles parallel to the body (per leg, upper_leg + lower_leg + foot is unchanged),
    so with the feet flat on the floor the body stays level. Effects from dodo_assets'
    model (HANDOFF log 2026-11-25):

      legs_back  both legs swing back about the hips: upper_leg +x, foot -x. The feet
                 move back under the body, i.e. the COM moves FORWARD over the feet,
                 ~3.5 mm per 0.01 rad. The fix for tipping over backwards (negative:
                 forwards).
      squat      a deeper crouch: upper_leg +x, lower_leg -2x, foot +x. The hips drop
                 almost straight down over the ankles (~2 cm per 0.1 rad), so the COM
                 hardly moves over the feet; the knees need ~0.4 Nm more per 0.1 rad.
      stance     both hips roll outward: hip_left +x, hip_right -x (hip roll + moves
                 the foot left). A wider stance; with no ankle roll, the soles tilt
                 onto their inner edges by x. Adds nothing fore-aft.
    """
    out = dict(pose)
    for side in ("left", "right"):
        out[f"upper_leg_{side}"] += legs_back + squat
        out[f"lower_leg_{side}"] -= 2.0 * squat
        out[f"foot_{side}"] += squat - legs_back
    out["hip_left"] += stance
    out["hip_right"] -= stance
    return out


# --hip-steps: the hips' response to a known target step, robot hanging (HANDOFF log
# 2026-12-09 (g)). The Damiao hips' torque lagged their PD in the policy runs (log (e)),
# but hand pushes on the hanging robot swing it instead of bending a hip: a commanded
# step is a known input, and the leg's motion after it shows the real stiffness,
# damping and delay (compare: the same run against sim_service --scene --gantry).
HIP_STEP_JOINTS = ("hip_left", "hip_right", "upper_leg_left", "upper_leg_right")
HIP_STEP_OUT = {"hip_left": +1.0, "hip_right": -1.0}   # hip rolls step outward (--stance)
HIP_STEP_MAX_RAD = 0.08
HIP_STEP_SETTLE_S = 1.0      # holding before the first step
HIP_STEP_ON_S = 0.6          # each step held this long, then back for HIP_STEP_OFF_S
HIP_STEP_OFF_S = 0.6
HIP_STEP_REPEATS = 2


def hip_step_plan(delta: float, joints=HIP_STEP_JOINTS) -> list:
    """[(t_on, t_off, joint, offset [rad])], seconds into the hold: one joint at a time,
    its target `delta` away (a hip roll outward, a hip pitch +) and back,
    HIP_STEP_REPEATS times each."""
    plan, t = [], HIP_STEP_SETTLE_S
    for j in joints:
        for _ in range(HIP_STEP_REPEATS):
            plan.append((t, t + HIP_STEP_ON_S, j, HIP_STEP_OUT.get(j, 1.0) * delta))
            t += HIP_STEP_ON_S + HIP_STEP_OFF_S
    return plan


def hip_step_offsets(plan: list, t: float) -> dict:
    """{joint: target offset [rad]} in force `t` s into the hold."""
    return {j: off for t_on, t_off, j, off in plan if t_on <= t < t_off}


def hip_steps_end(plan: list) -> float:
    """When the plan is over (the last step back, settled), s into the hold."""
    return plan[-1][1] + HIP_STEP_OFF_S if plan else 0.0


class StateRecorder:
    """Every motor_states message (200 Hz from motor_service), with its arrival time,
    in a thread: the control loop's conflating subscriber sees only the newest."""

    def __init__(self):
        import threading
        self.rows = []
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        sub = ipc.Subscriber(ipc.TOPIC_MOTOR_STATES, conflate=False)
        try:
            while not self._stop.is_set():
                m = sub.recv(timeout_s=0.1)
                if m is not None:
                    self.rows.append((time.monotonic(), list(m.pos), list(m.vel),
                                      list(m.torque), m.global_flags))
        finally:
            sub.close()

    def start(self) -> None:
        self._th.start()

    def stop(self) -> None:
        self._stop.set()
        self._th.join(timeout=1.0)


def save_hip_steps(path: str, rec: StateRecorder, cmd_log: list, plan: list,
                   delta: float, t0: float) -> None:
    """The step test's raw record, times in s since the hold started (t0)."""
    import numpy as np
    rows = rec.rows
    np.savez_compressed(
        path, st_t=np.array([r[0] - t0 for r in rows]),
        pos=np.array([r[1] for r in rows]), vel=np.array([r[2] for r in rows]),
        torque=np.array([r[3] for r in rows]), flags=np.array([r[4] for r in rows]),
        cmd_t=np.array([c[0] - t0 for c in cmd_log]), cmd=np.array([c[1] for c in cmd_log]),
        wire_joints=np.array(ipc.JOINT_ORDER), delta=np.array(delta),
        plan_t_on=np.array([p[0] for p in plan]), plan_t_off=np.array([p[1] for p in plan]),
        plan_joint=np.array([p[2] for p in plan]), plan_offset=np.array([p[3] for p in plan]))
    print(f"[steps] {len(rows)} motor_states, {len(cmd_log)} commands -> {path}")


def outside_band(pose: dict, bands: dict) -> list:
    """[(joint, target, (lo, hi))] for the targets outside their joint's command band
    ({joint: (lo, hi) or None}; None = no band known). The service clamps such a
    target to the band edge, which would quietly bend the pose: the feet would no
    longer be parallel to the body."""
    return [(j, q, tuple(bands[j])) for j, q in pose.items()
            if bands.get(j) is not None and not bands[j][0] <= q <= bands[j][1]]


def command_bands(joints: dict) -> dict:
    """{joint: (lo, hi)} where the service will clamp commands: its own `band_rad` from
    `status` (motor_service reports it), else real2sim.command_band (the same
    measured stops minus STOP_MARGIN_RAD that sim_service clamps to)."""
    return {j: (joints.get(j, {}).get("band_rad") or real2sim.command_band(j))
            for j in ipc.JOINT_ORDER}


def smoothstep(s: float) -> float:
    s = min(1.0, max(0.0, s))
    return 3.0 * s * s - 2.0 * s * s * s


def fresh_states(sub: ipc.Subscriber, timeout_s: float = 2.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        m = sub.latest()
        if m is not None:
            return m
        time.sleep(0.02)
    raise SystemExit("no motor_states — is motor_service (or sim_service) running?")


def wait_for_drives(ctl: ipc.CtlClient, timeout_s: float = 60.0) -> None:
    """After odrive_calibrate: until every ODrive is back in IDLE (and at least 1 s,
    so a heartbeat from before the request can't pass), then each must say SUCCESS.
    A service without drive reports (sim_service) passes at once."""
    t0 = time.monotonic()
    while True:
        joints = ctl.request("status").get("joints", {})
        drives = {n: j["drive"] for n, j in joints.items() if "drive" in j}
        if not drives:
            return
        busy = {n: d["state"] for n, d in drives.items() if d["state"] != "IDLE"}
        print(f"\r  {'calibrating ' + ', '.join(sorted(busy)) if busy else 'done'}   ",
              end="", flush=True)
        if not busy and time.monotonic() - t0 > 1.0:
            print()
            failed = {n: d for n, d in drives.items() if d["procedure_result"] != "SUCCESS"}
            if failed:
                hint = ("\n  PHASE_RESISTANCE_OUT_OF_RANGE: no current flows through that "
                        "motor: check its phase wires / connector."
                        if any(d["procedure_result"] == "PHASE_RESISTANCE_OUT_OF_RANGE"
                               for d in failed.values()) else "")
                raise SystemExit("ODrive calibration failed: " + "; ".join(
                    f"{n}: {d['procedure_result']} ({d['errors']})"
                    for n, d in failed.items()) + hint
                    + "\n  To go on without it: motor_service.py --only <the other joints>")
            return
        if time.monotonic() - t0 > timeout_s:
            raise SystemExit(f"\nODrive calibration still running after {timeout_s:.0f} s: {busy}")
        time.sleep(0.3)


HOMING_HOWTO = ("Robot on the gantry, legs hanging FREE (nothing within reach of a "
                "folding or back-swinging knee). Both legs at once, feet first: each "
                "knee/ankle motor slowly pushes its joint into its stops (current capped, "
                "~1 Nm), then the legs swing to `straight` and go limp. ~1 min. Stop "
                "it with tools/dodo_ctl.py disable.")


def homing_table(h: dict) -> str:
    """The per-joint results of a `home` run (status `homing`), as text: each stop's
    angle in the frame the joint ends in (measure mode: the session's `straight`
    frame, the values to adopt) next to joint_calib.py's, the range between them,
    and the push against the cap; marked: a joint the park left short of its pose."""
    rows = [f"  {'joint':16s} {'stop':>4s} {'angle':>8s} {'stored':>8s}   {'far':>3s} "
            f"{'angle':>8s} {'stored':>8s}   {'range':>6s} {'stored':>6s}   push/cap Nm"]
    for n, r in h.get("results", {}).items():
        if "stop_rad" not in r:
            rows.append(f"  {n:16s} {r['stop']:>4s}   (not reached)")
            continue
        far = (f"{r['far']:>3s} {r['far_rad']:+8.3f} {r['far_stored_rad']:+8.3f}   "
               f"{r['range_rad']:6.3f} {r['range_stored_rad']:6.3f}"
               if "far_rad" in r else
               f"{'-':>3s} {'-':>8s} {'-':>8s}   {'-':>6s} {'-':>6s}")
        prev = (f"   (previous frame {r['prev_frame_off_rad']:+.3f})"
                if h.get("mode") == "zero" and "prev_frame_off_rad" in r else "")
        short = (r["range_stored_rad"] - r["range_rad"]) if "range_rad" in r else 0.0
        if short > 0.05:          # e.g. the left knee's dragging bearing (2026-12-09)
            prev += (f"   (range {short:.2f} short"
                     + (f", allowed: {r['range_tol_rad']:.2f}" if "range_tol_rad" in r
                        else "") + ")")
        if r.get("park_reached") is False:      # short of the park pose (2026-12-10)
            prev += (f"   (parked at {r['park_rad']:+.3f}, not `{h.get('park_pose')}`"
                     + (f", pushing {r['park_push_nm']:.2f}"
                        + (f"/{r['park_cap_nm']:.2f}" if "park_cap_nm" in r else "") + " Nm"
                        if "park_push_nm" in r else "") + ": NOT trusted)")
        rows.append(f"  {n:16s} {r['stop']:>4s} {r['stop_rad']:+8.3f} "
                    f"{r['stop_stored_rad']:+8.3f}   {far}   "
                    f"{r['push_nm']:5.2f}/{r['cap_nm']:<5.2f}{prev}")
    return "\n".join(rows)


def wait_for_homing(ctl: ipc.CtlClient, timeout_s: float = 300.0) -> dict:
    """After ctl `home`: its progress until it ends, then its results. SystemExit if it
    failed. A service without homing (sim_service) returns {} at once."""
    t0, last = time.monotonic(), None
    while True:
        h = ctl.request("status").get("homing")
        if not h:
            return {}
        # `phase` names the joints itself (a service from before 2026-12-09: `joint`)
        line = (h["phase"] if "phases" in h or not h.get("joint")
                else f"{h['joint']}: {h['phase']}")
        if line != last:
            print(f"\r  homing {line:80s}", end="", flush=True)
            last = line
        if not h["active"]:
            print()
            print(homing_table(h))
            if h["error"]:
                raise SystemExit(f"homing FAILED: {h['error']}\n  A tripped check "
                                 f"e-stops the service: its log says why; then "
                                 f"tools/dodo_ctl.py estop_reset.")
            short = [n for n, r in h.get("results", {}).items()
                     if r.get("park_reached") is False]
            if h["mode"] == "measure":
                print("  measured: each stop's angle in the frame `calibrate` gave, the "
                      "frame kept. Over a few careful sessions, adopt each joint's mean, "
                      "both stops, with\n    python3 calibrate_joints.py --set-stop "
                      "<joint> lo|hi <rad>   (motor_service stopped, then restarted)")
            else:
                print("  zeros from the stops. CHECK: the legs hang straight now"
                      + (f" ({', '.join(short)} aside: below)" if short else "")
                      + ". A knee or ankle that doesn't has a stop angle in joint_calib.py "
                        "that is off by as much.")
            if short:
                print(f"  NOT at `{h.get('park_pose')}`: {', '.join(short)} (the table says "
                      f"where). Caught on the way, or its drive's commutation is off (lost "
                      f"encoder counts: the left knee, HANDOFF 2026-12-10 (b)); the two look "
                      f"alike, so it is NOT trusted and `enable` refuses it. Next: "
                      f"tools/dodo_ctl.py odrive_calibrate, then home again.")
            if h.get("far"):
                print("  this session's limits: the stops found (status joints.<name>."
                      "stops_rad).")
            return h
        if time.monotonic() - t0 > timeout_s:
            raise SystemExit(f"\nhoming still running after {timeout_s:.0f} s ({line}): "
                             f"tools/dodo_ctl.py disable")
        time.sleep(0.2)


def run_homing(ctl: ipc.CtlClient, yes: bool) -> dict:
    """Ask, start ctl `home` (the service's default mode), wait for it."""
    print(f"\nhoming the knees and ankles: {HOMING_HOWTO}")
    if not yes and input("  go? [y/N] ").strip().lower() not in ("y", "yes"):
        raise SystemExit("aborted (nothing moved).")
    rep = ctl.request("home")
    if not rep.get("ok"):
        raise SystemExit(f"home failed: {rep.get('error')}")
    return wait_for_homing(ctl)


def start_targets(ctl: ipc.CtlClient, states: ipc.MotorStates, present) -> list:
    """Where the first ramp starts: each joint's held TARGET (status `target_rad`), else
    its measured angle. Not the measured angles alone: under load a PD-held joint sags
    below its target, and commanding the sagged angle drops the preload that holds the
    robot up (in sim, 0.7 deg at the ankles tips the PD stand over). Right after a
    bumpless enable the two agree anyway."""
    joints = ctl.request("status").get("joints", {})
    out = []
    for i, name in enumerate(ipc.JOINT_ORDER):
        if name not in present:
            out.append(ipc.NO_COMMAND)
            continue
        t = joints.get(name, {}).get("target_rad")
        out.append(states.pos[i] if t is None else float(t))
    return out


def ramp_to(pub: ipc.Publisher, sub: ipc.Subscriber, loop: ipc.RateLoop,
            q0, q1, duration_s: float, label: str) -> None:
    """Publish smoothstepped wire targets q0 -> q1 (NaN slots stay NaN)."""
    n = max(1, int(round(duration_s / loop.period_s)))
    print(f"[{label}] {duration_s:.1f}s ...")
    for k in range(n + 1):
        a = smoothstep(k / n)
        wire = [q0[i] + a * (q1[i] - q0[i])
                if not (math.isnan(q0[i]) or math.isnan(q1[i])) else ipc.NO_COMMAND
                for i in range(ipc.N_JOINTS)]
        pub.send(ipc.MotorCommands(target_pos=wire))
        st = sub.latest()
        if st is not None and st.estopped:
            raise SystemExit(f"[{label}] service E-STOPPED mid-move — check its log")
        loop.sleep()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--odrive-calibrate", action="store_true",
                    help="first run the ODrives' own calibration (once per power-up; "
                         "the knee/ankle motors MOVE 8-16 deg; legs hanging free)")
    ap.add_argument("--ref-pose", default="straight",
                    help="where the knees/ankles ARE if the service still needs "
                         "`calibrate` (fleet_config.REFERENCE_POSES; default: straight, "
                         "legs hanging straight; sit is blocked for now)")
    ap.add_argument("--home", action="store_true",
                    help="home the knees/ankles against their stops (THE MOTORS MOVE; "
                         "gantry, legs free): their zeros if fleet_config."
                         "HOMING_SETS_ZERO, else after the --ref-pose calibration, "
                         "measuring the stops in its frame")
    ap.add_argument("--pose", default="home",
                    help="stand pose: a scene.xml keyframe (home, straight) or 'default' "
                         "(the vendored stand policy's). Default: home")
    ap.add_argument("--legs-back", type=float, default=0.0, metavar="RAD",
                    help="swing both legs RAD back about the hips (thighs back, ankles "
                         "less toe-down: soles flat, body level). Moves the COM forward "
                         "over the feet, ~3.5 mm per 0.01 rad: for a robot that tips "
                         "over backwards (negative: forwards). Steps of 0.05")
    ap.add_argument("--squat", type=float, default=0.0, metavar="RAD",
                    help="crouch RAD deeper (thigh +RAD, knee -2 RAD, ankle +RAD): "
                         "lower, but the COM hardly moves over the feet; the knees "
                         "need ~0.4 Nm more per 0.1 rad")
    ap.add_argument("--stance", type=float, default=0.0, metavar="RAD",
                    help="roll both hips RAD outward: wider feet, the soles tilted "
                         "onto their inner edges (no ankle roll)")
    ap.add_argument("--ramp", type=float, default=5.0,
                    help="seconds for the start->stand pose (and park) ramp")
    ap.add_argument("--hold-secs", type=float, default=0.0,
                    help="hold this long, then park (0 = hold until Ctrl-C)")
    ap.add_argument("--rate", type=float, default=50.0, help="command rate [Hz]")
    ap.add_argument("--no-park", action="store_true",
                    help="on exit just disable (legs go limp) instead of "
                         "folding back to the start pose first")
    ap.add_argument("--hip-steps", type=float, default=0.0, metavar="RAD",
                    help="the hips' step test, the robot HANGING with its feet off the "
                         "floor: in the hold, one hip joint at a time (hip rolls outward, "
                         f"hip pitches +) steps its target RAD and back, "
                         f"{HIP_STEP_REPEATS}x; every motor_states message is recorded to "
                         f"--hip-steps-out; then park. At most {HIP_STEP_MAX_RAD} rad")
    ap.add_argument("--hip-steps-out", default="hip_steps.npz", metavar="FILE.npz",
                    help="where --hip-steps saves its record (default hip_steps.npz)")
    ap.add_argument("--yes", action="store_true", help="don't ask before enabling")
    args = ap.parse_args()
    if args.hip_steps and not 0.0 < args.hip_steps <= HIP_STEP_MAX_RAD:
        raise SystemExit(f"--hip-steps {args.hip_steps}: must be in (0, {HIP_STEP_MAX_RAD}]")
    try:
        pose = stand_pose(args.pose)
    except (KeyError, FileNotFoundError) as e:
        raise SystemExit(str(e))
    pose = adjust_pose(pose, args.legs_back, args.squat, args.stance)
    pose_label = ", ".join([args.pose] + [
        f"{k} {v:+.3f}" for k, v in (("legs-back", args.legs_back),
                                     ("squat", args.squat), ("stance", args.stance)) if v])
    print(f"stand pose '{pose_label}': " + ", ".join(
        f"{j} {pose[j]:+.3f}" for j in ipc.JOINT_ORDER if j in pose))

    ctl = ipc.CtlClient()

    # 1) status ---------------------------------------------------------------
    st = ctl.request("status")
    if not st.get("ok"):
        raise SystemExit(f"status failed: {st}")
    joints = st.get("joints", {})
    print(f"service: enabled={st.get('enabled')} estopped={st.get('estopped')} "
          f"all_calibrated={st.get('all_calibrated')}")
    for name, j in sorted(joints.items()):
        print(f"  {name:16s} {j.get('type', '?'):7s} pos {j.get('pos_rad', 0.0):+7.3f} rad  "
              f"fb={j.get('has_feedback')} cal={j.get('calibrated')}")
    if st.get("estopped"):
        raise SystemExit("service is E-STOPPED — fix the cause, then "
                         "tools/dodo_ctl.py estop_reset")
    bad = outside_band({j: q for j, q in pose.items() if j in joints},
                       command_bands(joints))
    if bad:
        raise SystemExit(
            f"stand pose '{pose_label}' leaves the command band (the service would "
            f"clamp it, and the soles would no longer be parallel to the body); "
            f"nothing moved:\n" + "\n".join(
                f"  {j}: {q:+.3f} rad, band [{lo:+.3f}, {hi:+.3f}]" for j, q, (lo, hi) in bad))
    plan = []
    if args.hip_steps:
        plan = hip_step_plan(args.hip_steps, [j for j in HIP_STEP_JOINTS if j in joints])
        if not plan:
            raise SystemExit("--hip-steps: no hip joint in this fleet")
        bad = outside_band({j: pose[j] + off for _, _, j, off in plan},
                           command_bands(joints))
        if bad:
            raise SystemExit("--hip-steps: a stepped target leaves the command band; "
                             "nothing moved:\n" + "\n".join(
                                 f"  {j}: {q:+.3f} rad, band [{lo:+.3f}, {hi:+.3f}]"
                                 for j, q, (lo, hi) in bad))
        print(f"\nhip step test: {', '.join(dict.fromkeys(p[2] for p in plan))}, each "
              f"{HIP_STEP_REPEATS}x {args.hip_steps:.3f} rad and back, "
              f"{hip_steps_end(plan):.0f} s in the hold, then park. "
              f"The robot must HANG, its feet off the floor.")
        if not args.yes and input("  is it hanging, feet free? [y/N] ").strip().lower() \
                not in ("y", "yes"):
            raise SystemExit("aborted (nothing enabled).")

    # 1b) the ODrives' own motor/encoder calibration (once per power-up) ---------
    if args.odrive_calibrate:
        print("\nODrive calibration: each knee/ankle motor beeps, then turns 8-16 deg "
              "and back (~16 s). The legs must hang FREE.")
        if not args.yes and input("  go? [y/N] ").strip().lower() not in ("y", "yes"):
            raise SystemExit("aborted (nothing moved).")
        rep = ctl.request("odrive_calibrate")
        if not rep.get("ok"):
            raise SystemExit(f"odrive_calibrate failed: {rep.get('error')}")
        wait_for_drives(ctl)
        st = ctl.request("status")       # the joint zeros are void now: step 2 redoes them

    # 2) calibrate the ODrives: homing against their stops, or a reference pose --
    if args.home and fleet_config.HOMING_SETS_ZERO:
        run_homing(ctl, args.yes)
        st = ctl.request("status")
    if not st.get("all_calibrated"):
        print(f"\ncalibrating the knees and ankles: assuming they are in the "
              f"'{args.ref_pose}' reference pose RIGHT NOW (fleet_config.REFERENCE_POSES).")
        if args.ref_pose in REF_POSE_HOWTO:
            print(f"  {REF_POSE_HOWTO[args.ref_pose]}")
        if not args.yes and input("  are they? [y/N] ").strip().lower() not in ("y", "yes"):
            raise SystemExit("aborted (nothing calibrated or enabled).")
        rep = ctl.request("calibrate", pose=args.ref_pose)
        if not rep.get("ok"):
            raise SystemExit(f"calibrate failed: {rep.get('error')}")
        print(f"  assumed angles: {rep.get('assumed_rad')}")
        st = ctl.request("status")
        for name, j in sorted(st.get("joints", {}).items()):
            print(f"  {name:16s} now reads {j.get('pos_rad', 0.0):+7.3f} rad")
        print("  ^ VERIFY these match reality before continuing!")
    if args.home and not fleet_config.HOMING_SETS_ZERO:
        run_homing(ctl, args.yes)        # measures the stops; the frame stays
        st = ctl.request("status")

    # 3) enable -----------------------------------------------------------------
    if not args.yes:
        ans = input(f"\nEnable motors and ramp to '{pose_label}'? [y/N] ")
        if ans.strip().lower() not in ("y", "yes"):
            raise SystemExit("aborted (nothing enabled).")
    rep = ctl.request("enable")
    if not rep.get("ok"):
        raise SystemExit(f"enable failed: {rep.get('error')}")
    unparking = rep.get("unparking") or {}
    if unparking:
        wait = max(u["duration_s"] for u in unparking.values()) + 0.4
        print(f"unparking {sorted(unparking)} — waiting {wait:.1f}s")
        time.sleep(wait)

    # 4) ramp to default pose -----------------------------------------------------
    pub = ipc.Publisher(ipc.TOPIC_MOTOR_COMMANDS)   # we are THE commander now
    sub = ipc.Subscriber(ipc.TOPIC_MOTOR_STATES, conflate=True)
    loop = ipc.RateLoop(args.rate, name="dodo_startup")
    time.sleep(0.2)                                  # let SUB connect

    states = fresh_states(sub)
    present = set(joints)
    q_start = start_targets(ctl, states, present)
    q_home = [pose[ipc.JOINT_ORDER[i]] if ipc.JOINT_ORDER[i] in present else ipc.NO_COMMAND
              for i in range(ipc.N_JOINTS)]

    rec, cmd_log, t0 = None, [], time.monotonic()
    try:
        ramp_to(pub, sub, loop, q_start, q_home, args.ramp, f"ramp to '{pose_label}'")

        # 5) hold (--hip-steps: the step test in it, recorded) ----------------------
        hold_s = hip_steps_end(plan) if plan else args.hold_secs
        if plan:
            rec = StateRecorder()
            rec.start()
            print(f"[hold] at '{pose_label}', the hip step test: {hold_s:.1f} s ...")
        else:
            print(f"[hold] at '{pose_label}' — Ctrl-C to fold back down." if
                  not hold_s else f"[hold] {hold_s:.0f}s ...")
        t0 = time.monotonic()
        last_print = 0.0
        stepping = set()
        while not hold_s or time.monotonic() - t0 < hold_s:
            q_cmd = q_home
            if plan:
                offs = hip_step_offsets(plan, time.monotonic() - t0)
                q_cmd = [q if math.isnan(q) else q + offs.get(ipc.JOINT_ORDER[i], 0.0)
                         for i, q in enumerate(q_home)]
                cmd_log.append((time.monotonic(), q_cmd))
                for j, off in offs.items():
                    if j not in stepping:
                        print(f"[steps] {j} {off:+.3f} rad and back", flush=True)
                stepping = set(offs)
            pub.send(ipc.MotorCommands(target_pos=q_cmd))
            st_msg = sub.latest()
            if st_msg is not None:
                if st_msg.estopped:
                    raise SystemExit("[hold] service E-STOPPED — check its log")
                if not plan and time.monotonic() - last_print > 0.5:
                    err = [abs(st_msg.pos[i] - q_home[i])
                           for i in range(ipc.N_JOINTS)
                           if not math.isnan(q_home[i])]
                    print(f"\r[hold] max pose error {max(err):+.3f} rad ",
                          end="", flush=True)
                    last_print = time.monotonic()
            loop.sleep()
        print()
    except KeyboardInterrupt:
        print()
    finally:
        if rec is not None:
            rec.stop()
            try:
                save_hip_steps(args.hip_steps_out, rec, cmd_log, plan, args.hip_steps, t0)
            except Exception as e:
                print(f"[steps] saving {args.hip_steps_out} failed: {e}")
        try:
            if not args.no_park:
                # From the targets being held now, not the measured (sagged) angles.
                q_now = start_targets(ctl, fresh_states(sub), present)
                ramp_to(pub, sub, loop, q_now, q_start, args.ramp,
                        "park (folding back)")
        except KeyboardInterrupt:
            print("\npark interrupted — disabling now.")
        except SystemExit as e:
            print(e)
        finally:
            estopped = False
            try:
                estopped = bool(ctl.request("status", timeout_s=1.0).get("estopped"))
            except Exception:
                pass
            if estopped:
                # After an e-stop the service owns the motors: it damps the joints
                # (motor_service.ESTOP_DAMP_S), then disables them itself. A disable
                # here would end that damping at once and drop the robot limp.
                print("service E-STOPPED: it damps the joints, then disables them "
                      "itself (tools/dodo_ctl.py disable: limp at once).")
            else:
                try:
                    ctl.request("disable", timeout_s=1.0)
                    print("motors disabled.")
                except Exception as e:
                    print(f"disable failed ({e}) — the service watchdog will e-stop.")
            for s in (pub, sub, ctl):
                try:
                    s.close()
                except Exception:
                    pass


if __name__ == "__main__":
    main()
