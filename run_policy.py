"""
run_policy.py — the Env-agnostic policy runner (the sim-to-real substitution point).

The SAME loop drives MuJoCo (verification) and the robot (deployment); only
`--backend` changes:

    # quick in-process verification in MuJoCo (lockstep, not real-time)
    python3 run_policy.py --backend sim  --task flat  --policy <path>/policy.onnx \
        --command 0.5 0 0 --steps 500 --render

    # through the ZMQ stack — REAL ROBOT (motor_service + imu_service running)
    # or REAL-TIME SIM (sim_service running): the runner cannot tell them apart.
    python3 run_policy.py --backend zmq --task stand --policy <path>/policy.onnx

An mjlab policy (unitree_rl_mjlab `Dodo-Flat`, policies/dodo_velocity/) carries its
contract in the .onnx (rl_env.PolicyContract.from_onnx): joint order, default pose
(`home`), action scale, observations incl. the gait clock. `--task` doesn't apply to
it, and it runs on the zmq backend only (dodo_assets' scene: sim_service.py --scene;
or the robot). Walk it with a command schedule:

    python3 run_policy.py --backend zmq --policy policies/dodo_velocity/<run>/exported/policy.onnx \
        --schedule "0:0,0,0; 3:0.3,0,0; 10:0,0,0.6; 14:0,0,0" --steps 900

On dodo_assets' measured model (2026-12-04) its default pose `home` tips over
backwards under PD, so it starts from the floor stand instead: `--pose stand` ramps to
and holds that keyframe, then the policy's targets are blended in over `--takeover`
seconds (0.5 with --pose), so its first targets don't jump the joints from `stand` to
its own pose (HANDOFF log 2026-12-08). On the robot, from the gantry:

    python3 run_policy.py --backend zmq --policy policies/dodo_velocity/<run>/exported/policy.onnx \
        --pose stand --hold-until-enter --schedule "0:0,0,0; 5:0,0,0.15" --steps 3000

A policy trained with the gait switch (contract phase_gate "gait_switch") steps in
place on a zero command with the switch on: a schedule entry "t:0,0,0,step", or
`--step-in-place` with `--command 0 0 0`. Without it, a zero command stands still
(its gait clock reads (0, 0)); motion commands always step.

tools/sim2sim.py does all of it in one go against its own sim_service on private ports
(never a running motor_service), and checks the result.

`--task` selects the S26 Isaac Lab observation layout (must match how the .onnx was
trained):
  flat  = walking (obs 36, includes base_lin_vel + velocity_commands) — SIM ONLY
          (over zmq it runs against sim_service, which publishes ground-truth
           lin_vel; hardware never can).
  stand = balance (obs 30) — the deployable layout (no base_lin_vel).
"""

from __future__ import annotations

import argparse
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from rl_env import OnnxPolicy, OBS_FLAT, OBS_STAND, PolicyContract

Command = Tuple[float, float, float]
Schedule = List[Tuple[float, Command, bool]]     # (t, (vx, vy, wz), step_in_place)


def parse_schedule(text: str, step_in_place: bool = False) -> Schedule:
    """"t:vx,vy,wz[,step]; ..." -> [(t, (vx, vy, wz), step), ...] sorted by t; each
    entry holds from its t [s after the policy took over] until the next. `step`
    turns the gait switch on for that entry (step in place on a zero command);
    `step_in_place` is the default for entries without it."""
    out = []
    for part in filter(None, (p.strip() for p in text.split(";"))):
        t, cmd = part.split(":")
        fields = [x.strip() for x in cmd.split(",")]
        step = step_in_place
        if fields and fields[-1] == "step":
            step, fields = True, fields[:-1]
        if len(fields) != 3:
            raise ValueError(f"schedule entry '{part}': need vx,vy,wz[,step]")
        v = [float(x) for x in fields]
        out.append((float(t), (v[0], v[1], v[2]), step))
    if not out:
        raise ValueError("empty schedule")
    return sorted(out, key=lambda e: e[0])


def command_at(schedule: Schedule, t: float) -> Tuple[Command, bool]:
    """The (command, step_in_place) in force at t."""
    cmd, step = schedule[0][1], schedule[0][2]
    for t0, c, s in schedule:
        if t >= t0:
            cmd, step = c, s
    return cmd, step


def describe(cmd: Sequence[float], step: bool, gait_on: Optional[bool] = None) -> str:
    """'[vx, vy, wz]' plus what the gait does, for the run log."""
    text = str([round(float(x), 3) for x in cmd])
    if gait_on is None:
        return text + (" step in place" if step else "")
    moving = any(abs(float(x)) > 0 for x in cmd)
    return text + ("" if moving else ("  (stepping in place)" if gait_on
                                      else "  (standing still)"))


def on_simenv_model(contract: PolicyContract) -> bool:
    """Whether an mjlab policy was trained on SimEnv's model (the S26 joint order and the
    S26 PD, kp 32 / kd 3): unitree_rl_mjlab's `Dodo-Stand`, the port of dodo_rl's
    Dodo-Stand-v0 (2026-12-07). Any other mjlab policy runs on dodo_assets' scene."""
    from rl_env import POLICY_JOINT_ORDER
    from sim_env import KD, KP
    if contract.stiffness is None or contract.damping is None:
        return False
    return (contract.joint_order == tuple(POLICY_JOINT_ORDER)
            and all(abs(k - KP) < 1e-9 for k in contract.stiffness)
            and all(abs(d - KD) < 1e-9 for d in contract.damping))


def contract_for(policy_path: str, task: str) -> PolicyContract:
    """The .onnx's own contract if it carries one (mjlab), else the S26 layout."""
    meta = OnnxPolicy(policy_path).metadata
    if "joint_names" in meta:
        return PolicyContract.from_metadata(meta, source=policy_path)
    return PolicyContract.from_obs_cfg(OBS_FLAT if task == "flat" else OBS_STAND)


def trip_limits() -> Tuple[float, Dict[str, float]]:
    """motor_service's protection: |joint velocity| above which it e-stops the robot,
    and per joint the |torque| above which that motor goes IDLE."""
    from fleet_config import JOINT_VEL_LIMIT_RAD, RATED_TORQUE_NM
    from motor_service import SAFETY_FACTOR, TORQUE_IDLE_FACTOR
    return (SAFETY_FACTOR * JOINT_VEL_LIMIT_RAD,
            {j: TORQUE_IDLE_FACTOR * t for j, t in RATED_TORQUE_NM.items()})


def check_stats(stats: Dict[str, Dict[str, float]]) -> Tuple[List[str], bool]:
    """Report lines for ZmqEnv.stats against trip_limits(); ok = nothing would trip."""
    vel_lim, tau_lim = trip_limits()
    lines, ok = [], True
    for j in sorted(stats.get("max_abs_vel", {})):
        v, tau = stats["max_abs_vel"][j], stats["max_abs_torque"][j]
        bad_v, bad_t = v > vel_lim, tau > tau_lim[j]
        ok = ok and not (bad_v or bad_t)
        lines.append(f"  {j:16s} |vel| {v:5.2f} rad/s (e-stop {vel_lim:.1f})"
                     f"{'  <-- E-STOP' if bad_v else ''}   |torque| {tau:5.2f} Nm "
                     f"(idle {tau_lim[j]:.1f}){'  <-- IDLE' if bad_t else ''}")
    return lines, ok


class Recorder:
    """--record: per policy step what the policy saw and did, and the raw ZMQ samples
    behind it (ZmqEnv's latest joint states and IMU sample, with their ages)."""

    def __init__(self, env, contract: PolicyContract):
        self.env, self.contract, self.rows = env, contract, []

    def add(self, obs, action, step: bool) -> None:
        import time
        env, now = self.env, time.monotonic()
        st, imu = env._states, env._imu
        self.rows.append((now, np.array(obs, np.float32), np.array(action, np.float32),
                          np.array(env.command, np.float32), step,
                          np.array(st.pos, np.float32), np.array(st.vel, np.float32),
                          np.array(st.torque, np.float32), np.array(imu.gyro, np.float32),
                          np.array(imu.accel, np.float32), np.array(imu.quat, np.float32),
                          now - env._states_t, now - env._imu_t))

    def save(self, path: str) -> None:
        if not self.rows:
            print(f"[record] nothing to save ({path})")
            return
        import dodo_ipc as ipc
        cols = list(zip(*self.rows))
        names = ("t", "obs", "action", "command", "step_in_place", "pos", "vel", "torque",
                 "gyro", "accel", "quat", "states_age", "imu_age")
        data = {n: np.array(c) for n, c in zip(names, cols)}
        data["t"] = data["t"] - data["t"][0]
        c = self.contract
        np.savez_compressed(
            path, **data, wire_joints=np.array(ipc.JOINT_ORDER),
            policy_joints=np.array(c.joint_order), default_pos=np.array(c.default_pos),
            action_scale=np.array(c.action_scale),
            obs_terms=np.array([f"{t}:{n}" for t, n in c.obs_terms]),
            control_dt=np.array(self.env.control_dt))
        print(f"[record] {len(self.rows)} steps -> {path}")


def main(argv: Optional[Sequence[str]] = None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["sim", "zmq", "real"], default="sim",
                    help="sim = in-process MuJoCo (lockstep); zmq = through the "
                         "ZMQ stack (real robot OR sim_service). 'real' is a "
                         "deprecated alias for zmq.")
    ap.add_argument("--task", choices=["flat", "stand"], default="stand",
                    help="S26 Isaac Lab policies only (an mjlab .onnx brings its own)")
    ap.add_argument("--policy", help="path to exported policy.onnx (not needed with --hold-pose)")
    ap.add_argument("--command", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    metavar=("VX", "VY", "WZ"), help="velocity command (flat task, mjlab)")
    ap.add_argument("--schedule", default=None,
                    help='commands over time, "t:vx,vy,wz[,step]; ..." (t in s after the '
                         'policy took over; `step`: gait switch on, i.e. step in place on '
                         'a zero command); overrides --command')
    ap.add_argument("--step-in-place", action="store_true",
                    help="gait switch on (default for schedule entries without `step`): "
                         "with a zero command the policy steps in place instead of "
                         "standing still. Only for a policy trained with it "
                         "(phase_gate gait_switch)")
    ap.add_argument("--steps", type=int, default=1000)
    ap.add_argument("--control-hz", type=float, default=None,
                    help="default 50 (an mjlab policy: its own step_dt)")
    ap.add_argument("--startup-ramp", type=float, default=5.0,
                    help="(zmq) pre-start routine: seconds to ramp the joints "
                         "from the targets the service holds to the default pose "
                         "(--pose: that pose) before the policy takes over "
                         "(tools/dodo_startup.py's ramp). 0 = skip (robot already "
                         "posed). Ignored for --backend sim.")
    ap.add_argument("--hold", type=float, default=0.0,
                    help="(zmq) after the ramp, hold the default pose (--pose: that "
                         "pose) this long before the policy takes over [s] "
                         "(tools/dodo_startup.py's hold)")
    ap.add_argument("--hold-until-enter", action="store_true",
                    help="(zmq) after the ramp, hold the default pose (--pose: that pose) "
                         "until Enter: on the robot, ramp in the air, lower the gantry "
                         "until the feet carry it, then press Enter to start the policy")
    ap.add_argument("--pose", default=None,
                    help="(zmq) ramp to and hold this dodo_assets scene.xml keyframe "
                         "instead of the policy's default pose: `stand`, the floor stand, "
                         "for a policy whose default pose tips over under PD (every "
                         "mjlab policy on the measured model). Blended into the policy "
                         "over --takeover")
    ap.add_argument("--takeover", type=float, default=None, metavar="S",
                    help="(zmq) soft takeover: blend the policy's targets in from the "
                         "held ones over S seconds (smoothstep), so its first targets "
                         "don't jump the joints from the held pose to its own. Default "
                         "0.5 with --pose, else 0 (the policy's targets at once)")
    ap.add_argument("--record", default=None, metavar="FILE.npz",
                    help="(zmq) save every policy step: time, observation, action, "
                         "command, the joint states and IMU sample it used and their ages "
                         "(numpy .npz, written at the end, also on Ctrl-C)")
    ap.add_argument("--render", action="store_true", help="(sim) open the viewer")
    ap.add_argument("--hold-pose", action="store_true",
                    help="(sim) ignore the policy and just PD-hold the default pose, "
                         "to preview the home stance. Implies --backend sim --render.")
    ap.add_argument("--urdf", default=None,
                    help="robot URDF for --backend sim "
                         "(default: dodo_assets/urdf/dodo_daimao.urdf next to this repo)")
    args = ap.parse_args(argv)

    obs_cfg = OBS_FLAT if args.task == "flat" else OBS_STAND

    # --- Preview mode: hold the default (home) pose, no policy needed ---------
    if args.hold_pose:
        from sim_env import SimEnv, URDF_PATH
        env = SimEnv(urdf_path=args.urdf or str(URDF_PATH), obs_cfg=obs_cfg, render=True)
        env.reset()
        print(f"[hold-pose] PD-holding the default pose ({args.steps} steps). "
              f"Close the window to exit.")
        zero = np.zeros(env.action_dim)  # action 0 -> target = default pose
        try:
            for _ in range(args.steps):
                if not env.is_running():
                    break
                env.step(zero)
        except KeyboardInterrupt:
            pass
        finally:
            env.close()
            print("done.")
        import os
        os._exit(0)

    if not args.policy:
        raise SystemExit("--policy is required (unless using --hold-pose).")

    policy = OnnxPolicy(args.policy)
    contract = contract_for(args.policy, args.task)
    mjlab = contract.step_dt is not None
    if policy.obs_dim != contract.obs_dim:
        raise SystemExit(
            f"policy obs_dim {policy.obs_dim} != {'its contract' if mjlab else args.task} "
            f"layout {contract.obs_dim}. Wrong --task for this .onnx?")
    if mjlab:
        print(f"[policy] {contract.source}: mjlab contract, obs "
              f"{', '.join(f'{t}({n})' for t, n in contract.obs_terms)}; "
              f"joints {', '.join(contract.joint_order)}; trained on dodo_assets "
              f"{contract.metadata.get('dodo_assets', '?')}")
        if args.backend == "sim" and not on_simenv_model(contract):
            raise SystemExit("an mjlab policy runs on dodo_assets' scene: --backend zmq "
                             "against sim_service.py --scene (or tools/sim2sim.py); "
                             "--backend sim is the S26 model (S26 joint order, PD 32/3)")

    schedule = (parse_schedule(args.schedule, args.step_in_place) if args.schedule
                else [(0.0, tuple(args.command), args.step_in_place)])
    if any(step for _, _, step in schedule) and not contract.can_step_in_place:
        raise SystemExit(f"{args.policy}: this policy wasn't trained to step in place "
                         f"(phase_gate '{contract.phase_gate}', not 'gait_switch'): drop "
                         f"`step` / --step-in-place")
    control_hz = args.control_hz or (1.0 / contract.step_dt if mjlab else 50.0)
    control_dt = 1.0 / control_hz
    takeover = args.takeover if args.takeover is not None else (0.5 if args.pose else 0.0)
    start_pose, pose_label = None, "the default pose"
    if args.record and args.backend == "sim":
        raise SystemExit("--record: --backend zmq only")
    if args.pose or takeover:
        if args.backend == "sim":
            raise SystemExit("--pose / --takeover: --backend zmq only (SimEnv starts in "
                             "the policy's default pose)")
        if takeover < 0:
            raise SystemExit(f"--takeover {takeover}: must be >= 0")
    if args.pose:
        import assets
        try:
            start_pose = assets.scene_pose(args.pose)
        except (KeyError, FileNotFoundError) as e:
            raise SystemExit(str(e))
        pose_label = f"`{args.pose}`"
    if args.backend == "sim":
        from sim_env import SimEnv, URDF_PATH
        env = SimEnv(urdf_path=args.urdf or str(URDF_PATH),
                     obs_cfg=contract if mjlab else obs_cfg,
                     command=schedule[0][1], render=args.render)
    else:  # zmq (or the deprecated 'real' alias)
        if contract.needs_lin_vel:
            print("NOTE: this obs layout needs base_lin_vel — over zmq it only works "
                  "against sim_service (hardware cannot observe it).")
        from zmq_env import ZmqEnv
        env = ZmqEnv(obs_cfg=contract if mjlab else obs_cfg, command=schedule[0][1],
                     control_dt=control_dt, startup_ramp_s=args.startup_ramp,
                     start_pose=start_pose, takeover_s=takeover)
        if args.startup_ramp > 0:
            print(f"[zmq] reset will ramp to {pose_label} over "
                  f"{args.startup_ramp:.1f}s before the policy takes over.")
        if takeover > 0:
            print(f"[zmq] soft takeover: the policy's targets blended in from the held "
                  f"ones over {takeover:.2f}s")

    obs = env.reset()
    if args.backend != "sim" and (args.hold > 0 or args.hold_until_enter):
        import select
        import sys

        def entered() -> bool:
            return bool(select.select([sys.stdin], [], [], 0)[0]) and bool(sys.stdin.readline() or True)

        if args.hold_until_enter:
            print(f"[zmq] holding {pose_label}: lower the gantry until the feet carry "
                  "the robot, then press Enter to start the policy (Ctrl-C ends it).")
        else:
            print(f"[zmq] holding {pose_label} for {args.hold:.1f}s")
        env.hold_start_pose(args.hold if not args.hold_until_enter else float("inf"),
                            until=entered if args.hold_until_enter else None)
        obs = env.get_observation()
    print(f"[{args.backend}] obs_dim {env.obs_dim}, action_dim {env.action_dim}; "
          f"running {args.steps} steps @ {control_hz:.0f} Hz")
    is_running = getattr(env, "is_running", lambda: True)
    current = None
    rec = Recorder(env, contract) if args.record else None
    try:
        for k in range(args.steps):
            if not is_running():  # viewer window closed
                break
            cmd, step = command_at(schedule, k * control_dt)
            if (cmd, step) != current:
                applied = env.set_command(cmd)
                if step or getattr(env, "step_in_place", False):
                    env.set_step_in_place(step)
                note = "" if np.allclose(applied, cmd) else " (clamped to the trained range)"
                gait = env.gait_on if mjlab else None
                print(f"[t={k * control_dt:5.2f}s] command "
                      f"{describe(applied, step, gait)}{note}")
                current = (cmd, step)
                obs = env.get_observation()   # this step's obs carries the new command
            action = policy(obs)
            if rec is not None:
                rec.add(obs, action, step)
            obs = env.step(action)
    except KeyboardInterrupt:
        pass
    finally:
        stats = getattr(env, "stats", None)
        env.close()
        if rec is not None:
            rec.save(args.record)
        if stats:
            lines, ok = check_stats(stats)
            print("peak joint speed / torque since the policy took over "
                  f"({'nothing would trip' if ok else 'WOULD TRIP on the robot'}):")
            print("\n".join(lines))
        print("done.")

    # The MuJoCo GLFW viewer can segfault during interpreter teardown on Wayland
    # (glfw.terminate called twice). We're done and everything is flushed, so exit
    # hard to skip that crashy global cleanup.
    if args.backend == "sim" and args.render:
        import os
        os._exit(0)


if __name__ == "__main__":
    main()
