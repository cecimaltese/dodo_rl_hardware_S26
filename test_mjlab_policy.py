"""
test_mjlab_policy.py — the mjlab policies (unitree_rl_mjlab `Dodo-Flat`, vendored in
policies/dodo_velocity/) against this repo: their contract, their model, and a sim2sim
run through the deploy stack.

What makes a trained policy transferable here is that three things agree:

  * the CONTRACT (policy.onnx metadata -> rl_env.PolicyContract): joint names and
    order, default pose = a dodo_assets keyframe (`home` until 2026-12-08, `stand`
    since: the robot's PD-held start), gains = fleet_config's, effort limits =
    the drives' (fleet_config.DRIVE_TORQUE_LIMIT_NM), 50 Hz, an observation layout the
    runtime can build without base_lin_vel;
  * the MODEL: the training model (params/model_summary.json, written at export) is
    the one sim_service.py --scene builds from dodo_assets — every body, joint,
    actuator and collision geom. Accepted differences, by design: the time step
    (training 2 ms = scene.xml's; sim_service 1 ms to tick at motor_service's 200 Hz),
    the solver iterations (10/20 on the GPU, MuJoCo's 100/50 here), and the feet's
    contact priority (1 in training, so the friction randomization acts; with the
    feet's and the floor's parameters equal it decides nothing). And, for a policy
    trained before 2026-12-08, the hips' armature and joint damping: 0.005 / 0.01 then,
    the measured 0.028 / 0.22 in dodo_assets since (HANDOFF 2026-12-08 (h), (i)); a
    retrain removes it;
  * the BEHAVIOUR: tools/sim2sim.py — sim_service --scene, enable, dodo_startup's 5 s
    ramp to `home`, hold, then the policy through ZmqEnv — stands, walks, turns, and
    trips none of motor_service's protections. On the measured model `home` can't be
    held, so the robot's start is `stand` with a soft takeover (run_policy --pose
    stand): TestStartFromAPose and test_sim2sim_starts_from_stand_with_a_soft_takeover.

Every ZMQ topic runs on private ports (tools/sim2sim.py picks them), so nothing here
can reach a motor_service running on this machine.
"""
from __future__ import annotations

import json
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import pytest

import assets
import dodo_ipc as ipc
import fleet_config
import rl_env
from rl_env import OnnxPolicy, PolicyContract, gait_phase
from sim_service import build_scene_model

HW = Path(__file__).resolve().parent
RUNS = sorted((HW / "policies" / "dodo_velocity").glob("*/exported/policy.onnx"))
SIM2SIM = HW / "tools" / "sim2sim.py"
TOL = 1e-6


def latest() -> Path:
    if not RUNS:
        pytest.skip("no vendored mjlab policy in policies/dodo_velocity/")
    return RUNS[-1]


def _trained_on_cad_model() -> bool:
    """The vendored policy's training model has the CAD `body` (3.312 kg): trained before
    dodo_assets' measured mass and COM (2026-12-04, branch measured-mass-com). It can't
    match that model, and in it the policy's `home` tips over backwards."""
    summary = RUNS[-1].parent.parent / "params" / "model_summary.json" if RUNS else None
    if summary is None or not summary.exists():
        return False
    return abs(json.loads(summary.read_text())["bodies"]["body"]["mass"] - 3.312) < 1e-3


CAD_TRAINED = _trained_on_cad_model()
STALE_REASON = ("vendored policy trained on the CAD model (4.72 kg, COM 64 mm forward of the "
                "robot's); dodo_assets now has the measured one: retrain (HANDOFF 2026-12-04)")
# Trained on the measured model, around `home` (2026-12-07: retrained with only the model
# data changed, the user's call): `home` can't be held under PD on the floor there.
def _default_pose_name():
    """Which dodo_assets keyframe the latest run's default pose is: 'stand', 'home', or
    None (neither)."""
    if not RUNS:
        return None
    c = PolicyContract.from_onnx(str(RUNS[-1]))
    for name in ("stand", "home"):
        pose = assets.scene_pose(name)
        if all(abs(q - pose[j]) < 2e-3 for j, q in zip(c.joint_order, c.default_pos)):
            return name
    return None


DEFAULT_POSE = _default_pose_name()
# Runs from then on are trained around `stand` (HANDOFF log 2026-12-08 (r)).
STAND_DEFAULT_SINCE = "2026-12-08_19"
HOME_UNHOLDABLE = bool(RUNS) and not CAD_TRAINED and DEFAULT_POSE == "home"
HOME_REASON = ("on dodo_assets' measured model `home`, the policy's default pose, tips over "
               "backwards under PD on the floor (COM 28 mm behind the heels), so the "
               "dodo_startup-style start (ramp to `home`, hold) falls before the policy acts. "
               "From `stand` (--ramp 0 --hold 0) the policy stands, walks, turns and steps in "
               "place, but its first targets move the joints at up to 9.4 rad/s (e-stop 5.4) "
               "in the first 0.07 s; the robot's start is `stand` with a soft takeover "
               "(test_sim2sim_starts_from_stand_with_a_soft_takeover). HANDOFF 2026-12-07/08")


# The hips' armature and joint damping were measured on 2026-12-08: each Damiao reports
# its rotor inertia and viscous damping, x 40^2 = 0.028 kg m^2 and 0.22 Nm s/rad
# (dodo_assets' dodo_daimao.xml; before, 0.005 and 0.01 on every joint). A policy
# trained before that has the old values at the hips. That difference, and only that
# one, is accepted for it (runs are named by their start time).
HIP_JOINTS = tuple(j for j in ipc.JOINT_ORDER
                   if fleet_config.joint_group(j) in ("hip", "upper_leg"))
PLACEHOLDER_ARMATURE, PLACEHOLDER_DAMPING = 0.005, 0.01
MEASURED_HIP_ARMATURE, MEASURED_HIP_DAMPING = 0.028, 0.22
PREDATES_HIP_ARMATURE = bool(RUNS) and RUNS[-1].parent.parent.name < "2026-12-08"
# Trained with the legs' flex randomized (unitree_rl_mjlab dodo_constants.FLEX_JOINTS,
# from 2026-12-09): robust to it on the measured-robot sim, but it walks slower,
# ~0.1 m/s at 0.3 commanded (HANDOFF log 2026-12-09 (i)).
FLEX_TRAINED = bool(RUNS) and "flex_stiffness" in (
    RUNS[-1].parent.parent / "params" / "env.yaml").read_text()


@pytest.fixture(scope="module")
def contract() -> PolicyContract:
    return PolicyContract.from_onnx(str(latest()))


# --- the model summary: the same function as unitree_rl_mjlab's
# src/tasks/velocity/config/dodo/runner.py (the JSON between them is the contract) ----
ENTITY_PREFIX = "robot/"


def _strip(name: str) -> str:
    return name[len(ENTITY_PREFIX):] if name.startswith(ENTITY_PREFIX) else name


def _r(x, nd: int = 9):
    return np.round(np.asarray(x, dtype=np.float64), nd).tolist()


def model_summary(m: mujoco.MjModel) -> dict:
    out: dict = {
        "option": {
            "timestep": float(m.opt.timestep), "integrator": int(m.opt.integrator),
            "cone": int(m.opt.cone), "impratio": float(m.opt.impratio),
            "gravity": _r(m.opt.gravity), "solver": int(m.opt.solver),
            "iterations": int(m.opt.iterations), "ls_iterations": int(m.opt.ls_iterations),
            "noslip_iterations": int(m.opt.noslip_iterations),
            "disableflags": int(m.opt.disableflags), "enableflags": int(m.opt.enableflags),
        },
        "bodies": {}, "joints": {}, "actuators": {}, "geoms": {},
    }
    for b in range(1, m.nbody):
        name = _strip(m.body(b).name)
        if not name or name == "terrain":
            continue
        out["bodies"][name] = {
            "parent": _strip(m.body(m.body_parentid[b]).name),
            "mass": float(m.body_mass[b]), "inertia": _r(m.body_inertia[b]),
            "ipos": _r(m.body_ipos[b]), "iquat": _r(m.body_iquat[b]),
            "pos": _r(m.body_pos[b]), "quat": _r(m.body_quat[b]),
        }
    for j in range(m.njnt):
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        d = m.jnt_dofadr[j]
        out["joints"][_strip(m.joint(j).name)] = {
            "axis": _r(m.jnt_axis[j]), "pos": _r(m.jnt_pos[j]), "range": _r(m.jnt_range[j]),
            "limited": bool(m.jnt_limited[j]), "actfrcrange": _r(m.jnt_actfrcrange[j]),
            "actfrclimited": bool(m.jnt_actfrclimited[j]),
            "damping": float(m.dof_damping[d]), "armature": float(m.dof_armature[d]),
            "frictionloss": float(m.dof_frictionloss[d]), "stiffness": float(m.jnt_stiffness[j]),
        }
    for a in range(m.nu):
        joint = _strip(m.joint(m.actuator_trnid[a, 0]).name)
        out["actuators"][joint] = {
            "kp": float(m.actuator_gainprm[a, 0]), "bias": _r(m.actuator_biasprm[a, :3]),
            "forcerange": _r(m.actuator_forcerange[a]) if m.actuator_forcelimited[a] else None,
            "gaintype": int(m.actuator_gaintype[a]), "biastype": int(m.actuator_biastype[a]),
            "dyntype": int(m.actuator_dyntype[a]),
        }
    for g in range(m.ngeom):
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        name = _strip(m.geom(g).name)
        if not name:
            continue
        out["geoms"][name] = {
            "body": _strip(m.body(m.geom_bodyid[g]).name), "type": int(m.geom_type[g]),
            "size": _r(m.geom_size[g]), "pos": _r(m.geom_pos[g]), "quat": _r(m.geom_quat[g]),
            "friction": _r(m.geom_friction[g]), "condim": int(m.geom_condim[g]),
            "priority": int(m.geom_priority[g]), "solref": _r(m.geom_solref[g]),
            "solimp": _r(m.geom_solimp[g]), "margin": float(m.geom_margin[g]),
            "gap": float(m.geom_gap[g]), "contype": int(m.geom_contype[g]),
            "conaffinity": int(m.geom_conaffinity[g]),
        }
    return out


def _diff(a, b, path="") -> list:
    """Paths where two summaries differ (numbers to TOL)."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append(f"{path}/{k}: only in {'training' if k in a else 'sim_service'}")
            else:
                out += _diff(a[k], b[k], f"{path}/{k}")
        return out
    if isinstance(a, (int, float, list)) and not isinstance(a, bool) and a is not None:
        try:
            same = np.allclose(np.asarray(a, float), np.asarray(b, float), atol=TOL)
        except (TypeError, ValueError):
            same = a == b
        return [] if same else [f"{path}: training {a}, sim_service {b}"]
    return [] if a == b else [f"{path}: training {a}, sim_service {b}"]


# ---------------------------------------------------------------------------------
class TestContract:
    def test_joints_and_default_pose_are_a_scene_keyframe(self, contract):
        assert set(contract.joint_order) == set(ipc.JOINT_ORDER)
        assert DEFAULT_POSE in ("home", "stand"), contract.default_pos  # 3 decimals
        if latest().parent.parent.name >= STAND_DEFAULT_SINCE:
            assert DEFAULT_POSE == "stand"

    def test_gains_are_fleet_configs(self, contract):
        for j, kp, kd in zip(contract.joint_order, contract.stiffness, contract.damping):
            g = fleet_config.joint_group(j)
            assert kp == pytest.approx(fleet_config.JOINT_KP[g]), j
            assert kd == pytest.approx(fleet_config.JOINT_KD[g]), j

    def test_effort_limits_are_the_drives(self, contract):
        for j, e in zip(contract.joint_order, contract.effort_limit):
            assert e == pytest.approx(fleet_config.DRIVE_TORQUE_LIMIT_NM[j]), j

    def test_armature_is_the_scenes(self, contract):
        m = build_scene_model()
        for j, arm in zip(contract.joint_order, contract.armature):
            want = m.dof_armature[m.joint(j).dofadr[0]]
            if PREDATES_HIP_ARMATURE and j in HIP_JOINTS:   # trained before the measurement
                assert want == pytest.approx(MEASURED_HIP_ARMATURE), j
                want = PLACEHOLDER_ARMATURE
            assert arm == pytest.approx(want), j

    def test_layout_matches_the_network_and_is_deployable(self, contract):
        pol = OnnxPolicy(str(latest()))
        assert pol.obs_dim == contract.obs_dim
        assert pol.action_dim == len(contract.joint_order) == ipc.N_JOINTS
        assert not contract.needs_lin_vel, "the robot can't observe base_lin_vel"
        assert contract.step_dt == pytest.approx(0.02)
        assert contract.phase_period and contract.command_ranges


class TestModel:
    @pytest.mark.xfail(CAD_TRAINED, reason=STALE_REASON, strict=True)
    def test_training_model_is_the_sim2sim_model(self):
        train = json.loads((latest().parent.parent / "params" / "model_summary.json").read_text())
        scene = model_summary(build_scene_model())
        # Accepted, by design (module docstring): the step, the solver iterations ...
        t_opt, s_opt = train.pop("option"), scene.pop("option")
        steps = t_opt["timestep"] / s_opt["timestep"]
        assert abs(steps - round(steps)) < 1e-9 and steps >= 1, (t_opt, s_opt)
        for k in ("integrator", "cone", "impratio", "gravity", "solver",
                  "noslip_iterations", "disableflags", "enableflags"):
            assert _diff(t_opt[k], s_opt[k]) == [], k
        # ... and the ground: mjlab's `terrain` plane vs scene.xml's `floor`, same params.
        ground_t, ground_s = train["geoms"].pop("terrain"), scene["geoms"].pop("floor")
        for k in ("type", "friction", "condim", "solref", "solimp", "margin", "gap",
                  "contype", "conaffinity"):
            assert _diff(ground_t[k], ground_s[k]) == [], k
        # ... and the feet's priority, harmless while feet and ground contact
        # parameters are equal.
        for name, g in train["geoms"].items():
            if g["priority"] != scene["geoms"][name]["priority"]:
                for k in ("friction", "condim", "solref", "solimp"):
                    assert _diff(g[k], ground_s[k]) == [], (name, k)
                g["priority"] = scene["geoms"][name]["priority"]
        # ... and the legs' flex (unitree_rl_mjlab dodo_constants.FLEX_JOINTS, since
        # 2026-12-09): passive springs after the hip joints that training randomizes,
        # which no encoder reads. sim_service --scene is the rigid robot; the flex is
        # tested in sim2sim's fault cases (HANDOFF 2026-12-09 (h)).
        for j in [j for j in train["joints"] if j.startswith("flex_")]:
            del train["joints"][j]
        # ... and, for a policy trained before the hips' armature and damping were
        # measured, the values it had there.
        if PREDATES_HIP_ARMATURE:
            for j in HIP_JOINTS:
                for k, old, new in (("armature", PLACEHOLDER_ARMATURE, MEASURED_HIP_ARMATURE),
                                    ("damping", PLACEHOLDER_DAMPING, MEASURED_HIP_DAMPING)):
                    assert train["joints"][j][k] == pytest.approx(old), (j, k)
                    assert scene["joints"][j][k] == pytest.approx(new), (j, k)
                    train["joints"][j][k] = scene["joints"][j][k]
        assert _diff(train, scene) == []


class TestRuntime:
    """The runtime side of the contract, without the network."""

    class FakeEnv(rl_env.Env):
        def __init__(self, contract, signals):
            super().__init__(contract, control_dt=contract.step_dt)
            self.signals, self.targets = signals, None

        def _read_signals(self):
            return self.signals

        def _apply_and_advance(self, targets):
            self.targets = targets

    def test_gait_phase_is_mjlabs(self):
        # mjlab: phase = (sin, cos)(2 pi ((k dt) mod P) / P), (0, 0) while |cmd| < 0.1
        cmd = np.array([0.3, 0.0, 0.0])
        for k in (0, 1, 7, 29, 30, 31, 1000):
            ph = ((k * 0.02) % 0.6) / 0.6
            want = [np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)]
            assert gait_phase(k, 0.02, 0.6, cmd, 0.1) == pytest.approx(want, abs=1e-6)
        assert (gait_phase(5, 0.02, 0.6, np.array([0.05, 0.05, 0.0]), 0.1) == 0).all()

    def test_gait_phase_with_the_gait_switch(self):
        # phase_gate "gait_switch" (mdp.GaitVelocityCommand): the clock runs with the
        # step-in-place switch on, or for a motion command |v_xy| + |w_z| > 0.1.
        ph = ((7 * 0.02) % 0.6) / 0.6
        clock = [np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)]
        zero = np.zeros(3)
        assert (gait_phase(7, 0.02, 0.6, zero, 0.1, "gait_switch") == 0).all()
        assert gait_phase(7, 0.02, 0.6, zero, 0.1, "gait_switch", True) == pytest.approx(clock)
        walk = np.array([0.3, 0.0, 0.0])
        assert gait_phase(7, 0.02, 0.6, walk, 0.1, "gait_switch") == pytest.approx(clock)
        # |v_xy| + |w_z| (the gait rewards' rule), not the old |(vx, vy, wz)|:
        # (0.06, 0, 0.06) is 0.12 > 0.1 here, 0.085 < 0.1 there.
        small = np.array([0.06, 0.0, 0.06])
        assert rl_env.gait_on(small, 0.1, "gait_switch") and not rl_env.gait_on(small, 0.1)
        with pytest.raises(ValueError):
            rl_env.gait_on(zero, 0.1, "nonsense")

    def test_step_in_place_needs_a_policy_trained_with_it(self, contract):
        import dataclasses
        if contract.phase_gate != "gait_switch":
            env = self.FakeEnv(contract, {})
            assert not contract.can_step_in_place
            with pytest.raises(ValueError, match="step in place"):
                env.set_step_in_place(True)
            env.set_step_in_place(False)                    # always allowed
        switched = dataclasses.replace(contract, phase_gate="gait_switch")
        switched.validate()
        assert switched.can_step_in_place
        n = len(switched.joint_order)
        sig = {"base_lin_vel": np.zeros(3), "base_ang_vel": np.zeros(3),
               "projected_gravity": np.array([0.0, 0.0, -1.0]),
               "joint_pos": np.asarray(switched.default_pos), "joint_vel": np.zeros(n)}
        env = self.FakeEnv(switched, sig)
        i = sum(sz for t, sz in switched.obs_terms[:switched.term_names.index("phase")])
        env.reset()
        for _ in range(3):
            obs = env.step(np.zeros(n))
        assert not env.gait_on and (obs[i:i + 2] == 0).all()           # stand still
        env.set_step_in_place(True)
        obs = env.get_observation()
        ph = 3 * 0.02 / switched.phase_period
        assert env.gait_on
        assert obs[i:i + 2] == pytest.approx([np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)])
        with pytest.raises(ValueError):
            dataclasses.replace(contract, phase_gate="nonsense").validate()

    def test_observation_is_assembled_in_the_policy_order(self, contract):
        n = len(contract.joint_order)
        rng = np.random.default_rng(0)
        q = np.asarray(contract.default_pos) + rng.normal(scale=0.1, size=n)
        sig = {"base_lin_vel": np.zeros(3), "base_ang_vel": np.array([0.1, -0.2, 0.3]),
               "projected_gravity": np.array([0.0, 0.0, -1.0]), "joint_pos": q,
               "joint_vel": rng.normal(size=n)}
        env = self.FakeEnv(contract, sig)
        env.set_command((0.3, 0.0, 0.2))
        obs = env.reset()
        parts, i = {}, 0
        for term, size in contract.obs_terms:
            parts[term] = obs[i:i + size]
            i += size
        assert i == obs.size == contract.obs_dim
        assert parts["base_ang_vel"] == pytest.approx(sig["base_ang_vel"])
        assert parts["projected_gravity"] == pytest.approx(sig["projected_gravity"])
        assert parts["command"] == pytest.approx([0.3, 0.0, 0.2])
        assert parts["phase"] == pytest.approx([0.0, 1.0])            # t = 0
        assert parts["joint_pos"] == pytest.approx(q - contract.default_pos, abs=1e-6)
        assert parts["joint_vel"] == pytest.approx(sig["joint_vel"], abs=1e-6)
        assert (parts["actions"] == 0).all()
        a = rng.normal(size=n).astype(np.float32)
        obs = env.step(a)
        assert env.targets == pytest.approx(np.asarray(contract.default_pos)
                                            + np.asarray(contract.action_scale) * a)
        ph = 0.02 / contract.phase_period
        i = sum(s for t, s in contract.obs_terms[:3])
        assert obs[i:i + 2] == pytest.approx([np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)])
        assert obs[-n:] == pytest.approx(a)

    def test_command_is_clamped_to_the_trained_range(self, contract):
        env = self.FakeEnv(contract, {})
        (vx_lo, vx_hi), (vy_lo, vy_hi), (wz_lo, wz_hi) = contract.command_ranges
        assert env.set_command((5.0, -5.0, 5.0)) == pytest.approx([vx_hi, vy_lo, wz_hi])

    def test_sim_env_refuses_an_mjlab_policy(self, contract):
        from sim_env import SimEnv
        with pytest.raises(ValueError, match="scene"):
            SimEnv(obs_cfg=contract)

    def test_the_legacy_stand_contract_is_unchanged(self):
        c = PolicyContract.from_obs_cfg(rl_env.OBS_STAND)
        assert c.joint_order == tuple(rl_env.POLICY_JOINT_ORDER)
        assert c.obs_dim == 30 and c.action_scale == (0.5,) * 8
        assert c.default_pos == pytest.approx(rl_env.DEFAULT_POS_VEC)


@pytest.fixture
def scene_service(monkeypatch):
    """dodo_assets' scene in an in-process sim_service (a thread), enabled, standing in
    `stand`, every topic on private ports (never a running motor_service's)."""
    sys.path.insert(0, str(SIM2SIM.parent))
    import sim2sim
    from sim_service import SimService
    for topic in ipc.DEFAULT_PORTS:           # restored after the test
        monkeypatch.setenv(f"DODO_ZMQ_PORT_{topic.upper()}", "0")
    sim2sim.isolate_ports()
    svc = SimService.from_scene(start="stand", render=False, auto_enable=True)
    th = threading.Thread(target=svc.run, kwargs={"max_wall_s": 60.0}, daemon=True)
    th.start()
    time.sleep(0.3)                           # publishers up, first states out
    try:
        yield svc
    finally:
        svc._running = False                  # run() ends and closes the service
        th.join(timeout=3.0)


def _record_commands(env) -> list:
    """The wire targets env publishes from now on."""
    sent, send = [], env._cmd_pub.send

    def record(msg):
        sent.append(np.asarray(msg.target_pos, dtype=np.float64))
        return send(msg)

    env._cmd_pub.send = record
    return sent


class TestStartFromAPose:
    """run_policy --pose / --takeover (ZmqEnv start_pose / takeover_s): the robot starts
    from `stand`, the policy's first targets blended in from the held ones (HANDOFF
    log 2026-12-08). A `home`-trained policy needs it (`home` tips over under PD on the
    measured model); for a `stand`-trained one the held pose is its default."""

    def test_the_blend(self):
        from zmq_env import takeover_targets
        held = np.array([0.0, 1.0, -1.0], dtype=np.float32)
        pol = np.array([1.0, -1.0, -1.0], dtype=np.float32)
        a = [takeover_targets(held, pol, k, 10)[0] for k in range(1, 13)]
        assert a[0] == pytest.approx(3 * 0.01 - 2 * 0.001)          # smoothstep(0.1)
        assert a[4] == pytest.approx(0.5)                            # half way at k = n/2
        assert all(x < y for x, y in zip(a[:9], a[1:10]))            # monotonic
        assert a[9:] == [1.0, 1.0, 1.0]                              # the policy's from k = n
        assert takeover_targets(held, pol, 3, 10)[2] == -1.0         # nothing to blend

    def test_it_ramps_to_the_pose_and_blends_the_policy_in(self, contract, scene_service):
        from zmq_env import ZmqEnv, takeover_targets
        # A start pose other than the policy's default, so that there is something to
        # blend (only the commands are checked).
        stand = assets.scene_pose("home" if DEFAULT_POSE == "stand" else "stand")
        env = ZmqEnv(obs_cfg=contract, control_dt=contract.step_dt, startup_ramp_s=0.2,
                     start_pose=stand, takeover_s=0.1, disable_on_close=False)
        sent = _record_commands(env)
        try:
            env.reset()
            env.hold_start_pose(0.1)
            stand_wire = np.array([stand[j] for j in ipc.JOINT_ORDER])
            assert sent and sent[-1] == pytest.approx(stand_wire, abs=1e-6)
            n0 = len(sent)
            for _ in range(7):        # zero action: the policy's target is its default
                env.step(np.zeros(env.action_dim, dtype=np.float32))
        finally:
            env.close()
        held = stand_wire[env._wire_idx]
        for k, got in enumerate(sent[n0:], start=1):     # 0.1 s = 5 steps of blend
            exp = np.empty(ipc.N_JOINTS)
            exp[env._wire_idx] = takeover_targets(held, env.default_pos, min(k, 5), 5)
            assert got == pytest.approx(exp, abs=1e-5), k
        home_wire = np.empty(ipc.N_JOINTS)
        home_wire[env._wire_idx] = env.default_pos
        assert np.abs(sent[n0] - stand_wire).max() > 0.0
        assert np.abs(sent[n0] - stand_wire).max() < 0.2 * np.abs(home_wire - stand_wire).max()
        assert sent[-1] == pytest.approx(home_wire, abs=1e-6)

    def test_a_policy_is_refused_at_other_gains(self, contract, scene_service):
        """motor_service still at bring-up's --gain-scale 0.3: nothing moves."""
        from zmq_env import ZmqEnv
        scene_service.set_gain_scale(0.3)
        env = ZmqEnv(obs_cfg=contract, control_dt=contract.step_dt, startup_ramp_s=0.2,
                     disable_on_close=False)
        sent = _record_commands(env)
        try:
            with pytest.raises(RuntimeError, match="gains aren't the policy's"):
                env.reset()
        finally:
            env.close()
        assert sent == []

    def test_run_policy_records_what_the_policy_saw(self, contract, scene_service, tmp_path):
        import run_policy
        out = tmp_path / "run.npz"
        run_policy.main(["--backend", "zmq", "--policy", str(latest()), "--pose", "stand",
                         "--startup-ramp", "0.2", "--steps", "15", "--record", str(out)])
        r = np.load(out)
        assert r["obs"].shape == (15, contract.obs_dim)
        assert r["action"].shape == (15, len(contract.joint_order))
        assert r["pos"].shape == (15, ipc.N_JOINTS) and r["quat"].shape == (15, 4)
        assert list(r["policy_joints"]) == list(contract.joint_order)
        assert (r["imu_age"] < 0.1).all() and (r["states_age"] < 0.1).all()
        assert np.diff(r["t"]).mean() == pytest.approx(contract.step_dt, rel=0.2)
        # The observed joint positions are the recorded wire positions minus the default.
        k = [t for t, _ in contract.obs_terms].index("joint_pos")
        start = sum(n for _, n in contract.obs_terms[:k])
        idx = [ipc.JOINT_INDEX[j] for j in contract.joint_order]
        obs_q = r["obs"][:, start:start + len(idx)]
        assert obs_q[1:] == pytest.approx(r["pos"][1:, idx] - r["default_pos"], abs=0.02)

    def test_run_policy_options(self):
        import run_policy
        with pytest.raises(SystemExit, match="no keyframe 'nope'"):
            run_policy.main(["--backend", "zmq", "--policy", str(latest()), "--pose", "nope"])
        stand = HW / "policies" / "dodo_stand" / "2026-06-30_18-44-06" / "exported" / "policy.onnx"
        with pytest.raises(SystemExit, match="zmq only"):
            run_policy.main(["--backend", "sim", "--task", "stand", "--policy", str(stand),
                             "--pose", "stand"])


class TestRunner:
    def test_schedule(self):
        import run_policy
        s = run_policy.parse_schedule("3:0.3,0,0; 0:0,0,0 ;8:0,0,0.6;")
        assert s == [(0.0, (0.0, 0.0, 0.0), False), (3.0, (0.3, 0.0, 0.0), False),
                     (8.0, (0.0, 0.0, 0.6), False)]
        assert run_policy.command_at(s, 2.99) == ((0.0, 0.0, 0.0), False)
        assert run_policy.command_at(s, 3.0) == ((0.3, 0.0, 0.0), False)
        assert run_policy.command_at(s, 100.0) == ((0.0, 0.0, 0.6), False)
        s = run_policy.parse_schedule("0:0,0,0; 2:0,0,0,step; 5:0.3,0,0 , step")
        assert [step for _, _, step in s] == [False, True, True]
        assert run_policy.command_at(s, 2.5) == ((0.0, 0.0, 0.0), True)
        s = run_policy.parse_schedule("0:0,0,0", step_in_place=True)
        assert s == [(0.0, (0.0, 0.0, 0.0), True)]
        for bad in ("1:0.3,0", "1:0,0,0,walk", "1:step"):
            with pytest.raises(ValueError):
                run_policy.parse_schedule(bad)

    def test_step_in_place_is_refused_for_a_policy_without_the_switch(self, contract):
        import run_policy
        if contract.can_step_in_place:
            pytest.skip("the latest vendored policy has the gait switch")
        with pytest.raises(SystemExit, match="step in place"):
            run_policy.main(["--backend", "zmq", "--policy", str(latest()),
                             "--step-in-place"])

    def test_contract_for_picks_the_onnx_contract(self):
        import run_policy
        stand = HW / "policies" / "dodo_stand" / "2026-06-30_18-44-06" / "exported" / "policy.onnx"
        assert run_policy.contract_for(str(stand), "stand").obs_dim == 30
        assert run_policy.contract_for(str(latest()), "stand").phase_period is not None

    def test_the_stand_policy_still_runs_in_process(self, capsys):
        import run_policy
        stand = HW / "policies" / "dodo_stand" / "2026-06-30_18-44-06" / "exported" / "policy.onnx"
        run_policy.main(["--backend", "sim", "--task", "stand", "--policy", str(stand),
                         "--steps", "25"])
        assert "done." in capsys.readouterr().out

    def test_the_mjlab_stand_port_runs_in_process(self, capsys):
        """unitree_rl_mjlab's Dodo-Stand carries the S26 contract and PD (32/3) in its
        metadata, so --backend sim (SimEnv, the S26 model) takes it."""
        import run_policy
        runs = [p for p in sorted((HW / "policies" / "dodo_stand").glob("*/exported/policy.onnx"))
                if "joint_names" in OnnxPolicy(str(p)).metadata]
        if not runs:
            pytest.skip("no mjlab dodo_stand run vendored")
        assert run_policy.on_simenv_model(run_policy.contract_for(str(runs[-1]), "stand"))
        assert not run_policy.on_simenv_model(run_policy.contract_for(str(latest()), "stand"))
        run_policy.main(["--backend", "sim", "--policy", str(runs[-1]), "--steps", "25"])
        assert "done." in capsys.readouterr().out

    def test_an_mjlab_policy_is_refused_in_process(self):
        import run_policy
        with pytest.raises(SystemExit, match="scene"):
            run_policy.main(["--backend", "sim", "--policy", str(latest())])

    def test_trip_report(self):
        import run_policy
        vel_lim, tau_lim = run_policy.trip_limits()
        assert vel_lim == pytest.approx(5.4) and tau_lim["hip_left"] == pytest.approx(21.6)
        ok_stats = {"max_abs_vel": {j: 1.0 for j in ipc.JOINT_ORDER},
                    "max_abs_torque": {j: 1.0 for j in ipc.JOINT_ORDER}}
        assert run_policy.check_stats(ok_stats)[1]
        ok_stats["max_abs_vel"]["foot_left"] = 6.0
        lines, ok = run_policy.check_stats(ok_stats)
        assert not ok and any("E-STOP" in ln for ln in lines)


# ---------------------------------------------------------------------------------
SCHEDULE = "0:0,0,0; 2:0.3,0,0; 8:0,0,0.6; 11:0,0,0"
SEG = re.compile(r"^\s+([\d.]+)-\s*([\d.]+)\s+\(([^)]*)\)\s+->\s+\(([^)]*)\)\s+([\d.]+) deg"
                 r"\s+([\d.]+|nan)")


@pytest.mark.xfail(CAD_TRAINED, reason=STALE_REASON, strict=False)
@pytest.mark.xfail(HOME_UNHOLDABLE, reason=HOME_REASON, strict=True)
def test_sim2sim_stands_walks_and_turns():
    """tools/sim2sim.py on the vendored policy: floor start in `stand`, enable,
    5 s ramp to `home`, 1 s hold, then 14 s of policy: stand, walk 0.3 m/s, turn
    0.6 rad/s, stop. Real time through ZMQ, ~25 s."""
    p = subprocess.run([sys.executable, str(SIM2SIM), "--policy", str(latest()),
                        "--schedule", SCHEDULE, "--duration", "14", "--hold", "1"],
                       capture_output=True, text=True, timeout=180)
    out = p.stdout + p.stderr
    assert p.returncode == 0, out
    assert "[sim2sim] OK" in out and "nothing would trip" in out, out
    seg = {}
    for line in out.splitlines():
        m = SEG.match(line)
        if m:
            cmd = [float(x) for x in m.group(3).split(",")]
            got = [float(x) for x in m.group(4).split(",")]
            seg[float(m.group(1))] = (cmd, got, float(m.group(5)), float(m.group(6)))
    assert set(seg) == {0.0, 2.0, 8.0, 11.0}, out
    stand, walk, turn, stop = (seg[t][1] for t in (0.0, 2.0, 8.0, 11.0))
    assert abs(stand[0]) < 0.1 and abs(stop[0]) < 0.1, out
    # Steps per second (foot touchdowns): none standing, the gait clock's ~3.3 walking.
    assert seg[0.0][3] < 0.5 and seg[11.0][3] < 0.5, out
    assert 2.0 < seg[2.0][3] < 5.0, out
    walk_lo = 0.07 if FLEX_TRAINED else 0.15                       # 0.3 m/s commanded
    assert walk_lo < walk[0] < 0.45 and abs(walk[1]) < 0.15, out
    # 0.6 rad/s commanded. It turns the right way, but at about a third of the command
    # (no hip yaw joint: it turns by stepping; the training sim shows the same, ~0.2):
    # a known limitation of the 2026-11-25 and 2026-12-07 policies (HANDOFF log), not a
    # sim2sim gap.
    assert 0.1 < turn[2] < 0.9 and abs(turn[0]) < 0.1, out
    assert max(s[2] for s in seg.values()) < 20.0, out            # tilt [deg]


@pytest.mark.skipif(CAD_TRAINED, reason=STALE_REASON)
def test_sim2sim_starts_from_stand_with_a_soft_takeover():
    """The robot's start for the vendored policy (README Bring-up step 8): floor start in
    `stand`, ramp to and hold `stand` (run_policy --pose stand), the policy blended in
    over 0.5 s, then stand still, a small turn (steps nearly in place), step in place
    with the switch, stand still. Nothing trips, in particular at the takeover (straight
    from `stand`, without the blend: 9.4 rad/s). Real time through ZMQ, ~25 s."""
    p = subprocess.run([sys.executable, str(SIM2SIM), "--policy", str(latest()),
                        "--pose", "stand", "--hold", "1", "--duration", "15", "--schedule",
                        "0:0,0,0; 3:0,0,0.15; 9:0,0,0,step; 12:0,0,0"],
                       capture_output=True, text=True, timeout=180)
    out = p.stdout + p.stderr
    assert p.returncode == 0, out
    assert "blended in over 0.50s" in out, out
    assert "[sim2sim] OK" in out and "nothing would trip" in out, out
    seg = {}
    for line in out.splitlines():
        m = SEG.match(line)
        if m:
            got = [float(x) for x in m.group(4).split(",")]
            seg[float(m.group(1))] = (got, float(m.group(5)), float(m.group(6)))
    assert set(seg) == {0.0, 3.0, 9.0, 12.0}, out
    assert seg[0.0][2] < 0.5 and seg[12.0][2] < 0.5, out          # standing still
    assert 2.0 < seg[3.0][2] < 5.0 and 2.0 < seg[9.0][2] < 5.0, out  # stepping
    for t in seg:
        assert abs(seg[t][0][0]) < 0.1 and abs(seg[t][0][1]) < 0.1, out   # in place
    assert max(s[1] for s in seg.values()) < 20.0, out              # tilt [deg]


def test_sim2sim_teleop_keys(contract, monkeypatch):
    """--teleop: viewer key presses (GLFW codes) step (vx, vy, wz), clamped into the
    policy's trained ranges; End stops; other keys (the viewer's own) do nothing.
    And sim_service's ctl `keys` hands over what its viewer queued, once."""
    sys.path.insert(0, str(SIM2SIM.parent))
    import sim2sim as s
    r = contract.command_ranges
    assert r is not None
    c = s.teleop_command((0.0, 0.0, 0.0), [s.KEY_UP] * 3 + [s.KEY_LEFT], r)
    assert c == (0.3, 0.0, 0.2)
    c = s.teleop_command(c, [s.KEY_UP] * 50 + [s.KEY_PAGE_DOWN] * 50, r)
    assert c == (r[0][1], r[1][0], 0.2)
    c = s.teleop_command(c, [s.KEY_END, s.KEY_DOWN, s.KEY_RIGHT, s.KEY_DELETE], r)
    assert c == (-0.1, 0.1, -0.2)
    assert s.teleop_command(c, [ord("W"), ord(" "), 257], r) == c
    # Home toggles step in place, End (stop) turns it off; neither moves the command.
    assert s.teleop_step(False, [s.KEY_HOME]) is True
    assert s.teleop_step(True, [s.KEY_HOME]) is False
    assert s.teleop_step(True, [s.KEY_END]) is False
    assert s.teleop_step(True, [s.KEY_UP, ord("W")]) is True
    assert s.teleop_command(c, [s.KEY_HOME], r) == c

    from sim_service import SimService
    for topic in ipc.DEFAULT_PORTS:           # restored after the test
        monkeypatch.setenv(f"DODO_ZMQ_PORT_{topic.upper()}", "0")
    s.isolate_ports()                         # never the defaults (a real service)
    svc = SimService.from_scene(render=False)
    try:
        svc._keys.extend([s.KEY_UP, s.KEY_LEFT])   # what the viewer thread does
        assert svc._ctl_keys({}) == {"keys": [s.KEY_UP, s.KEY_LEFT], "viewer": False}
        assert svc._ctl_keys({})["keys"] == []
    finally:
        svc.close()
