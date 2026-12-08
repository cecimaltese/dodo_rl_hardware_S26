"""
rl_env.py — the sim-to-real Env interface + the policy contracts.

This is the single substitution point for deploying the trained policy: a runner
loops `action = policy(obs); obs = env.step(action)` against an `Env`, and the SAME
loop runs in MuJoCo (`SimEnv`) for verification and on the real robot (`ZmqEnv`)
for deployment. Everything the policy "knows" — joint order, default pose, action
scaling, and the observation layout — is a `PolicyContract`, owned by the Env base,
so both backends are identical.

Two kinds of policy:

  * mjlab policies (unitree_rl_mjlab's `Dodo-Flat`, 2026-11-25 on): the contract
    travels INSIDE the exported policy.onnx as metadata (joint_names,
    default_joint_pos, action_scale, observation_names/_dims/_scales, phase_period,
    phase_gate, gains, effort limits, ...): `PolicyContract.from_onnx(path)`. Nothing
    to keep in sync by hand; the contract below for the old policies stays as it was.
    A policy with phase_gate "gait_switch" (2026-11-26 on) also takes a step-in-place
    switch (`Env.set_step_in_place`): gait clock at (0, 0) = stand still, clock
    running with a zero command = step in place.
  * the S26 Isaac Lab policies (dodo_rl), whose contract is hard-coded below:
    `PolicyContract.from_obs_cfg(OBS_STAND / OBS_FLAT)`.

Contract extracted from the IsaacLab training config
(`dodo_rl/.../tasks/locomotion/`, dumped `params/env.yaml`):

  * Action = per-joint position target, `JointPositionAction`:
        target = default_joint_pos + ACTION_SCALE * action          (radians)
    with ACTION_SCALE = 0.5, use_default_offset = True. action_dim = 8.

  * Observation (concatenated, declaration order, all scales = 1.0):
        dodo_flat  (walking, obs_dim 36): base_lin_vel(3), base_ang_vel(3),
            projected_gravity(3), velocity_commands(3), joint_pos_rel(8),
            joint_vel(8), last_action(8)
        dodo_stand (balance, obs_dim 30): base_ang_vel(3), projected_gravity(3),
            joint_pos_rel(8), joint_vel(8), last_action(8)
      (stand drops base_lin_vel + velocity_commands — base_lin_vel is unobservable
       on the real robot, so dodo_stand is the deployable target; dodo_flat is
       sim-verification-only.)

  * Joint order is the IsaacLab/PhysX articulation order (regex ".*",
    preserve_order=False → BFS of the kinematic tree), which is NOT the URDF/MuJoCo
    order. SimEnv/ZmqEnv therefore map to this order BY NAME.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

TWO_PI = 2.0 * math.pi

# --- Joint order the POLICY expects (IsaacLab/PhysX articulation order). ----------
# PhysX orders DOFs breadth-first by tree depth → TYPE-GROUPED (all hips, then all
# upper_legs, then lower_legs, then feet), and within each level LEFT precedes RIGHT.
# This is NOT the URDF/MuJoCo order (which is per-leg, right-first); SimEnv/ZmqEnv
# remap to this order BY NAME.
# Empirically pinned in MuJoCo with the dodo_stand policy (test_sim2sim_consistency):
# this order stands stably 30 s+; right-first or per-leg orders flip the robot <1 s.
POLICY_JOINT_ORDER: List[str] = [
    "hip_left", "hip_right",
    "upper_leg_left", "upper_leg_right",
    "lower_leg_left", "lower_leg_right",
    "foot_left", "foot_right",
]

# Test/override hook: set DODO_JOINT_ORDER="a,b,..." to override (used to verify
# the order in sim). Remove or ignore in production once the order is confirmed.
import os as _os
if _os.environ.get("DODO_JOINT_ORDER"):
    POLICY_JOINT_ORDER = _os.environ["DODO_JOINT_ORDER"].split(",")

# Default (home) joint positions in radians. MUST match dodo.py init_state.joint_pos
# (the pose the policy is trained around) — change both together and retrain.
# Bird-like crouch: knee (lower_leg) folds BACKWARD (negative). Validated upright in
# MuJoCo at ~0.44 m base height.
_DEFAULT_POS_PATTERNS = {
    "hip_": 0.0,         # hip roll neutral
    "upper_leg_": 0.20,  # hip pitch: + swings the thigh BACK (URDF axis +y)
    "lower_leg_": -0.50, # knee: - swings the shank forward, knee points back (bird-like)
    "foot_": 0.30,       # ankle: + toes down; 0.2 - 0.5 + 0.3 = 0 keeps the sole flat
}


def _default_pos_for(joint: str) -> float:
    for prefix, val in _DEFAULT_POS_PATTERNS.items():
        if joint.startswith(prefix):
            return val
    raise KeyError(f"no default pose pattern for joint '{joint}'")


DEFAULT_JOINT_POS: Dict[str, float] = {j: _default_pos_for(j) for j in POLICY_JOINT_ORDER}
DEFAULT_POS_VEC: np.ndarray = np.array([DEFAULT_JOINT_POS[j] for j in POLICY_JOINT_ORDER],
                                       dtype=np.float32)

ACTION_SCALE = 0.5  # JointPositionActionCfg.scale

# Gravity direction in world frame (IsaacLab GRAVITY_VEC_W), used for projected_gravity.
GRAVITY_VEC_W = np.array([0.0, 0.0, -1.0], dtype=np.float32)


# --- Observation layout -----------------------------------------------------------
# Each term -> its size. Order here is the concatenation order.
_TERM_SIZES = {
    "base_lin_vel": 3,
    "base_ang_vel": 3,
    "projected_gravity": 3,
    "velocity_commands": 3,
    "joint_pos_rel": len(POLICY_JOINT_ORDER),
    "joint_vel": len(POLICY_JOINT_ORDER),
    "last_action": len(POLICY_JOINT_ORDER),
}


@dataclass
class ObsCfg:
    """Ordered list of observation terms the policy was trained on."""
    terms: List[str]

    @property
    def dim(self) -> int:
        return sum(_TERM_SIZES[t] for t in self.terms)

    def validate(self):
        for t in self.terms:
            if t not in _TERM_SIZES:
                raise KeyError(f"unknown obs term '{t}'")


# Preset layouts (match the two registered IsaacLab tasks).
OBS_FLAT = ObsCfg(terms=[
    "base_lin_vel", "base_ang_vel", "projected_gravity", "velocity_commands",
    "joint_pos_rel", "joint_vel", "last_action",
])  # dim 36 — dodo_flat (walking), SIM-ONLY (needs base_lin_vel)
OBS_STAND = ObsCfg(terms=[
    "base_ang_vel", "projected_gravity", "joint_pos_rel", "joint_vel", "last_action",
])  # dim 30 — dodo_stand (balance), DEPLOYABLE


# --- Policy contracts ---------------------------------------------------------------
# What the runtime can put into an observation, by term name. The S26 Isaac Lab names
# and mjlab's names for the same quantity map to the same source; a contract naming
# anything else is refused before anything moves.
#   base_lin_vel        body-frame linear velocity (SIM-ONLY: sim_service's ground truth)
#   base_ang_vel        body-frame gyro [rad/s]
#   projected_gravity   gravity unit vector in the body frame (0, 0, -1 level)
#   command             (vx, vy, yaw rate), body frame       (Isaac Lab: velocity_commands)
#   phase               gait clock (sin, cos) of 2 pi t / period, t = policy steps x dt;
#                       (0, 0) while the gait is off, by the contract's phase_gate:
#                       "command": |command| < phase_command_threshold (2026-11-25)
#                       "gait_switch": the step-in-place switch is off and
#                         |v_xy| + |w_z| <= threshold: (0, 0) = stand still, the
#                         clock with a zero command = step in place
#   joint_pos           joint angle - default pose           (Isaac Lab: joint_pos_rel)
#   joint_vel           joint velocity
#   actions             the previous raw action               (Isaac Lab: last_action)
_TERM_SOURCE = {
    "base_lin_vel": "base_lin_vel",
    "base_ang_vel": "base_ang_vel",
    "projected_gravity": "projected_gravity",
    "velocity_commands": "command", "command": "command",
    "phase": "phase",
    "joint_pos_rel": "joint_pos", "joint_pos": "joint_pos",
    "joint_vel": "joint_vel",
    "last_action": "actions", "actions": "actions",
}


@dataclass(frozen=True)
class PolicyContract:
    """Everything the runtime must reproduce for one policy. Joint quantities are in
    the policy's joint order (`joint_order`), mapped to the wire BY NAME."""
    joint_order: Tuple[str, ...]
    default_pos: Tuple[float, ...]
    action_scale: Tuple[float, ...]
    obs_terms: Tuple[Tuple[str, int], ...]          # (term name, size), input order
    obs_scales: Optional[Tuple[float, ...]] = None  # per term; None = all 1
    phase_period: Optional[float] = None            # [s], for a `phase` term
    phase_command_threshold: float = 0.1
    phase_gate: str = "command"                     # PHASE_GATES; see gait_phase()
    step_dt: Optional[float] = None                 # the policy's control period [s]
    command_ranges: Optional[Tuple[Tuple[float, float], ...]] = None  # vx, vy, wz
    # The actuator model it was trained with (natural joint order; information and
    # checks, the runtime doesn't apply them).
    stiffness: Optional[Tuple[float, ...]] = None
    damping: Optional[Tuple[float, ...]] = None
    effort_limit: Optional[Tuple[float, ...]] = None
    armature: Optional[Tuple[float, ...]] = None
    source: str = ""
    metadata: Dict[str, str] = field(default_factory=dict, compare=False)

    @property
    def obs_dim(self) -> int:
        return sum(n for _, n in self.obs_terms)

    @property
    def term_names(self) -> List[str]:
        return [t for t, _ in self.obs_terms]

    @property
    def needs_lin_vel(self) -> bool:
        return "base_lin_vel" in self.term_names

    @property
    def can_step_in_place(self) -> bool:
        """Trained with a gait switch: the clock running with a zero command means
        step in place, (0, 0) means stand still."""
        return "phase" in [_TERM_SOURCE.get(t) for t in self.term_names] \
            and self.phase_gate == "gait_switch"

    def validate(self) -> None:
        n = len(self.joint_order)
        if len(set(self.joint_order)) != n:
            raise ValueError(f"duplicate joints in {self.joint_order}")
        for what, v in (("default_pos", self.default_pos), ("action_scale", self.action_scale)):
            if len(v) != n:
                raise ValueError(f"{what} has {len(v)} entries for {n} joints")
        sizes = {"base_lin_vel": 3, "base_ang_vel": 3, "projected_gravity": 3,
                 "command": 3, "phase": 2, "joint_pos": n, "joint_vel": n, "actions": n}
        for term, size in self.obs_terms:
            src = _TERM_SOURCE.get(term)
            if src is None:
                raise KeyError(f"obs term '{term}': the runtime can't produce it "
                               f"(knows {sorted(_TERM_SOURCE)})")
            if size != sizes[src]:
                raise ValueError(f"obs term '{term}' has size {size}, expected {sizes[src]}")
            if src == "phase" and not self.phase_period:
                raise ValueError("a `phase` term needs phase_period")
        if self.obs_scales is not None and len(self.obs_scales) != len(self.obs_terms):
            raise ValueError("obs_scales: one per term")
        if self.phase_gate not in PHASE_GATES:
            raise ValueError(f"phase_gate '{self.phase_gate}': the runtime knows "
                             f"{PHASE_GATES}")

    @classmethod
    def from_obs_cfg(cls, obs_cfg: ObsCfg) -> "PolicyContract":
        """The hard-coded S26 Isaac Lab contract (dodo_stand / dodo_flat)."""
        obs_cfg.validate()
        n = len(POLICY_JOINT_ORDER)
        return cls(joint_order=tuple(POLICY_JOINT_ORDER),
                   default_pos=tuple(float(x) for x in DEFAULT_POS_VEC),
                   action_scale=(ACTION_SCALE,) * n,
                   obs_terms=tuple((t, _TERM_SIZES[t]) for t in obs_cfg.terms),
                   source="rl_env (Isaac Lab dodo_rl)")

    @classmethod
    def from_metadata(cls, meta: Dict[str, str], source: str = "") -> "PolicyContract":
        """A contract from an mjlab policy.onnx's metadata (unitree_rl_mjlab exports
        it with every checkpoint; DodoVelocityOnPolicyRunner adds the Dodo keys)."""
        missing = [k for k in ("joint_names", "default_joint_pos", "action_scale",
                               "observation_names", "observation_dims")
                   if k not in meta]
        if missing:
            raise KeyError(f"{source or 'policy'}: metadata lacks {missing} — not an "
                           f"mjlab Dodo export?")

        def floats(key: str) -> Optional[Tuple[float, ...]]:
            return (tuple(float(x) for x in meta[key].split(",")) if key in meta
                    else None)

        joints = tuple(meta["joint_names"].split(","))
        names = meta["observation_names"].split(",")
        dims = [int(float(x)) for x in meta["observation_dims"].split(",")]
        if len(names) != len(dims):
            raise ValueError(f"{len(names)} observation names, {len(dims)} dims")
        scale = floats("action_scale")
        if len(scale) == 1:
            scale = scale * len(joints)
        ranges = floats("command_ranges")
        c = cls(joint_order=joints,
                default_pos=floats("default_joint_pos"),
                action_scale=scale,
                obs_terms=tuple(zip(names, dims)),
                obs_scales=floats("observation_scales"),
                phase_period=float(meta["phase_period"]) if "phase_period" in meta else None,
                phase_command_threshold=float(meta.get("phase_command_threshold", 0.1)),
                phase_gate=meta.get("phase_gate", "command"),
                step_dt=float(meta.get("step_dt", 0.02)),
                command_ranges=(tuple(zip(ranges[0::2], ranges[1::2])) if ranges else None),
                stiffness=floats("joint_stiffness"), damping=floats("joint_damping"),
                effort_limit=floats("joint_effort_limit"), armature=floats("joint_armature"),
                source=source, metadata=dict(meta))
        c.validate()
        return c

    @classmethod
    def from_onnx(cls, path: str) -> "PolicyContract":
        return cls.from_metadata(read_onnx_metadata(path), source=str(path))


def read_onnx_metadata(path: str) -> Dict[str, str]:
    """The metadata_props of an .onnx file (empty for the S26 Isaac Lab exports)."""
    import onnxruntime as ort
    sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    return dict(sess.get_modelmeta().custom_metadata_map)


def is_mjlab_policy(path: str) -> bool:
    """True if the .onnx carries an mjlab contract (joint_names etc.)."""
    return "joint_names" in read_onnx_metadata(path)


PHASE_GATES = ("command", "gait_switch")


def gait_on(command: np.ndarray, threshold: float, gate: str = "command",
            step_in_place: bool = False) -> bool:
    """Whether the gait clock runs (unitree_rl_mjlab's `phase` gating):
      "command"      (the 2026-11-25 policy): |(vx, vy, wz)| >= threshold
      "gait_switch"  (mdp.GaitVelocityCommand): step_in_place, or a motion command,
                     |v_xy| + |w_z| > threshold"""
    c = np.asarray(command, dtype=np.float64).reshape(3)
    if gate == "command":
        return float(np.linalg.norm(c)) >= threshold
    if gate == "gait_switch":
        return bool(step_in_place) or float(np.linalg.norm(c[:2]) + abs(c[2])) > threshold
    raise ValueError(f"phase_gate '{gate}': expected one of {PHASE_GATES}")


def gait_phase(steps: int, step_dt: float, period: float, command: np.ndarray,
               threshold: float, gate: str = "command",
               step_in_place: bool = False) -> np.ndarray:
    """mjlab's `phase` observation: (sin, cos) of 2 pi (t mod period) / period with
    t = steps x step_dt since the policy started (the episode clock), (0, 0) while
    the gait is off (gait_on(): the robot is meant to stand still)."""
    if not gait_on(command, threshold, gate, step_in_place):
        return np.zeros(2, dtype=np.float32)
    ph = ((steps * step_dt) % period) / period
    return np.array([math.sin(TWO_PI * ph), math.cos(TWO_PI * ph)], dtype=np.float32)


class Env(ABC):
    """Sim-to-real environment interface.

    Subclasses provide the raw signals (`_read_signals`) and how a position target
    is applied + time advanced (`_apply_and_advance`). This base owns the policy
    contract: action->target mapping, observation assembly, last_action state and
    the gait clock. All joint quantities here are in the POLICY joint order
    (`self.joint_order`), radians / rad·s.
    """

    def __init__(self, obs_cfg: Union[ObsCfg, PolicyContract],
                 command: Sequence[float] = (0.0, 0.0, 0.0),
                 control_dt: float = 0.02):
        if isinstance(obs_cfg, PolicyContract):
            self.contract = obs_cfg
            self.obs_cfg = None
        else:
            self.contract = PolicyContract.from_obs_cfg(obs_cfg)
            self.obs_cfg = obs_cfg
        self.contract.validate()
        if self.contract.step_dt is not None and abs(control_dt - self.contract.step_dt) > 1e-9:
            raise ValueError(f"control_dt {control_dt} s, but the policy was trained "
                             f"at {self.contract.step_dt} s")
        self.joint_order: List[str] = list(self.contract.joint_order)
        self.default_pos = np.asarray(self.contract.default_pos, dtype=np.float32)
        self.action_scale = np.asarray(self.contract.action_scale, dtype=np.float32)
        self.control_dt = control_dt                          # 50 Hz
        self.n_joints = len(self.joint_order)
        self.command = np.zeros(3, dtype=np.float32)          # (vx, vy, yaw_rate)
        self.step_in_place = False                            # the gait switch
        self.set_command(command)
        self._last_action = np.zeros(self.n_joints, dtype=np.float32)
        self._steps = 0                                       # policy steps since reset

    # ---- dimensions ----
    @property
    def obs_dim(self) -> int:
        return self.contract.obs_dim

    @property
    def action_dim(self) -> int:
        return self.n_joints

    # ---- policy contract ----
    def set_command(self, command: Sequence[float]) -> np.ndarray:
        """Set (vx, vy, yaw rate). Clamped into the policy's trained command ranges
        when the contract has them (outside them it was never trained)."""
        c = np.asarray(command, dtype=np.float32).reshape(3).copy()
        if self.contract.command_ranges:
            lo = np.array([r[0] for r in self.contract.command_ranges], dtype=np.float32)
            hi = np.array([r[1] for r in self.contract.command_ranges], dtype=np.float32)
            c = np.clip(c, lo, hi)
        self.command = c
        return c

    def set_step_in_place(self, on: bool) -> None:
        """The gait switch (a policy trained with one: contract.can_step_in_place):
        on = the gait clock runs even with a zero command, so the policy steps in
        place; off = with a zero command the clock reads (0, 0) and it stands still.
        Motion commands run the clock either way."""
        if on and not self.contract.can_step_in_place:
            raise ValueError(f"{self.contract.source or 'this policy'} wasn't trained "
                             f"to step in place (phase_gate "
                             f"'{self.contract.phase_gate}', not 'gait_switch')")
        self.step_in_place = bool(on)

    @property
    def gait_on(self) -> bool:
        """The gait clock runs (stepping: walking, or in place)."""
        c = self.contract
        return gait_on(self.command, c.phase_command_threshold, c.phase_gate,
                       self.step_in_place)

    def action_to_targets(self, action: np.ndarray) -> np.ndarray:
        """Map a raw policy action to absolute joint position targets [rad],
        in policy order: target = default_pos + action_scale * action."""
        return self.default_pos + self.action_scale * np.asarray(action, dtype=np.float32)

    def _term_value(self, src: str, signals: Dict[str, np.ndarray]) -> np.ndarray:
        if src == "command":
            return self.command
        if src == "actions":
            return self._last_action
        if src == "phase":
            c = self.contract
            return gait_phase(self._steps, self.control_dt, c.phase_period, self.command,
                              c.phase_command_threshold, c.phase_gate,
                              self.step_in_place)
        if src == "joint_pos":
            return np.asarray(signals["joint_pos"], dtype=np.float32) - self.default_pos
        return signals[src]

    def _assemble_obs(self, signals: Dict[str, np.ndarray]) -> np.ndarray:
        """Concatenate the contract's obs terms from a signal dict."""
        parts = []
        scales = self.contract.obs_scales or (1.0,) * len(self.contract.obs_terms)
        for (term, size), scale in zip(self.contract.obs_terms, scales):
            v = np.asarray(self._term_value(_TERM_SOURCE[term], signals),
                           dtype=np.float32).reshape(-1)
            if v.size != size:
                raise ValueError(f"obs term '{term}' has size {v.size}, expected {size}")
            parts.append(v * scale if scale != 1.0 else v)
        return np.concatenate(parts).astype(np.float32)

    def get_observation(self) -> np.ndarray:
        return self._assemble_obs(self._read_signals())

    def step(self, action: Sequence[float]) -> np.ndarray:
        """Apply one policy action and return the next observation."""
        action = np.asarray(action, dtype=np.float32).reshape(-1)
        if action.size != self.n_joints:
            raise ValueError(f"action dim {action.size} != {self.n_joints}")
        self._last_action = action
        targets = self.action_to_targets(action)
        self._apply_and_advance(targets)
        self._steps += 1
        return self.get_observation()

    def reset(self) -> np.ndarray:
        self._last_action = np.zeros(self.n_joints, dtype=np.float32)
        self._steps = 0
        self._reset_backend()
        return self.get_observation()

    # ---- backend hooks ----
    @abstractmethod
    def _read_signals(self) -> Dict[str, np.ndarray]:
        """Return raw signals in POLICY joint order (self.joint_order): base_lin_vel(3),
        base_ang_vel(3), projected_gravity(3), joint_pos(n) [absolute rad],
        joint_vel(n). (The command, the clock and last_action are added by the
        base, which also subtracts the default pose.)"""

    @abstractmethod
    def _apply_and_advance(self, targets: np.ndarray) -> None:
        """Apply joint position targets [rad, policy order] and advance one
        control step (sim: step physics; real: publish + wait control_dt)."""

    def _reset_backend(self) -> None:
        """Optional per-backend reset (sim: re-pose robot)."""

    def close(self) -> None:
        """Optional cleanup."""


# --- Helpers shared by backends -------------------------------------------------
def projected_gravity_from_quat(quat_wxyz: Sequence[float]) -> np.ndarray:
    """Gravity unit vector expressed in the body frame = R_wb^T @ (0,0,-1).
    quat is (w, x, y, z). Matches IsaacLab mdp.projected_gravity."""
    w, x, y, z = quat_wxyz
    # Rotation matrix world<-body; we need body<-world = transpose, applied to g_w.
    # Equivalent: rotate g_w by the inverse (conjugate) quaternion.
    gx, gy, gz = GRAVITY_VEC_W
    # v' = q^-1 * v * q  ; for unit quat q^-1 = (w,-x,-y,-z).
    # Use rotation-matrix transpose form for clarity.
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)
    return (R.T @ np.array([gx, gy, gz], dtype=np.float32)).astype(np.float32)


class OnnxPolicy:
    """Loads an exported rsl_rl policy.onnx (input 'obs', output 'actions')."""

    def __init__(self, path: str):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.out_name = self.sess.get_outputs()[0].name
        self.obs_dim = self.sess.get_inputs()[0].shape[-1]
        self.action_dim = self.sess.get_outputs()[0].shape[-1]
        self.metadata: Dict[str, str] = dict(self.sess.get_modelmeta().custom_metadata_map)

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float32).reshape(1, -1)
        out = self.sess.run([self.out_name], {self.in_name: x})[0]
        return out.reshape(-1).astype(np.float32)
