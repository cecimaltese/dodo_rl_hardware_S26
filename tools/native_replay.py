"""Compare the C++ policy against a run_policy.py .npz recording without robot I/O."""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import dodo_ipc as ipc
from native_runtime import DEFAULT_BINARY


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--policy", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    args = parser.parse_args()
    with np.load(args.recording) as run, tempfile.TemporaryDirectory() as work:
        action = run["action"]
        previous = np.concatenate((np.zeros_like(action[:1]), action[:-1]))
        wire_joints = list(run["wire_joints"])
        order = [wire_joints.index(name) for name in ipc.JOINT_ORDER]
        phase_time = np.arange(len(action)) * float(run["control_dt"])
        frames = np.column_stack((
            phase_time, run["step_in_place"], run["command"],
            run["pos"][:, order], run["vel"][:, order], run["gyro"], run["accel"],
            run["quat"], previous,
        ))
        input_path, output_path = Path(work) / "frames.txt", Path(work) / "native.csv"
        np.savetxt(input_path, frames, fmt="%.17g")
        subprocess.run([args.binary.resolve(), "--policy", args.policy, "--replay", input_path,
                        "--record", output_path], check=True)

        data = np.genfromtxt(output_path, delimiter=",", names=True, ndmin=1)

        def columns(prefix, count):
            return np.column_stack([data[f"{prefix}{i}"] for i in range(count)])

        observation = run["obs"]
        q = run["default_pos"] + run["action_scale"] * action
        policy_joints = list(run["policy_joints"])
        q = q[:, [policy_joints.index(name) for name in ipc.JOINT_ORDER]]
        for name, actual, expected, tolerance in (
            ("Observation", columns("obs", observation.shape[1]), observation, 2e-6),
            ("Action", columns("action", action.shape[1]), action, 2e-5),
            ("Target", columns("target", q.shape[1]), q, 5e-6),
        ):
            print(f"{name} max absolute error {np.max(np.abs(actual - expected)):.3g}")
            np.testing.assert_allclose(actual, expected, atol=tolerance, rtol=0)


if __name__ == "__main__":
    main()
