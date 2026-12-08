"""tools/imu_latency.py's analysis on synthetic streams: the lag between the gyro and
the legs' pitch-chain rate, the gyro against the fused orientation, the pitch check."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))

import dodo_ipc as ipc  # noqa: E402
import imu_latency as il  # noqa: E402


def test_best_lag_finds_a_known_delay():
    dt = 0.001
    t = np.arange(0, 10, dt)
    a = np.sin(2 * np.pi * 1.3 * t) + 0.5 * np.sin(2 * np.pi * 2.9 * t + 1.0)
    b = np.interp(t - 0.023, t, a)                   # b is a, 23 ms later
    lag, corr = il.best_lag(a, b, dt)
    assert lag == pytest.approx(0.023, abs=0.001) and corr > 0.99
    lag, corr = il.best_lag(a, -b, dt)
    assert lag == pytest.approx(0.023, abs=0.001) and corr < -0.99


def _streams(imu_delay_s: float, chain_offset: float = 0.0):
    """A body rocking in pitch on flat feet: pitch = -(pitch-chain sum) (+ offset in the
    joints' zeros), the IMU at 68 Hz arriving imu_delay_s later than the 200 Hz states."""
    def pitch(t):
        return 0.04 * math.sin(2 * math.pi * 1.4 * t) + 0.02 * math.sin(2 * math.pi * 0.6 * t)

    def rate(t):
        return (0.04 * 2 * math.pi * 1.4 * math.cos(2 * math.pi * 1.4 * t)
                + 0.02 * 2 * math.pi * 0.6 * math.cos(2 * math.pi * 0.6 * t))
    states, imu = [], []
    for k in range(int(12 / 0.005)):
        t = k * 0.005
        pos, vel = [0.0] * ipc.N_JOINTS, [0.0] * ipc.N_JOINTS
        for side in ("left", "right"):     # put the whole chain into the knee
            pos[ipc.JOINT_INDEX[f"lower_leg_{side}"]] = -pitch(t) + chain_offset
            vel[ipc.JOINT_INDEX[f"lower_leg_{side}"]] = -rate(t)
        states.append((t, ipc.MotorStates(pos=pos, vel=vel, torque=[0.0] * ipc.N_JOINTS,
                                          joint_flags=[0] * ipc.N_JOINTS, global_flags=0)))
    for k in range(int(12 * 68)):
        t = k / 68.0
        p = pitch(t)                       # body rotated about +y by p (nose down)
        q = (math.cos(p / 2), 0.0, math.sin(p / 2), 0.0)
        imu.append((t + imu_delay_s, ipc.ImuSample(gyro=(0.0, rate(t), 0.0),
                                                  accel=(0.0, 0.0, 9.81), quat=q,
                                                  flags=ipc.IMU_QUAT_VALID)))
    return imu, states


def test_analyse_measures_the_imu_delay_and_the_pitch_mismatch():
    r = il.analyse(*_streams(0.0))
    assert r["imu_lag_ms"] == pytest.approx(0.0, abs=1.5) and r["imu_lag_corr"] > 0.95
    assert r["gyro_y_gain"] == pytest.approx(1.0, abs=0.05) and r["gyro_y_corr"] > 0.95
    assert r["pitch_mismatch_deg"] == pytest.approx(0.0, abs=0.05)
    r = il.analyse(*_streams(0.025, chain_offset=0.05))
    assert r["imu_lag_ms"] == pytest.approx(25.0, abs=1.5) and r["imu_lag_corr"] > 0.95
    assert r["pitch_mismatch_deg"] == pytest.approx(math.degrees(0.05), abs=0.05)
    assert "IMU LATE BY +25" in il.report(r)


def _pipeline_streams(delay_s: float, sign: float = -1.0, zero: float = 3.7):
    """lower_leg_left's ODrive (node 3) rocking: encoder estimates at 100 Hz on CAN, and
    motor_states at 200 Hz publishing the newest frame received delay_s ago."""
    import fleet_config as fc
    import real2sim
    scale = 2 * math.pi / real2sim.gear_ratio("lower_leg_left")
    node = next(c.node_id for c in fc.OD_JOINTS if c.name == "lower_leg_left")
    t_can = np.arange(0, 8, 0.01) + 0.0013
    raw = zero + 0.05 * np.sin(2 * np.pi * 1.2 * t_can) / scale
    frames = {"od": [(t, node, r, 0.0) for t, r in zip(t_can, raw)], "dm": []}
    states = []
    for k in range(int(8 / 0.005)):
        t = k * 0.005
        i = np.searchsorted(t_can, t - delay_s, side="right") - 1
        pos = [0.0] * ipc.N_JOINTS
        if i >= 0:
            pos[ipc.JOINT_INDEX["lower_leg_left"]] = float(np.float32(sign * (raw[i] - zero) * scale))
        states.append((t, ipc.MotorStates(pos=pos, vel=[0.0] * ipc.N_JOINTS,
                                          torque=[0.0] * ipc.N_JOINTS,
                                          joint_flags=[0] * ipc.N_JOINTS, global_flags=0)))
    return frames, states


@pytest.mark.parametrize("delay_ms", [2.0, 50.0])
def test_pipeline_timing_finds_the_delay(delay_ms):
    frames, states = _pipeline_streams(delay_ms / 1000)
    med, p95, mx, n = il.pipeline(frames, states)["lower_leg_left"]
    assert n > 500
    assert delay_ms <= med <= delay_ms + 5.5          # + up to one 200 Hz publish period
    assert mx <= delay_ms + 5.5
