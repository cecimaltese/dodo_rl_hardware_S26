"""
imu_latency.py — PASSIVE check of the IMU against the joints, on the robot: how late
the IMU is relative to the joint states (both as the policy receives them), whether
the gyro agrees with the fused orientation (units, axes), and whether the IMU's pitch
agrees with the legs' joint angles (joint zeros, IMU mount). It only listens (SUB on
motor_states and imu): it sends nothing to any service.

Run it while the PD stand holds the robot on the floor, feet flat (README Bring-up
step 7: `tools/dodo_startup.py --pose stand`), and rock the robot forward and back by
the body, about once or twice a second, for the whole recording: firmly enough that
"rocking" reads 10 deg/s or more, but keep the feet flat (no heel or toe lifting).

    python3 tools/imu_latency.py --seconds 15 --save rock.npz

It also times motor_service itself, when the CAN buses are there: it reads the drives'
raw frames (receive only: can_od's encoder estimates, can_dm's feedback) and reports
per joint how long a new reading takes to show up in motor_states. And it breaks the
IMU-vs-joints lag down per pitch joint, to show where a delay comes from.

With both soles flat on the floor every leg's pitch joints (upper_leg + lower_leg +
foot, all about the body's y axis) set the body's pitch: pitch = -(their sum). So the
gyro's y must read minus the rate of that sum. The lag that best lines the two up is
how much later the IMU arrives than the joint states. Why it matters: in sim the
2026-12-07 gait policy falls within seconds once the IMU is ~25 ms later than the joint
states (HANDOFF log 2026-12-08 (b)). Checked in sim against an injected IMU delay: with
none it reads +8..+10 ms (the sim's soft foot contact), with 20 ms (+ the 100 Hz sample
spacing) +33..+35 ms. Standing still, the same relation checks the zeros:
the IMU's pitch must equal minus the mean pitch-chain sum, so a difference is a joint
zero error (that leg's three pitch joints together) or an IMU pitch error.
"""
from __future__ import annotations

import argparse
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dodo_ipc as ipc  # noqa: E402
from rl_env import projected_gravity_from_quat  # noqa: E402

PITCH_CHAIN = ("upper_leg", "lower_leg", "foot")
GRID_DT = 0.001          # analysis grid [s]
MAX_LAG_S = 0.15


def _decode_od(m):
    """An ODrive Get_Encoder_Estimates frame -> (node, pos [turns], vel [turns/s])."""
    if (m.arbitration_id & 0x1F) == 0x09 and len(m.data) >= 8:
        pos, vel = struct.unpack("<ff", bytes(m.data[:8]))
        return (m.arbitration_id >> 5, pos, vel)
    return None


def _decode_dm(m, feedback_ids):
    """A Damiao MIT feedback frame -> (feedback id, pos [rad], vel [rad/s]): the
    damiao_motor decoding (4340P: +-12.5 rad in 16 bits, +-10 rad/s in 12)."""
    if len(m.data) == 8 and m.arbitration_id in feedback_ids:
        d = bytes(m.data)
        return (m.arbitration_id, ((d[1] << 8) | d[2]) * 25.0 / 65535 - 12.5,
                ((d[3] << 4) | (d[4] >> 4)) * 20.0 / 4095 - 10.0)
    return None


def record(seconds: float, can_buses: bool = True) -> Tuple[list, list, dict]:
    """[(arrival time, msg)] of the imu and motor_states streams for `seconds`, and the
    drives' raw CAN frames {"od": [(t, node, pos, vel)], "dm": [(t, id, pos, vel)]}
    when can_buses (receive only; {} if python-can or the buses aren't there)."""
    imu, states, frames = [], [], {}

    def grab(topic, out):
        sub = ipc.Subscriber(topic, conflate=False)
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < seconds:
                m = sub.recv(timeout_s=0.5)
                if m is not None:
                    out.append((time.monotonic(), m))
        finally:
            sub.close()

    def grab_can(channel, out, decode):
        import can
        try:
            bus = can.Bus(channel=channel, interface="socketcan")
        except Exception as e:                       # no bus here (sim, a dev box)
            print(f"[imu_latency] no {channel} ({e}): skipping its pipeline timing")
            return
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < seconds:   # recv only: never sends
                m = bus.recv(timeout=0.2)
                r = decode(m) if m is not None else None
                if r is not None:
                    out.append((time.monotonic(),) + r)
        finally:
            bus.shutdown()

    threads = [threading.Thread(target=grab, args=(ipc.TOPIC_IMU, imu)),
               threading.Thread(target=grab, args=(ipc.TOPIC_MOTOR_STATES, states))]
    if can_buses:
        try:
            import can  # noqa: F401
            import fleet_config as fc
        except ImportError:
            can_buses = False
    if can_buses:
        frames = {"od": [], "dm": []}
        dm_ids = {c.feedback_id for c in fc.DM_JOINTS}
        threads += [threading.Thread(target=grab_can, args=(fc.OD_CHANNEL, frames["od"], _decode_od)),
                    threading.Thread(target=grab_can, args=(fc.DM_CHANNEL, frames["dm"],
                                                           lambda m: _decode_dm(m, dm_ids)))]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return imu, states, frames


def pipeline_delays(t_can: np.ndarray, raw: np.ndarray, t_pub: np.ndarray,
                    pub: np.ndarray, scale: float):
    """How long a drive's new reading takes to appear in motor_states: (median, p95,
    max [ms], n) over the CAN frames whose value changed, or None if it didn't move.
    pub = sign * (raw - zero) * scale with sign and zero unknown: both found from the
    data (the offset as the most common pub - sign * scale * raw among near pairs)."""
    t_can, raw, t_pub, pub = map(np.asarray, (t_can, raw, t_pub, pub))
    new = np.r_[True, np.diff(raw) != 0]
    if new.sum() < 10 or len(t_pub) < 10:
        return None
    best = None
    for sign in (1.0, -1.0):
        a = sign * scale
        # Every published value against the frames of the 0.3 s before it.
        lo = np.searchsorted(t_can, t_pub - 0.3)
        hi = np.searchsorted(t_can, t_pub)
        diffs = np.concatenate([pub[i] - a * raw[lo[i]:hi[i]] for i in range(len(t_pub))
                                if hi[i] > lo[i]])
        if not len(diffs):
            continue
        vals, counts = np.unique(np.round(diffs, 5), return_counts=True)
        k = int(np.argmax(counts))
        if best is None or counts[k] > best[0]:
            best = (counts[k], a, vals[k])
    if best is None:
        return None
    _, a, b = best
    mapped = a * raw + b
    delays = []
    for k in np.nonzero(new)[0]:
        j = np.searchsorted(t_pub, t_can[k])
        hit = np.nonzero(np.abs(pub[j:j + 200] - mapped[k]) < 2e-5)[0]
        if len(hit):
            delays.append(t_pub[j + hit[0]] - t_can[k])
    if len(delays) < 10:
        return None
    d = 1000 * np.array(delays)
    return float(np.median(d)), float(np.percentile(d, 95)), float(d.max()), len(d)


def pipeline(frames: dict, states: list) -> Dict[str, tuple]:
    """pipeline_delays per joint from record()'s CAN frames: {joint: (median, p95,
    max, n)} for the joints that moved."""
    if not frames or not states:
        return {}
    import fleet_config as fc
    import real2sim
    t_pub = np.array([t for t, _ in states])
    pos = np.array([m.pos for _, m in states], dtype=float)
    out = {}
    for key, cfgs, ident in (("od", fc.OD_JOINTS, "node_id"), ("dm", fc.DM_JOINTS, "feedback_id")):
        rows = np.array(frames.get(key) or [], dtype=float).reshape(-1, 4)
        for c in cfgs:
            sel = rows[rows[:, 1] == getattr(c, ident)]
            if len(sel) < 10:
                continue
            scale = 2 * np.pi / real2sim.gear_ratio(c.name) if key == "od" else 1.0
            r = pipeline_delays(sel[:, 0], sel[:, 2], t_pub,
                                pos[:, ipc.JOINT_INDEX[c.name]], scale)
            if r is not None:
                out[c.name] = r
    return out


def band(x: np.ndarray, dt: float, lo_s: float = 1.0, hi_s: float = 0.02) -> np.ndarray:
    """x minus its centred lo_s moving average (drift), smoothed over hi_s (noise)."""
    def mavg(v, n):
        n = max(1, int(round(n)))
        k = np.ones(n) / n
        return np.convolve(np.pad(v, (n // 2, n - 1 - n // 2), mode="edge"), k, mode="valid")
    return mavg(x - mavg(x, lo_s / dt), hi_s / dt)


def best_lag(a: np.ndarray, b: np.ndarray, dt: float,
             max_lag_s: float = MAX_LAG_S) -> Tuple[float, float]:
    """(lag [s], correlation) maximising |corr(a(t), b(t + lag))|: lag > 0 means b
    happens later than a. Sub-sample by a parabola through the peak."""
    a = (a - a.mean()) / (a.std() + 1e-12)
    b = (b - b.mean()) / (b.std() + 1e-12)
    n, m = len(a), int(round(max_lag_s / dt))
    lags = np.arange(-m, m + 1)
    c = np.array([np.dot(a[max(0, -k):n - max(0, k)], b[max(0, k):n - max(0, -k)])
                  / (n - abs(k)) for k in lags])
    i = int(np.argmax(np.abs(c)))
    off = 0.0
    if 0 < i < len(c) - 1:
        y0, y1, y2 = np.abs(c[i - 1:i + 2])
        den = y0 - 2 * y1 + y2
        off = 0.5 * (y0 - y2) / den if den != 0 else 0.0
    return float((lags[i] + off) * dt), float(c[i])


def quat_rates(t: np.ndarray, q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Body-frame angular velocity between consecutive orientations (w, x, y, z) and
    the midpoint times: w = 2 vec(conj(q_k) q_k+1) / dt."""
    a, b = q[:-1], q[1:]
    w = a[:, 0:1] * b[:, 1:] - b[:, 0:1] * a[:, 1:] - np.cross(a[:, 1:], b[:, 1:])
    s = np.sign(a[:, 0] * b[:, 0] + np.sum(a[:, 1:] * b[:, 1:], axis=1))[:, None]
    dt = np.diff(t)[:, None]
    return 0.5 * (t[1:] + t[:-1]), 2.0 * s * w / dt


def analyse(imu: list, states: list) -> Dict[str, float]:
    """The numbers (see the module doc) from record()'s output."""
    ti = np.array([t for t, _ in imu])
    ts = np.array([t for t, _ in states])
    gyro = np.array([m.gyro for _, m in imu], dtype=float)
    quat = np.array([m.quat for _, m in imu], dtype=float)
    pos = np.array([m.pos for _, m in states], dtype=float)
    vel = np.array([m.vel for _, m in states], dtype=float)
    idx = {side: [ipc.JOINT_INDEX[f"{j}_{side}"] for j in PITCH_CHAIN]
           for side in ("left", "right")}
    chain = 0.5 * (pos[:, idx["left"]].sum(1) + pos[:, idx["right"]].sum(1))
    chain_rate = 0.5 * (vel[:, idx["left"]].sum(1) + vel[:, idx["right"]].sum(1))
    out = {"imu_hz": (len(ti) - 1) / (ti[-1] - ti[0]),
           "imu_max_gap_ms": 1000 * float(np.diff(ti).max()),
           "states_hz": (len(ts) - 1) / (ts[-1] - ts[0])}

    g = np.array([projected_gravity_from_quat(q) for q in quat])
    pitch = np.arcsin(np.clip(g[:, 0], -1.0, 1.0))
    out["imu_pitch_deg"] = float(np.degrees(pitch.mean()))
    out["chain_deg"] = float(np.degrees(chain.mean()))
    for side in ("left", "right"):
        out[f"chain_{side}_deg"] = float(np.degrees(pos[:, idx[side]].sum(1).mean()))
    out["pitch_mismatch_deg"] = out["imu_pitch_deg"] + out["chain_deg"]

    t0, t1 = max(ti[0], ts[0]) + 0.2, min(ti[-1], ts[-1]) - 0.2
    grid = np.arange(t0, t1, GRID_DT)
    gy = band(np.interp(grid, ti, gyro[:, 1]), GRID_DT)
    cr = band(np.interp(grid, ts, chain_rate), GRID_DT)
    lag, corr = best_lag(-cr, gy, GRID_DT)
    out.update(imu_lag_ms=1000 * lag, imu_lag_corr=corr,
               rocking_deg_s=float(np.degrees(np.std(gy))))
    # Per pitch joint: its share of the body's pitch rate and its lag behind the gyro.
    for side in ("left", "right"):
        for name, i in zip(PITCH_CHAIN, idx[side]):
            v = band(np.interp(grid, ts, vel[:, i]), GRID_DT)
            lag_j, corr_j = best_lag(-v, gy, GRID_DT)
            j = f"{name}_{side}"
            out[f"j_{j}_lag_ms"] = 1000 * lag_j
            out[f"j_{j}_corr"] = corr_j
            out[f"j_{j}_share"] = float(np.std(v) / (np.std(gy) + 1e-12))
    # The pitch angles themselves (fused quaternion vs joints), as a second estimate.
    lag_q, corr_q = best_lag(band(np.interp(grid, ts, -chain), GRID_DT),
                             band(np.interp(grid, ti, pitch), GRID_DT), GRID_DT)
    out.update(quat_lag_ms=1000 * lag_q, quat_lag_corr=corr_q)

    tm, wq = quat_rates(ti, quat)
    for k, axis in enumerate("xyz"):
        a = band(np.interp(grid, tm, wq[:, k]), GRID_DT)
        b = band(np.interp(grid, ti, gyro[:, k]), GRID_DT)
        lag_k, corr_k = best_lag(a, b, GRID_DT)
        out[f"gyro_{axis}_gain"] = float(np.dot(a, b) / (np.dot(a, a) + 1e-12))
        out[f"gyro_{axis}_corr"] = corr_k
        out[f"gyro_{axis}_lag_ms"] = 1000 * lag_k
    return out


def report(r: Dict[str, float]) -> str:
    lines = [
        f"streams: imu {r['imu_hz']:.1f} Hz (largest gap {r['imu_max_gap_ms']:.0f} ms), "
        f"motor_states {r['states_hz']:.1f} Hz",
        f"rocking: gyro y {r['rocking_deg_s']:.1f} deg/s rms"
        + ("   <-- too little motion: rock it more" if r["rocking_deg_s"] < 2.0 else ""),
        f"IMU LATE BY {r['imu_lag_ms']:+.1f} ms vs the joint states (gyro y vs minus the "
        f"legs' pitch-chain rate: corr {r['imu_lag_corr']:+.2f}, a good fit is > +0.8). In "
        f"sim (sim_service, no IMU delay) this reads +8..+10 ms: compare with that",
        f"   fused pitch vs the legs' joint angles: {r['quat_lag_ms']:+.1f} ms "
        f"(corr {r['quat_lag_corr']:+.2f})",
        "gyro vs the fused orientation's rate (gain should be ~1, corr ~1, lag ~0):",
    ]
    for a in "xyz":
        lines.append(f"   {a}: gain {r[f'gyro_{a}_gain']:+.2f}, corr {r[f'gyro_{a}_corr']:+.2f}, "
                     f"lag {r[f'gyro_{a}_lag_ms']:+.1f} ms")
    lines.append("per pitch joint (share of the body's pitch rate; IMU late by, corr):")
    for side in ("left", "right"):
        lines.append("   " + "   ".join(
            f"{n}_{side} {r[f'j_{n}_{side}_share']:.2f}, {r[f'j_{n}_{side}_lag_ms']:+.0f} ms, "
            f"{r[f'j_{n}_{side}_corr']:+.2f}" for n in PITCH_CHAIN))
    shares = [sum(r[f"j_{n}_{side}_share"] for n in PITCH_CHAIN) for side in ("left", "right")]
    lines.append(f"   the legs' joints carry {shares[0]:.2f} / {shares[1]:.2f} of the body's pitch "
                 f"motion (sim: ~0.56, the rest its soft foot contact); far less: the feet "
                 f"rock on the floor, and the lag above isn't a sensing delay")
    pipe = r.get("pipeline") or {}
    if pipe:
        lines.append("motor_service pipeline: CAN frame -> motor_states (median / p95 / max ms, "
                     "frames):")
        for j, (med, p95, mx, n) in sorted(pipe.items()):
            lines.append(f"   {j:16s} {med:5.1f} / {p95:5.1f} / {mx:5.1f}   ({n})")
    elif "pipeline" in r:
        lines.append("motor_service pipeline: no joint moved enough to time it")
    lines += [
        f"pitch: IMU {r['imu_pitch_deg']:+.2f} deg (nose down +), legs' pitch-chain sum "
        f"{r['chain_deg']:+.2f} deg (left {r['chain_left_deg']:+.2f}, right "
        f"{r['chain_right_deg']:+.2f})",
        f"   IMU pitch + chain sum = {r['pitch_mismatch_deg']:+.2f} deg: 0 with both soles "
        f"flat on a level floor; otherwise a pitch-joint zero error or an IMU pitch error",
    ]
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--save", default=None, metavar="FILE.npz",
                    help="keep the raw recording (imu, motor_states, CAN frames)")
    ap.add_argument("--no-can", action="store_true",
                    help="don't read the CAN buses (no pipeline timing)")
    args = ap.parse_args(argv)
    print(f"[imu_latency] listening {args.seconds:.0f} s (sends nothing): rock the robot "
          "fore and aft by the body, feet flat ...")
    imu, states, frames = record(args.seconds, can_buses=not args.no_can)
    if len(imu) < 50 or len(states) < 50:
        raise SystemExit(f"too few messages (imu {len(imu)}, motor_states {len(states)}): "
                         "are imu_service and motor_service running?")
    if args.save:
        np.savez_compressed(
            args.save, imu_t=np.array([t for t, _ in imu]),
            gyro=np.array([m.gyro for _, m in imu]), accel=np.array([m.accel for _, m in imu]),
            quat=np.array([m.quat for _, m in imu]), st_t=np.array([t for t, _ in states]),
            pos=np.array([m.pos for _, m in states]), vel=np.array([m.vel for _, m in states]),
            torque=np.array([m.torque for _, m in states]), wire_joints=np.array(ipc.JOINT_ORDER),
            **{f"can_{k}": np.array(v, dtype=float).reshape(-1, 4) for k, v in frames.items()})
        print(f"[imu_latency] raw recording -> {args.save}")
    r = analyse(imu, states)
    if frames:
        r["pipeline"] = pipeline(frames, states)
    print(report(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
