"""
test_sim_scene.py — `sim_service --scene`: dodo_assets' scene.xml (Shafeef's PD actuators)
as the virtual robot, and the PD stand through the same ZMQ path the real robot uses:
tools/dodo_startup.py, run as a subprocess, against the service in a thread.

The two rehearsals are the hardware plan (HANDOFF log 2026-11-05 (c)):
  * on the floor: straight legs -> ramp to `home` -> stand;
  * on the gantry: hang limp -> enable -> ramp to `home` in the air -> lower until the
    feet carry the weight -> release -> stand.

Every topic runs on a free port (isolated_ports), and the subprocesses inherit them: on
the default ports these tests would reach a motor_service running on the same machine,
and dodo_startup would enable and move the REAL robot.
"""
from __future__ import annotations

import importlib.util
import math
import socket
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import mujoco
import numpy as np
import pytest

import assets
import dodo_ipc as ipc
import real2sim
from rl_env import projected_gravity_from_quat
from sim_service import (GANTRY_CLEARANCE_M, GANTRY_ROPE_M, GROUPS, SCENE_DT,
                         SimService, build_scene_model)

STARTUP = Path(__file__).resolve().parent / "tools" / "dodo_startup.py"
STAND_Z = 0.358         # pd_stand.py's settled base height in `stand` (0.3582 m)
MAX_TILT_DEG = 8.0      # pd_stand.py: 2.3 deg in `stand`

_spec = importlib.util.spec_from_file_location("dodo_startup", STARTUP)
dodo_startup = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dodo_startup)


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(autouse=True)
def isolated_ports(monkeypatch):
    """Every topic on a free port, for the services built here and (through the
    environment) the dodo_startup / pd_push_test subprocesses."""
    for topic in ipc.DEFAULT_PORTS:
        monkeypatch.setenv(f"DODO_ZMQ_PORT_{topic.upper()}", str(_free_port()))
    yield


@contextmanager
def service(**kwargs):
    """SimService.from_scene running in a thread, stopped (sockets closed) after."""
    svc = SimService.from_scene(**kwargs)
    th = threading.Thread(target=svc.run, kwargs={"max_wall_s": 60.0}, daemon=True)
    th.start()
    time.sleep(0.3)                      # let physics + publishers spin up
    try:
        yield svc
    finally:
        svc._running = False
        th.join(timeout=3.0)


def startup(*args) -> subprocess.Popen:
    """tools/dodo_startup.py, non-interactive, holding until --hold-secs runs out and
    then disabling without the park ramp (the tests read the stand before that)."""
    return subprocess.Popen([sys.executable, str(STARTUP), "--yes", "--no-park", *args],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def finish(p: subprocess.Popen, timeout_s: float = 30.0) -> str:
    out, _ = p.communicate(timeout=timeout_s)
    assert p.returncode == 0, out
    return out


class TestSceneModel:
    def test_gains_and_step_are_shafeefs_unless_overridden(self):
        m = build_scene_model()
        assert m.opt.timestep == SCENE_DT
        kp = {m.actuator(a).name: m.actuator_gainprm[a, 0] for a in range(m.nu)}
        kd = {m.actuator(a).name: -m.actuator_biasprm[a, 2] for a in range(m.nu)}
        assert kp["upper_leg_left"] == 150 and kp["foot_right"] == 50
        assert kd["hip_right"] == pytest.approx(1.5) and kd["lower_leg_left"] == 0.8

        m = build_scene_model(kp=(10, 20, 30, 40), kd=(1, 2, 3, 4))
        for a in range(m.nu):
            g = GROUPS.index(m.actuator(a).name.rsplit("_", 1)[0])
            assert m.actuator_gainprm[a, 0] == (10, 20, 30, 40)[g]
            assert m.actuator_biasprm[a, 1] == -(10, 20, 30, 40)[g]
            assert m.actuator_biasprm[a, 2] == -(1, 2, 3, 4)[g]

    def test_gain_scale_like_motor_service(self):
        svc = SimService.from_scene()
        try:
            kp0, kd0 = svc._kp0.copy(), svc._kd0.copy()
            assert svc._ctl_gains({"scale": 0.25}) == {"gain_scale": 0.25}
            m = svc.model
            assert m.actuator_gainprm[:, 0] == pytest.approx(kp0 * 0.25)
            assert -m.actuator_biasprm[:, 1] == pytest.approx(kp0 * 0.25)
            assert -m.actuator_biasprm[:, 2] == pytest.approx(kd0 * 0.5)
            with pytest.raises(RuntimeError):
                svc._ctl_gains({"scale": 1.5})
        finally:
            svc.close()

    def test_gantry_adds_four_ropes(self):
        m = build_scene_model(gantry=True)
        ropes = [m.tendon(t).name for t in range(m.ntendon)]
        assert len(ropes) == 4 and all(r.startswith("gantry_rope") for r in ropes)
        assert (m.tendon_range[:, 1] == GANTRY_ROPE_M).all()

    def test_commands_are_clamped_inside_the_measured_stops(self):
        svc = SimService.from_scene()
        try:
            for i, j in enumerate(ipc.JOINT_ORDER):
                lo, hi = real2sim.command_band(j)
                assert (svc._clamp_lo[i], svc._clamp_hi[i]) == (lo, hi)
                s_lo, s_hi = real2sim.stops()[j]
                assert s_lo < lo < hi < s_hi
            home = assets.scene_pose("home")
            for i, j in enumerate(ipc.JOINT_ORDER):
                assert svc._clamp_lo[i] < home[j] < svc._clamp_hi[i], j
        finally:
            svc.close()


class TestSceneImu:
    """The scene's IMU sensors read in the CHIP frame, like the real chip; what the
    service publishes must be the BODY frame, via imu_protocol's AXIS_REMAP."""

    def test_published_imu_is_the_body_frame(self):
        svc = SimService.from_scene()
        try:
            m, d = svc.model, svc.data
            rng = np.random.default_rng(3)
            for _ in range(5):
                q = rng.normal(size=4)
                d.qpos[3:7] = q / np.linalg.norm(q)
                d.qvel[0:3] = rng.normal(size=3)
                d.qvel[3:6] = rng.normal(size=3)        # free joint: body-frame omega
                mujoco.mj_forward(m, d)
                msg = svc._imu_msg()
                R = d.xmat[m.body("body").id].reshape(3, 3)
                # 1e-6, not float noise: the record keeps the rotation to 9 decimals.
                # A frame mistake shows up at order 1.
                assert np.array(msg.gyro) == pytest.approx(d.qvel[3:6], abs=1e-6)
                assert projected_gravity_from_quat(msg.quat) == pytest.approx(
                    R.T @ [0, 0, -1], abs=1e-6)
                v = np.zeros(6)
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE,
                                         m.site("imu").id, v, 0)
                assert np.array(msg.lin_vel) == pytest.approx(R.T @ v[3:], abs=1e-6)
        finally:
            svc.close()

    def test_accelerometer_reads_up_when_standing(self):
        svc = SimService.from_scene()
        try:
            for _ in range(2000):                       # 10 s, PD holding `home`: it
                svc._physics_tick()                     # settles slowly (still by ~8 s)
            assert np.abs(svc.data.qvel).max() < 1e-3   # still, so accel = -gravity
            msg = svc._imu_msg()
            a = np.array(msg.accel)
            assert np.linalg.norm(a) == pytest.approx(9.81, rel=0.02)
            g = projected_gravity_from_quat(msg.quat)
            assert math.degrees(math.acos(np.clip(-g @ a / np.linalg.norm(a), -1, 1))) < 0.5
        finally:
            svc.close()


class TestPdStand:
    def test_on_the_floor_through_dodo_startup(self):
        """Standing on the floor -> dodo_startup ramps to `stand` and holds. (Since the
        measured COM, 2026-12-04, `straight` and `home` tip over backwards on the floor.)"""
        with service(start="stand") as svc:
            out = finish(startup("--pose", "stand", "--ramp", "1.5", "--hold-secs", "2"))
            t = svc.track
        assert "ramp to 'stand'" in out
        assert t["base_z"] == pytest.approx(STAND_Z, abs=0.01), t
        assert t["max_tilt_deg"] < MAX_TILT_DEG, t
        assert t["max_target_err_rad"] < 0.1, t

    def test_gantry_bring_up(self):
        """The hardware procedure: hang limp, enable + ramp in the air, lower until the
        feet carry the robot, release, stand."""
        with service(start="straight", gantry=True, auto_enable=False) as svc:
            ctl = ipc.CtlClient()
            try:
                st = ctl.request("status")["sim"]
                hang = st["base_z"]
                assert hang == pytest.approx(0.4368 + GANTRY_CLEARANCE_M, abs=0.005)
                assert st["gantry"]["taut"] == 4 and not st["gantry"]["released"]

                p = startup("--pose", "stand", "--ramp", "1.5", "--hold-secs", "7")
                time.sleep(2.5)                         # ramped to `stand`, in the air
                st = ctl.request("status")["sim"]
                assert st["base_z"] == pytest.approx(hang, abs=0.005)   # still hanging
                for _ in range(6):                      # pay out 12 cm of rope
                    ctl.request("gantry", lower=0.02)
                    time.sleep(0.25)
                assert ctl.request("gantry")["taut"] == 0       # feet carry it now
                assert ctl.request("gantry", release=True)["released"]
                time.sleep(1.5)
                finish(p)
            finally:
                ctl.close()
            t = svc.track
        assert t["base_z"] == pytest.approx(STAND_Z, abs=0.01), t
        assert t["max_tilt_deg"] < MAX_TILT_DEG, t

    def test_the_hip_step_test_on_the_hanging_robot(self, tmp_path):
        """--hip-steps (HANDOFF log 2026-12-09 (g)): hanging, each hip joint steps out
        and back twice, the rest held; every motor_states message is recorded with the
        commands. The sim's ideal PD is the reference a robot run is compared with: each
        step is reached and held, nothing else moves much."""
        out_file = tmp_path / "steps.npz"
        with service(start="straight", gantry=True, auto_enable=False):
            out = finish(startup("--pose", "stand", "--ramp", "1.0", "--hip-steps", "0.03",
                                 "--hip-steps-out", str(out_file)), timeout_s=40.0)
        assert "[steps] hip_left +0.030 rad and back" in out
        assert "[steps] hip_right -0.030 rad and back" in out
        d = np.load(out_file)
        wire = [str(j) for j in d["wire_joints"]]
        st_t, pos = d["st_t"], d["pos"]
        assert len(st_t) > 150 * (d["plan_t_off"][-1] + dodo_startup.HIP_STEP_OFF_S)
        assert len(d["plan_joint"]) == 4 * dodo_startup.HIP_STEP_REPEATS
        for t_on, t_off, j, off in zip(d["plan_t_on"], d["plan_t_off"], d["plan_joint"],
                                       d["plan_offset"]):
            i = wire.index(str(j))
            before = pos[np.argmin(np.abs(st_t - (t_on - 0.05))), i]
            held = pos[np.argmin(np.abs(st_t - (t_off - 0.05))), i]
            back = pos[np.argmin(np.abs(st_t - (t_off + dodo_startup.HIP_STEP_OFF_S - 0.05))), i]
            assert held - before == pytest.approx(off, abs=0.006), (j, t_on)
            assert back - before == pytest.approx(0.0, abs=0.006), (j, t_off)

    def test_pose_adjustments_reach_the_service(self):
        """--legs-back / --squat / --stance on the command line: in the air, the service
        holds adjust_pose(home). In the air: it checks the flags, not a stand."""
        with service(start="straight", gantry=True, auto_enable=False):
            ctl = ipc.CtlClient()
            try:
                p = startup("--pose", "home", "--legs-back", "0.1", "--squat", "0.05",
                            "--stance", "0.03", "--ramp", "1.0", "--hold-secs", "4")
                time.sleep(3.0)                         # ramped, holding in the air
                joints = ctl.request("status")["joints"]
                out = finish(p)
            finally:
                ctl.close()
        want = dodo_startup.adjust_pose(assets.scene_pose("home"), 0.1, 0.05, 0.03)
        for j in ipc.JOINT_ORDER:
            assert joints[j]["target_rad"] == pytest.approx(want[j], abs=1e-3), j
        assert "ramp to 'home, legs-back +0.100, squat +0.050, stance +0.030'" in out

    def test_pose_outside_the_band_is_refused_before_anything_moves(self):
        with service(start="straight", gantry=True, auto_enable=False):
            ctl = ipc.CtlClient()
            try:
                p = startup("--pose", "home", "--legs-back", "2.0")
                out, _ = p.communicate(timeout=30)
                enabled = ctl.request("status")["enabled"]
            finally:
                ctl.close()
        assert p.returncode != 0, out
        assert "leaves the command band" in out and "upper_leg_left: +2.450" in out, out
        assert not enabled


def test_pd_push_test_against_the_sim():
    """tools/pd_push_test.py through the real stack: the knee held in the air, pushed
    by a slowly varying external torque. The sim's PD has no velocity cap, so the
    stiffness must match kp and there is no plateau."""
    import threading as th
    push_tool = Path(__file__).resolve().parent / "tools" / "pd_push_test.py"
    with service(start="straight", gantry=True) as svc:
        dof = svc.model.jnt_dofadr[svc.model.joint("lower_leg_left").id]
        stop = th.Event()

        def push():
            t0 = time.monotonic()
            while not stop.is_set():
                t = time.monotonic() - t0
                svc.data.qfrc_applied[dof] = 1.5 * math.sin(0.6 * t) ** 2   # slow, <= 1.5 Nm
                time.sleep(0.005)
        pusher = th.Thread(target=push, daemon=True)
        pusher.start()
        try:
            out = subprocess.run([sys.executable, str(push_tool), "--joint",
                                  "lower_leg_left", "--secs", "5"],
                                 capture_output=True, text=True, timeout=30).stdout
        finally:
            stop.set()
            pusher.join(timeout=1.0)
    assert "stiffness matches kp" in out, out
    assert "no plateau" in out, out
