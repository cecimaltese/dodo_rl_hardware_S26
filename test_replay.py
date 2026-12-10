"""tools/replay.py on a synthetic recording written by run_policy's own Recorder: the
targets mapped to the wire order, the summary, the robot stood on the floor, the
playback clock and keys, and the viewer loop (a fake viewer) drawing the ghost."""
import contextlib
import sys
import types
from unittest import mock
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))

import dodo_ipc as ipc  # noqa: E402
import replay  # noqa: E402
from run_policy import Recorder  # noqa: E402
from visualize_hardware import HIDDEN_GROUP, build_view_model  # noqa: E402

N, DT = 200, 0.02                       # 4 s at 50 Hz
POLICY = ["hip_right", "upper_leg_right", "lower_leg_right", "foot_right",
          "hip_left", "upper_leg_left", "lower_leg_left", "foot_left"]
DEFAULT = np.array([-0.1, 0.825, -1.35, 0.525, 0.1, 0.825, -1.35, 0.525])
SCALE = np.array([0.099, 0.099, 0.054, 0.061, 0.099, 0.099, 0.054, 0.061])


def _record(path, fast_joint: str = "lower_leg_right", fast_vel: float = 6.0) -> Path:
    """A 4 s run through Recorder.add/save: stand 1 s, then wz 0.15 for 2 s, then
    stand; the legs swing a little; `fast_joint` reaches `fast_vel` at step 120."""
    contract = types.SimpleNamespace(joint_order=tuple(POLICY), default_pos=tuple(DEFAULT),
                                     action_scale=tuple(SCALE),
                                     obs_terms=(("joint_pos", 8),))
    env = types.SimpleNamespace(control_dt=DT, command=(0.0, 0.0, 0.0), _states_t=0.0,
                                _imu_t=0.0)
    rec = Recorder(env, contract)
    wire_default = DEFAULT[[POLICY.index(j) for j in ipc.JOINT_ORDER]]
    for k in range(N):
        env.command = (0.0, 0.0, 0.15) if 50 <= k < 150 else (0.0, 0.0, 0.0)
        swing = 0.1 * np.sin(2 * np.pi * k * DT)
        vel = np.zeros(8)
        if k == 120:
            vel[ipc.JOINT_ORDER.index(fast_joint)] = fast_vel
        roll = 0.05 * np.sin(2 * np.pi * k * DT)          # rocking right-side-down
        quat = (np.cos(roll / 2), np.sin(roll / 2), 0.0, 0.0)
        env._states = types.SimpleNamespace(pos=wire_default + swing, vel=vel,
                                            torque=np.full(8, 0.5))
        env._imu = types.SimpleNamespace(gyro=(0, 0, 0), accel=(0, 0, 9.81), quat=quat)
        action = np.linspace(-1, 1, 8) * (k / N)
        with mock.patch("time.monotonic", return_value=1000.0 + k * DT):  # its clock
            rec.add(np.zeros(35), action, False)
    rec.save(str(path))
    return path


@pytest.fixture(scope="module")
def rec_path(tmp_path_factory):
    return _record(tmp_path_factory.mktemp("rec") / "run.npz")


@pytest.fixture(scope="module")
def model():
    return build_view_model(floor=True)


def test_targets_are_mapped_from_the_policy_order_to_the_wire_order(rec_path):
    rec = replay.load_recording(str(rec_path))
    d = np.load(rec_path)
    assert rec.joints == list(ipc.JOINT_ORDER) and rec.n == N
    for k, j in enumerate(rec.joints):
        p = POLICY.index(j)
        np.testing.assert_allclose(rec.target[:, k], DEFAULT[p] + SCALE[p] * d["action"][:, p],
                                   atol=1e-6)
    np.testing.assert_allclose(rec.pos, d["pos"], atol=0)


def test_summary_lists_the_command_segments_and_the_peaks(rec_path):
    text = "\n".join(replay.summary(replay.load_recording(str(rec_path))))
    assert "0.00 -   0.98 s  (+0.00, +0.00, +0.00)" in text
    assert "1.00 -   2.98 s  (+0.00, +0.00, +0.15)" in text
    assert "3.00 -   3.98 s  (+0.00, +0.00, +0.00)" in text
    assert "lower_leg_right  |vel| 6.00 rad/s at   2.40 s" in text
    assert "e-stop at |vel| > 5.4" in text


def test_view_model_floor_keeps_the_meshes_visible():
    """The boxes hide, the meshes and the floor don't (an enum compare once hid all)."""
    for floor in (False, True):
        m = build_view_model(floor=floor)
        types_ = [int(t) for t in m.geom_type]
        groups = [int(g) for g in m.geom_group]
        mesh = [g for t, g in zip(types_, groups) if t == mujoco.mjtGeom.mjGEOM_MESH]
        boxes = [g for t, g in zip(types_, groups) if t == mujoco.mjtGeom.mjGEOM_BOX]
        planes = [g for t, g in zip(types_, groups) if t == mujoco.mjtGeom.mjGEOM_PLANE]
        assert mesh and all(g < HIDDEN_GROUP for g in mesh)
        assert boxes and all(g == HIDDEN_GROUP for g in boxes)
        assert len(planes) == (1 if floor else 0) and all(g == 0 for g in planes)


def test_the_robot_stands_on_the_floor_and_the_ghost_shares_its_base(rec_path, model):
    rec = replay.load_recording(str(rec_path))
    poser = replay.Poser(model, rec, floor=True, keep_yaw=False)
    d, g = mujoco.MjData(model), mujoco.MjData(model)
    for i in (0, 77, 160):
        poser.pose(d, i)
        assert replay.lowest_point(model, d) == pytest.approx(0.0, abs=1e-9)
        assert d.qpos[2] > 0.2                       # standing, not lying
        poser.pose(g, i, "target", base_from=d)
        np.testing.assert_array_equal(g.qpos[:7], d.qpos[:7])
        np.testing.assert_allclose(g.qpos[poser.qadr], rec.target[i])
        np.testing.assert_allclose(d.qpos[poser.qadr], rec.pos[i])
    nose, right = rec.tilt_deg(12)                   # roll 0.05 sin(2 pi 0.24)
    assert right == pytest.approx(np.degrees(0.05 * np.sin(2 * np.pi * 0.24)), abs=0.01)
    assert nose == pytest.approx(0.0, abs=1e-6)


def test_player_clock_and_keys(rec_path):
    rec = replay.load_recording(str(rec_path))
    p = replay.Player(rec, 0, N - 1)
    assert p.step(100.0) == 0
    assert p.step(101.0) == 50                       # 1 s at real time
    p.step(101.0, [replay.KEY_SPACE])                # pause
    assert p.paused and p.step(105.0) == 50          # paused: the clock stands
    assert p.step(105.0, [replay.KEY_RIGHT]) == 51   # one step
    assert p.step(105.0, [replay.KEY_LEFT, replay.KEY_LEFT]) == 49
    p.step(105.0, [replay.KEY_SPACE, replay.KEY_UP])  # play at x2
    assert p.speed == 2 and p.step(105.5) == 99
    assert p.step(105.5, [replay.KEY_RIGHT]) == 149  # playing: +1 s
    assert p.step(110.0) == N - 1 and p.paused       # stops at the end
    assert p.step(110.0, [replay.KEY_SPACE]) == 0    # play again: from the start
    assert p.step(110.0, [replay.KEY_HOME]) == 0
    p.step(110.0, [replay.KEY_END])
    assert not p.ghost
    for _ in range(10):
        p.step(110.0, [replay.KEY_DOWN])
    assert p.speed == replay.SPEEDS[0]
    q = replay.Player(rec, 10, 60, loop=True)
    q.step(0.0)
    assert q.step(0.9) == 55 and q.step(1.1) == 10   # past the end: back to i0


def test_overlay_marks_soft_and_trip_speeds(rec_path):
    rec = replay.load_recording(str(rec_path))
    rec.vel[5, ipc.JOINT_ORDER.index("hip_left")] = 4.8
    labels, values = replay.overlay(rec, 5, 1.0, False, True, vel_lim=5.4)
    rows = dict(zip(labels.split("\n"), values.split("\n")))
    assert rows["hip_L"].endswith("!") and "E-STOP" not in rows["hip_L"]
    labels, values = replay.overlay(rec, 120, 0.5, True, False, vel_lim=5.4)
    rows = dict(zip(labels.split("\n"), values.split("\n")))
    assert rows["knee_R"].endswith("E-STOP")
    assert "PAUSED" in rows["time"] and "ghost off" in rows["time"]
    assert "wz +0.15" in rows["command"]


class FakeViewer:
    """launch_passive's handle, without a window: runs `frames` frames, pressing
    `keys` (frame -> key) through the key callback like the viewer's thread."""

    def __init__(self, model, data, key_callback, frames, keys):
        self.model, self.data, self.key_callback = model, data, key_callback
        self.cam, self.opt = mujoco.MjvCamera(), mujoco.MjvOption()
        self.user_scn = mujoco.MjvScene(model, 2000)
        self.frames, self.keys, self.frame, self.texts = frames, keys, 0, []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def lock(self):
        return contextlib.nullcontext()

    def is_running(self):
        if self.frame in self.keys:
            self.key_callback(self.keys[self.frame])
        self.frame += 1
        return self.frame <= self.frames

    def set_texts(self, texts):
        self.texts.append(texts)

    def sync(self):
        pass


def test_play_draws_the_ghost_legs_and_not_its_base(rec_path, model):
    rec = replay.load_recording(str(rec_path))
    poser = replay.Poser(model, rec, floor=True, keep_yaw=False)
    player = replay.Player(rec, 0, N - 1)
    viewers = []

    def launch(m, d, key_callback):
        viewers.append(FakeViewer(m, d, key_callback, frames=3, keys={2: replay.KEY_END}))
        return viewers[0]

    replay.play(model, rec, player, poser, launch, frame_s=0.0)
    v = viewers[0]
    assert v.cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING
    assert len(v.texts) == 3 and "ghost off" not in v.texts[1][3]
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    # The third frame's KEY_END turned the ghost off: the scene is empty, the text says so.
    assert v.user_scn.ngeom == 0 and "ghost off" in v.texts[2][3]
    # A frame's ghost, drawn again to look at it.
    player.ghost = True
    g = mujoco.MjData(model)
    poser.pose(v.data, 0)
    poser.pose(g, 0, "target", base_from=v.data)
    v.user_scn.ngeom = 0
    replay.add_ghost(model, g, v.opt, v.user_scn)
    geoms = [v.user_scn.geoms[k] for k in range(v.user_scn.ngeom)]
    legs = [x for x in geoms if model.geom_bodyid[x.objid] != base]
    on_base = [x for x in geoms if model.geom_bodyid[x.objid] == base]
    assert len(legs) >= 8 and on_base
    assert all(np.allclose(x.rgba, replay.GHOST_RGBA) for x in legs)
    assert all(x.rgba[3] == 0 for x in on_base)
