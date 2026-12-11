"""Prepare the calibrated motor service's one-way handoff to dodo_policy."""

from __future__ import annotations

from contextlib import nullcontext
import errno
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time

import assets
import dodo_ipc as ipc
import imu_protocol

DEFAULT_BINARY = Path(__file__).resolve().parent / "native" / "build" / "dodo_policy"


def motor_owner(bustype):
    """Keep the CLI motor-service lease across exec into the native runner."""
    if bustype != "socketcan" or sys.platform != "linux":
        return nullcontext()
    owner = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        # Abstract Linux socket: the kernel releases the name when its last fd closes.
        owner.bind("\0dodo-motor-service")
    except OSError as exc:
        owner.close()
        if exc.errno != errno.EADDRINUSE:
            raise
        raise RuntimeError("another Dodo motor service or native policy owns the motors") from exc
    return owner


class NativeHandoff:
    def __init__(self, binary, policy, args, pose):
        binary = shutil.which(os.fspath(binary))
        if binary is None:
            raise RuntimeError("build dodo_policy first (see native/README.md)")
        forbidden = {"--check", "--config-fd", "--policy", "--replay"}
        if forbidden.intersection(args):
            raise ValueError(f"{sorted(forbidden)} are reserved for the native binary")
        self.argv = [str(Path(binary).resolve()), "--policy", policy, *args]
        self.pose = assets.scene_pose(pose) if pose else None
        self.config = None
        self._check()

    def _check(self):
        check = subprocess.run([*self.argv, "--check"],
                               capture_output=True, text=True, timeout=30)
        if check.returncode:
            raise RuntimeError(check.stderr.strip() or "native policy check failed")

    @staticmethod
    def _descriptor(config):
        # Keep the calibrated session private and in memory.
        fd = os.memfd_create("dodo-native-config", os.MFD_CLOEXEC)
        try:
            with os.fdopen(os.dup(fd), "w") as config_file:
                json.dump(config, config_file, allow_nan=False)
            os.lseek(fd, 0, os.SEEK_SET)
            return fd
        except BaseException:
            os.close(fd)
            raise

    def prepare(self, service):
        # Imported here to avoid a cycle when motor_service starts as a CLI module.
        import motor_service as motor

        if service._enabled or service._estopped or service._damping or service._homing_active():
            raise RuntimeError("native_start requires a disabled, unlatched fleet after homing")
        if set(service.adapters) != set(ipc.JOINT_ORDER):
            raise RuntimeError("native_start requires the full eight-joint fleet")
        if service.move_duration != 0:
            raise RuntimeError("native_start requires motor_service --move-duration 0")
        problem = service._tx_queue_problem()
        if problem:
            raise RuntimeError(problem)
        if service._busy_drives():
            raise RuntimeError("ODrives are still calibrating")
        joints = {}
        for name, adapter in service.adapters.items():
            sampled_ns = time.monotonic_ns()
            state = adapter.read_state()
            cfg = adapter.joint.cfg
            if (not adapter.calibrated or adapter.idled or adapter.band is None
                    or adapter.stops is None):
                raise RuntimeError(f"{name}: native_start requires current calibration and stops")
            if adapter.is_odrive and (not state["has_feedback"] or state["fault"]
                                      or adapter.joint.axis_state != motor.AXIS_STATE_IDLE):
                raise RuntimeError(f"{name}: native_start requires fresh, fault-free idle feedback")
            if not adapter.is_odrive and cfg.motor_type != "4340P":
                raise RuntimeError(f"{name}: native SocketCAN supports the fleet's 4340P preset")
            joints[name] = dict(
                odrive=adapter.is_odrive,
                address=cfg.node_id if adapter.is_odrive else cfg.motor_id,
                feedback_id=0 if adapter.is_odrive else cfg.feedback_id,
                encoder_ns=sampled_ns - round(state["fb_age"] * 1e9) if adapter.is_odrive else 0,
                zero=adapter.cal.zero, scale=adapter.cal.sign * adapter.cal.scale,
                torque_scale=adapter.torque_scale, low=adapter.band[0], high=adapter.band[1],
                stop_low=adapter.stops[0], stop_high=adapter.stops[1],
                kp=adapter.kp * service.gain_scale, kd=adapter.kd * service.gain_scale**0.5,
                damping_kd=adapter.kd, torque_limit=adapter.torque_idle_limit,
                velocity_max=cfg.vel_limit if adapter.is_odrive else 0,
                current_max=cfg.current_limit if adapter.is_odrive else 0,
            )
        config = dict(
            version=1, dm_bus=service.dm_controller.bus.channel, od_bus=service.od_bus.channel,
            joints=joints, pose=[self.pose[j] for j in ipc.JOINT_ORDER] if self.pose else None,
            imu_rotation=imu_protocol.AXIS_REMAP,
            imu_rotation_conjugate=imu_protocol.board_quat_to_base((1, 0, 0, 0)),
            velocity_limit=motor.SAFETY_FACTOR * motor.JOINT_VEL_LIMIT_RAD,
            overtravel=motor.POS_OVERTRAVEL_MARGIN,
            feedback_fresh=motor.FEEDBACK_FRESH_S, feedback_watchdog=motor.FB_WATCHDOG_S,
            command_watchdog=motor.CMD_WATCHDOG_S, unpark=motor.UNPARK_DURATION_S,
            damping_time=motor.ESTOP_DAMP_S, damping_resend=motor.ESTOP_DAMP_GAINS_EVERY_S,
            damping_slow=motor.ESTOP_DAMP_SLOW_S, damping_runaway=motor.ESTOP_RUNAWAY_FACTOR,
            min_queue=motor.MIN_TX_QUEUE,
            gyro_range_v1=imu_protocol.GYRO_RANGE_DPS, accel_range_v1=imu_protocol.ACCEL_RANGE_G,
            gyro_range_v2=imu_protocol.V2_GYRO_RANGE_DPS, accel_range_v2=imu_protocol.V2_ACCEL_RANGE_G,
        )
        self.config = config

    def exec(self, owner):
        fd = self._descriptor(self.config)
        try:
            owner.set_inheritable(True)
            os.set_inheritable(fd, True)
            os.execv(self.argv[0], [*self.argv, "--config-fd", str(fd)])
        finally:
            os.close(fd)
