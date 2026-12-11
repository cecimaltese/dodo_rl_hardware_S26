#!/usr/bin/env python3
"""Inspect or calibrate one ODrive Micro over direct USB using its existing setup."""

import argparse
import math
import sys
import time

import odrive
from odrive.enums import AxisState, EncoderId, ProcedureResult
from odrive.libodrive import DeviceType
from odrive.utils import dump_errors

STAGES = {
    "full": AxisState.FULL_CALIBRATION_SEQUENCE,
    "motor": AxisState.MOTOR_CALIBRATION,
    "encoder": AxisState.ENCODER_OFFSET_CALIBRATION,
}


def enum_name(enum, value):
    try:
        return enum(value).name
    except ValueError:
        return str(value)


def status(drive):
    axis = drive.axis0
    motor = axis.config.motor
    print(f"Axis {enum_name(AxisState, axis.current_state)}, "
          f"last result {enum_name(ProcedureResult, axis.procedure_result)}, "
          f"DC bus {drive.vbus_voltage:.2f} V")
    commutation = enum_name(EncoderId, axis.config.commutation_encoder)
    load = enum_name(EncoderId, axis.config.load_encoder)
    print(f"Commutation encoder {commutation}, load encoder {load}, pole pairs {motor.pole_pairs}")
    dump_errors(drive)


def watch_encoder(drive, seconds):
    axis = drive.axis0
    encoder = drive.inc_encoder0
    if axis.config.commutation_encoder != EncoderId.INC_ENCODER0 or not encoder.config.enabled:
        raise RuntimeError("The commutation encoder must be the enabled INC_ENCODER0.")
    if axis.current_state != AxisState.IDLE:
        raise RuntimeError("The axis must be IDLE before watching the encoder.")
    print("Gently rotate the unloaded motor shaft by hand. Ctrl+C ends the read-only watch.", flush=True)
    start = time.monotonic()
    initial = encoder.raw
    while time.monotonic() - start < seconds:
        if axis.current_state != AxisState.IDLE:
            raise RuntimeError("The axis is no longer IDLE. Stop turning the shaft.")
        raw = encoder.raw
        delta = (raw - initial + (1 << 31)) % (1 << 32) - (1 << 31)
        print(f"{time.monotonic() - start:6.2f}s  raw {raw:12d}  delta {delta:+d} counts", flush=True)
        time.sleep(0.25)


def calibrate(drive, stage, timeout, clear_errors):
    axis = drive.axis0
    if axis.current_state != AxisState.IDLE:
        raise RuntimeError("The axis must be IDLE before starting calibration.")
    if clear_errors:
        drive.clear_errors()
    if axis.active_errors:
        raise RuntimeError("The drive has active errors. Check the report before retrying.")

    previous_result = axis.procedure_result
    previous = None
    started = False
    start = time.monotonic()
    try:
        print(f"Requesting {stage.name}. The shaft can move.", flush=True)
        axis.requested_state = stage
        while time.monotonic() - start < timeout:
            state, result = axis.current_state, axis.procedure_result
            if (state, result) != previous:
                print(f"{time.monotonic() - start:6.2f}s  "
                      f"{enum_name(AxisState, state):28s} {enum_name(ProcedureResult, result)}",
                      flush=True)
                previous = state, result
            started |= state != AxisState.IDLE or result == ProcedureResult.BUSY
            if state == AxisState.IDLE and result != ProcedureResult.BUSY:
                if started or result != previous_result:
                    if result == ProcedureResult.SUCCESS and not axis.active_errors:
                        print("Calibration succeeded. Axis is IDLE.")
                        return
                    raise RuntimeError(f"Calibration failed: {enum_name(ProcedureResult, result)}.")
            if not started and time.monotonic() - start >= 2.0:
                raise RuntimeError("The drive did not acknowledge a new calibration.")
            time.sleep(0.05)
        raise TimeoutError(f"Calibration exceeded {timeout:g}s.")
    except (Exception, KeyboardInterrupt):
        try:
            if axis.current_state != AxisState.IDLE or axis.procedure_result == ProcedureResult.BUSY:
                axis.requested_state = AxisState.IDLE
        except Exception as exc:
            print(f"Could not request IDLE over USB: {exc}", file=sys.stderr)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("status", "watch", *STAGES), nargs="?", default="status")
    parser.add_argument("--serial", help="hex serial number of the USB-connected ODrive")
    parser.add_argument("--timeout", type=float, default=30, help="calibration timeout or watch duration in seconds")
    parser.add_argument("--clear-errors", action="store_true", help="clear logged faults before calibration")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be positive and finite")
    if args.mode not in STAGES and args.clear_errors:
        parser.error("--clear-errors requires a calibration mode")
    if args.mode != "status" and not args.serial:
        parser.error("pass --serial for calibration (run status first to identify the drive)")

    try:
        drive = odrive.find_sync(serial_number=args.serial, interfaces=["usb"],
                                 device_type=DeviceType.RUNTIME, timeout=5)
    except TimeoutError:
        print("No matching ODrive over USB. Disconnect it from the browser GUI and check the cable and serial.",
              file=sys.stderr)
        return 1
    except Exception as exc:
        print(f"USB connection failed: {exc}", file=sys.stderr)
        return 1

    try:
        print(f"ODrive {drive.serial_number:012X} over USB, "
              f"firmware {drive.fw_version_major}.{drive.fw_version_minor}.{drive.fw_version_revision}")
        status(drive)
        if args.mode == "watch":
            watch_encoder(drive, args.timeout)
        elif args.mode in STAGES:
            calibrate(drive, STAGES[args.mode], args.timeout, args.clear_errors)
        return 0
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(exc, file=sys.stderr)
        try:
            dump_errors(drive)
        except Exception as report_error:
            print(f"Could not read the error report: {report_error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
