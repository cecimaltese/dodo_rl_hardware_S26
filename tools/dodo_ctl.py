"""
dodo_ctl.py — send ctl commands to the motor service (real or sim).

    python3 tools/dodo_ctl.py status
    python3 tools/dodo_ctl.py odrive_calibrate          # ONCE PER POWER-UP, legs free:
                                              # the drives' own calibration; the
                                              # knee/ankle motors MOVE 8-16 deg
    python3 tools/dodo_ctl.py home            # EVERY SESSION, after odrive_calibrate:
                                              # the knees'/ankles' zeros and limits
                                              # from their stops. THE MOTORS MOVE:
                                              # both legs at once, each joint into
                                              # both its stops, current capped, then
                                              # the legs straight and limp; waits,
                                              # prints the stops (~1 min)
    python3 tools/dodo_ctl.py home --arg parallel=false
                                              # the same, one joint at a time (~2 min):
                                              # to watch one joint
    python3 tools/dodo_ctl.py home --arg zero=false
                                              # after a careful `calibrate --pose
                                              # straight`: re-measures the stops in
                                              # that frame (to write with
                                              # calibrate_joints.py --set-stop)
    python3 tools/dodo_ctl.py calibrate --pose straight
                                              # the fallback to homing: the knees/
                                              # ankles are in that reference pose
                                              # (legs hanging straight)
    python3 tools/dodo_ctl.py enable          # bumpless; unparks joints to the
                                              # safety band over ~1.5 s
    python3 tools/dodo_ctl.py disable         # limp now (also ends an e-stop's
                                              # damping: its first 3 s brake the
                                              # joints, kp 0, before they go limp)
    python3 tools/dodo_ctl.py gains --arg scale=0.5   # PD at half fleet_config's
                                              # kp (kd x sqrt): live, and at enable
    python3 tools/dodo_ctl.py set_zero        # old name for calibrate --pose straight
    python3 tools/dodo_ctl.py estop_reset     # clears the latch; motors stay
                                              # disabled until you 'enable'
    python3 tools/dodo_ctl.py native_start    # native policy prepared by motor_service
    python3 tools/dodo_ctl.py reset           # sim_service only: re-pose robot
    python3 tools/dodo_ctl.py gantry --arg lower=0.03   # sim_service --gantry only:
    python3 tools/dodo_ctl.py gantry --arg release=true #   pay out rope / let go

Bring-up order on the real robot (README *Bring-up*):
    gantry, legs hanging free → odrive_calibrate → home (the legs end straight:
    VERIFY) → status → tools/dodo_startup.py --pose home (enables, ramps, holds).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dodo_ipc as ipc  # noqa: E402

KNOWN = ["status", "odrive_calibrate", "calibrate", "home", "enable", "disable", "gains",
         "set_zero", "estop_reset", "native_start", "reset", "gantry"]


def parse_arg(text: str):
    """key=value; the value as JSON if it parses (0.03, true), else a string."""
    key, sep, value = text.partition("=")
    if not sep or not key:
        raise argparse.ArgumentTypeError(f"expected key=value, got {text!r}")
    try:
        return key, json.loads(value)
    except json.JSONDecodeError:
        return key, value


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", help=f"one of {KNOWN} (or any cmd the service knows)")
    ap.add_argument("--pose", default=None,
                    help="calibrate: the reference pose the knees/ankles are in "
                         "(fleet_config.REFERENCE_POSES: straight)")
    ap.add_argument("--arg", type=parse_arg, action="append", default=[],
                    metavar="KEY=VALUE", help="extra argument for the command (repeatable)")
    ap.add_argument("--timeout", type=float, default=3.0)
    ap.add_argument("--no-wait", action="store_true",
                    help="home: return at once instead of following it to the end")
    args = ap.parse_args()

    kwargs = dict(args.arg)
    if args.pose is not None:
        kwargs["pose"] = args.pose

    client = ipc.CtlClient()
    try:
        reply = client.request(args.cmd, timeout_s=args.timeout, **kwargs)
        print(json.dumps(reply, indent=2, sort_keys=True))
        if args.cmd == "home" and reply.get("ok") and not args.no_wait:
            from dodo_startup import wait_for_homing     # same folder
            wait_for_homing(client)                      # SystemExit if it failed
    except TimeoutError as e:
        print(f"ERROR: {e}")
        sys.exit(2)
    finally:
        client.close()

    sys.exit(0 if reply.get("ok") else 1)


if __name__ == "__main__":
    main()
