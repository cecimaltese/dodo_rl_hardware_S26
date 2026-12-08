"""
damiao_probe.py — which Damiao motors answer on can_dm. Read only: one register read
(control mode, register 10) per motor; nothing is enabled or moved.

motor_service (and read_motor_state.py) stop at the first Damiao that doesn't answer
that read ("Register 10 not received"), without saying which one. This asks each one:

    python3 tools/damiao_probe.py

NO REPLY = no power or no CAN to that motor (connector, cable, the daisy chain before
it). Run it with motor_service stopped (it is the bus's commander).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import fleet_config as fc  # noqa: E402

CTRL_MODES = {1: "MIT", 2: "POS_VEL", 3: "VEL", 4: "POS_FORCE"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--channel", default=fc.DM_CHANNEL)
    ap.add_argument("--timeout", type=float, default=0.5, help="per motor [s]")
    args = ap.parse_args(argv)
    from damiao_motor import DaMiaoController
    ctl = DaMiaoController(channel=args.channel, bustype=fc.BUSTYPE)
    missing = []
    try:
        for c in fc.DM_JOINTS:
            m = ctl.add_motor(motor_id=c.motor_id, feedback_id=c.feedback_id,
                              motor_type=c.motor_type)
            try:
                mode = int(m.get_register(10, timeout=args.timeout))
                print(f"{c.name:16s} id 0x{c.motor_id:02X} (feedback 0x{c.feedback_id:02X}): "
                      f"answers, control mode {mode} ({CTRL_MODES.get(mode, '?')})")
            except TimeoutError:
                missing.append(c.name)
                print(f"{c.name:16s} id 0x{c.motor_id:02X} (feedback 0x{c.feedback_id:02X}): "
                      "NO REPLY (power or CAN to this motor)")
    finally:
        ctl.shutdown()
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
