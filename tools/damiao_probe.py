"""
damiao_probe.py — which Damiao motors answer on can_dm, and (--params) the constants
each one reports about itself. Read only: register reads (CAN command 0x33); nothing
is written, stored, enabled or moved.

motor_service (and read_motor_state.py) stop at the first Damiao that doesn't answer
that read ("Register 10 not received"), without saying which one. This asks each one:

    python3 tools/damiao_probe.py            # does each motor answer? (control mode)
    python3 tools/damiao_probe.py --params   # + its motor constants (for the sim model)

NO REPLY = no power or no CAN to that motor (connector, cable, the daisy chain before
it). Run it with motor_service stopped (it is the bus's commander).

--params reads the motor's own constants (the DM-J4340P manual's register list,
damiao_motor's REGISTER_TABLE): rotor inertia (Inertia, 12), gear ratio (Gr, 20),
viscous damping (Damp, 11), torque constant (KT_Value, 1), gear torque efficiency
(GREF, 30), pole pairs (NPP, 16), phase resistance (Rs, 17) and inductance (Ls, 18).
It prints Inertia x Gr^2, the joint's reflected rotor inertia = the sim's armature as
mjlab's robot configs compute it (rotor inertia x gear ratio^2), in kg m^2 IF Inertia is
the rotor's in kg m^2: the manual gives no units. Rs and Ls check the firmware's units
against the manual's key parameters (880 mOhm, 360 uH; 14 pole pairs, 40:1): 0.88 and
0.00036 mean SI. The model's armature is a placeholder so far (dodo_assets scene.xml:
0.005 kg m^2 on every joint; HANDOFF log 2026-12-08 (h)).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Mapping, Optional, Union

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import fleet_config as fc  # noqa: E402

CTRL_MODES = {1: "MIT", 2: "POS_VEL", 3: "VEL", 4: "POS_FORCE"}

# --params: (register, damiao_motor's variable name), in print order.
PARAMS = (
    (12, "Inertia"), (20, "Gr"),
    (11, "Damp"), (1, "KT_Value"), (30, "GREF"), (16, "NPP"), (17, "Rs"), (18, "Ls"),
)

Value = Union[float, int, None]


def read_params(motor, timeout: float) -> dict[str, Value]:
    """The motor's constants (PARAMS); None for a register it doesn't answer."""
    out: dict[str, Value] = {}
    for rid, name in PARAMS:
        try:
            out[name] = motor.get_register(rid, timeout=timeout)
        except TimeoutError:
            out[name] = None
    return out


def reflected_inertia(params: Mapping[str, Value]) -> Optional[float]:
    """Inertia x Gr^2, or None if the motor didn't give both."""
    j, n = params.get("Inertia"), params.get("Gr")
    if j is None or n is None:
        return None
    return float(j) * float(n) ** 2


def _fmt(v: Value) -> str:
    if v is None:
        return "n/a"
    return f"{v:.6g}" if isinstance(v, float) else str(v)


def format_params(params: Mapping[str, Value]) -> list[str]:
    """Two indented lines: the armature inputs and result, then the rest."""
    arm = reflected_inertia(params)
    first = (f"    Inertia={_fmt(params.get('Inertia'))} Gr={_fmt(params.get('Gr'))}"
             f" -> Inertia x Gr^2 = {_fmt(arm)}"
             + (" (kg m^2 if Inertia is the rotor's in kg m^2)" if arm is not None else ""))
    rest = "    " + " ".join(f"{name}={_fmt(params.get(name))}"
                             for _, name in PARAMS if name not in ("Inertia", "Gr"))
    return [first, rest]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--channel", default=fc.DM_CHANNEL)
    ap.add_argument("--timeout", type=float, default=0.5, help="per register read [s]")
    ap.add_argument("--params", action="store_true",
                    help="also read each motor's constants: rotor inertia, gear ratio, "
                         "damping, torque constant, ... (read only)")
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
            except TimeoutError:
                missing.append(c.name)
                print(f"{c.name:16s} id 0x{c.motor_id:02X} (feedback 0x{c.feedback_id:02X}): "
                      "NO REPLY (power or CAN to this motor)")
                continue
            print(f"{c.name:16s} id 0x{c.motor_id:02X} (feedback 0x{c.feedback_id:02X}): "
                  f"answers, control mode {mode} ({CTRL_MODES.get(mode, '?')})")
            if args.params:
                for line in format_params(read_params(m, args.timeout)):
                    print(line)
    finally:
        ctl.shutdown()
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
