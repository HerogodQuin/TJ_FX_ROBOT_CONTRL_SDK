#!/usr/bin/env python3
"""Zero (tare) the flange force/torque sensor via EtherCAT SDO.

This reproduces the FXPlatform "EtherCAT SDO -> Write SDO" operation:

    master   : 0 = left arm (Arm0), 1 = right arm (Arm1)
    slave    : 8
    index    : 0x2021
    subindex : 0x2E
    type     : int32
    value    : 0x100  (zeroing command)

Only `master` differs between the two arms; all other parameters are identical.

Usage (run from anywhere):
    python zero_force_sensor.py            # zero both arms (master 0, then 1)
    python zero_force_sensor.py 0          # left arm only  (master 0)
    python zero_force_sensor.py 1          # right arm only (master 1)
    python zero_force_sensor.py left       # same as 0
    python zero_force_sensor.py right      # same as 1
    python zero_force_sensor.py both       # same as no argument
    python zero_force_sensor.py 0 1        # explicit list

Optional overrides:
    --ip 6.6.7.190   robot controller IP
    --slave 8        EtherCAT slave position
    --index 0x2021   SDO object index
    --subindex 0x2E  SDO object subindex
    --value 0x100    SDO value to write (int32)

Environment:
    GENTO_SDK_ROOT   path to the SDK folder containing PYTHON_SDK/GentoRobot.py
                     (auto-detected when the script stays inside the SDK tree).
"""

import argparse
import os
import sys
import time
from pathlib import Path

# ==================== Configuration ====================
DEFAULT_IP = "6.6.7.190"
DEFAULT_SLAVE = 8
DEFAULT_INDEX = "0x2021"
DEFAULT_SUBINDEX = "0x2E"
DEFAULT_VALUE = 0x100          # int32 zeroing command

ARM_NAMES = {0: "left arm (Arm0)", 1: "right arm (Arm1)"}


def _find_sdk_root():
    """Locate the SDK root folder that contains PYTHON_SDK/GentoRobot.py."""
    candidates = []
    env = os.environ.get("GENTO_SDK_ROOT")
    if env:
        candidates.append(Path(env))
    here = Path(__file__).resolve().parent
    for base in (here, here / "sdk", here.parent, here.parent / "sdk",
                 Path(r"D:/tianjiSdk/040701/sdk")):
        candidates.append(base / "SDK00040701")
        candidates.append(base)
    for cand in candidates:
        if (cand / "PYTHON_SDK" / "GentoRobot.py").is_file():
            return cand
    return None


SDK_ROOT = _find_sdk_root()
if SDK_ROOT is None:
    raise SystemExit(
        "Cannot find PYTHON_SDK/GentoRobot.py. "
        "Set GENTO_SDK_ROOT to the SDK folder or keep this script inside it."
    )
if str(SDK_ROOT) not in sys.path:
    sys.path.insert(0, str(SDK_ROOT))

from PYTHON_SDK.GentoRobot import GentoRobot, FXLogMask  # noqa: E402


def _parse_arm_token(token):
    """Map one CLI token to a list of master ids (0/1)."""
    t = token.strip().lower()
    if t in ("0", "left", "l", "arm0", "a0", "master0"):
        return [0]
    if t in ("1", "right", "r", "arm1", "a1", "master1"):
        return [1]
    if t in ("both", "all", "2"):
        return [0, 1]
    raise argparse.ArgumentTypeError(
        f"invalid arm '{token}': use 0/left, 1/right, or both"
    )


def _parse_int(text):
    """Parse decimal or 0x-hex integer."""
    return int(str(text), 0)


def _parse_ip(text):
    parts = text.strip().split(".")
    if len(parts) != 4:
        raise argparse.ArgumentTypeError(f"invalid IPv4 address '{text}'")
    try:
        nums = [int(p) for p in parts]
    except ValueError:
        raise argparse.ArgumentTypeError(f"invalid IPv4 address '{text}'")
    if any(not 0 <= n <= 255 for n in nums):
        raise argparse.ArgumentTypeError(f"invalid IPv4 address '{text}'")
    return tuple(nums)


def build_parser():
    p = argparse.ArgumentParser(
        description="Zero the flange force/torque sensor via EtherCAT SDO.",
        epilog="Examples: %(prog)s | %(prog)s 0 | %(prog)s 1 | %(prog)s left | %(prog)s right",
    )
    p.add_argument(
        "arms", nargs="*", default=[],
        help="arms to zero: 0/left, 1/right, both (default: both)",
    )
    p.add_argument("--ip", type=_parse_ip, default=_parse_ip(DEFAULT_IP),
                   help=f"controller IP (default: {DEFAULT_IP})")
    p.add_argument("--slave", type=_parse_int, default=DEFAULT_SLAVE,
                   help=f"EtherCAT slave position (default: {DEFAULT_SLAVE})")
    p.add_argument("--index", default=DEFAULT_INDEX,
                   help=f"SDO index in hex (default: {DEFAULT_INDEX})")
    p.add_argument("--subindex", default=DEFAULT_SUBINDEX,
                   help=f"SDO subindex in hex (default: {DEFAULT_SUBINDEX})")
    p.add_argument("--value", type=_parse_int, default=DEFAULT_VALUE,
                   help=f"int32 value to write (default: {hex(DEFAULT_VALUE)})")
    p.add_argument("--delay", type=float, default=0.5,
                   help="delay between arms in seconds (default: 0.5)")
    return p


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    targets = []
    for tok in args.arms:
        try:
            targets.extend(_parse_arm_token(tok))
        except argparse.ArgumentTypeError as exc:
            parser.error(str(exc))
    if not targets:
        targets = [0, 1]
    # de-duplicate, keep order
    targets = list(dict.fromkeys(targets))

    print(f"[INFO] SDK root : {SDK_ROOT}")
    print(f"[INFO] Robot IP : {'.'.join(map(str, args.ip))}")
    print(f"[INFO] SDO      : slave={args.slave} index={args.index} "
          f"subindex={args.subindex} type=int32 value=0x{args.value & 0xFFFFFFFF:X}")
    print(f"[INFO] Target   : "
          + ", ".join(f"master {m} = {ARM_NAMES[m]}" for m in targets))

    robot = GentoRobot()
    ret = robot.link(*args.ip, FXLogMask.FX_LOG_INFO_FLAG)
    if ret < 0 or not robot._connected:
        msg = robot._get_operate_error_msg(ret)
        print(f"[ERROR] Link failed: ret={ret} ({msg})")
        return 1

    failed = 0
    try:
        link_state = robot.check_link_state()
        print(f"[INFO] Link established (link state={link_state})")

        for i, master in enumerate(targets):
            print(f"[ACTION] Zeroing {ARM_NAMES[master]}: "
                  f"write int32 0x{args.value:X} to "
                  f"master={master}, slave={args.slave}, "
                  f"index={args.index}, subindex={args.subindex} ...")
            ret = robot.config_sdo_write_int32(
                master, args.slave, args.index, args.subindex, args.value
            )
            if ret == 0:
                print(f"[OK] {ARM_NAMES[master]} F/T sensor zero command accepted.")
            else:
                failed += 1
                msg = robot._get_operate_error_msg(ret)
                print(f"[FAILED] {ARM_NAMES[master]}: ret={ret} ({msg})")
            if i + 1 < len(targets) and args.delay > 0:
                time.sleep(args.delay)
    finally:
        robot.unlink()
        print("[INFO] Robot unlinked.")

    if failed:
        print(f"[ERROR] {failed} arm(s) failed to zero.")
        return 2
    print("[DONE] Force sensor zeroing completed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
