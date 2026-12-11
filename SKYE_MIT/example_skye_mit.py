#!/usr/bin/env python3
"""
Gento Skye MIT mode demo (04 SDK, SDK00040701).

What it does
------------
1. Connects to the Skye controller and checks the robot type.
2. Puts one arm into IDLE (resets ERROR if needed).
3. Reads the current joint positions and gravity-compensation torques.
4. Enters USER_MIT with low initial gains and zero velocity.
5. Streams MIT commands at 2 ms (500 Hz):
      tau = Kp * (q_des - q) + Kd * (qdot_des - qdot) + tau_ff
   Default mode holds the current pose; --mode sine adds a small, slow
   sinusoidal motion on one joint.
6. Holds still, then returns the arm to IDLE.

Scope
-----
MIT mode supports ONLY the two 7-DOF arms (FX_OBJ_ARM0 / FX_OBJ_ARM1).
Skye's 3-DOF body, 3-DOF head and 2-DOF lift do NOT support MIT.
The SDK returns FUNC_RET_INVALID_OBJ (-9) if you try.

Safety
------
- Keep the emergency stop within reach. Clear the workspace.
- The controller expects a command at least every 10 ms; otherwise it holds
  the last position. If the host loop stalls, the arm stops, but it does not
  provide trajectory protection in MIT mode.
- Start with the default low gains and small amplitude. Tune gradually.
- The demo asks for confirmation before entering MIT unless --yes is given.

Examples
--------
    python example_skye_mit.py --ip 192.168.1.190 --arm right --yes
    python example_skye_mit.py --ip 192.168.1.190 --arm left --mode sine \
        --joint 3 --amplitude 2.0 --duration 10 --yes
"""

import argparse
import math
import sys
import time
from pathlib import Path

# ---------------------------------------------------------------------------
# SDK path
# ---------------------------------------------------------------------------
DEFAULT_SDK = Path(__file__).resolve().parents[1] / "sdk" / "SDK00040701"


def load_sdk(sdk_root: Path):
    if str(sdk_root) not in sys.path:
        sys.path.insert(0, str(sdk_root))
    from PYTHON_SDK.GentoRobot import (  # noqa: E402
        GentoRobot,
        FXObjType,
        FXLogMask,
        state_map,
    )
    return GentoRobot, FXObjType, FXLogMask, state_map


# ---------------------------------------------------------------------------
# MIT parameters. Units: K [Nm/deg], D [Nm*s/deg], positions [deg],
# velocities [deg/s], feedforward torque [Nm].
# ---------------------------------------------------------------------------
K_ENTRY = [0.30, 0.30, 0.30, 0.25, 0.20, 0.15, 0.12]
D_ENTRY = [0.03, 0.03, 0.03, 0.03, 0.02, 0.02, 0.02]

K_HOLD = [1.00, 1.00, 1.00, 0.90, 0.70, 0.50, 0.40]
D_HOLD = [0.10, 0.10, 0.10, 0.10, 0.08, 0.06, 0.05]

GAIN_RAMP_S = 1.0          # ramp entry gains -> hold gains over 1 s
CMD_PERIOD_S = 0.002       # 2 ms, 500 Hz
WATCHDOG_S = 0.010         # controller holds if no command for 10 ms
HOLD_BEFORE_IDLE_S = 0.5


def fail(msg: str, code: int = 1):
    print(f"\n[ERROR] {msg}")
    raise SystemExit(code)


def ensure_idle(robot, arm: int, state_map: dict):
    st = robot.current_state(arm)
    name = state_map.get(st, f"Unknown({st})")
    print(f"  current state: {name}")

    if st == 100:  # ERROR
        print("  resetting ERROR ...")
        ret, err = robot.reset_error(arm, 3000)
        if ret != 0:
            fail(f"reset_error failed: ret={ret}, err=0x{err:08X}")
        st = robot.current_state(arm)
        name = state_map.get(st, f"Unknown({st})")
        print(f"  after reset: {name}")

    if st != 0:  # not IDLE
        print("  switching to IDLE ...")
        ret = robot.switch_to_idle(arm, 3000)
        if ret != 0:
            fail(f"switch_to_idle failed: ret={ret} "
                 f"({robot._get_operate_error_msg(ret)})")
        st = robot.current_state(arm)
        name = state_map.get(st, f"Unknown({st})")
        print(f"  after switch: {name}")

    if st != 0:
        fail(f"arm is not IDLE (state={name}); refusing to enter MIT")


def wait_low_speed(robot, arm_idx: int, timeout_s: float = 3.0) -> bool:
    """MIT entry requires the controller's LowSpdFlag to be 1."""
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        sg = robot.get_sg_dict()
        if "error" in sg:
            return False
        if sg["arms"][arm_idx]["get"]["low_speed_flag"] == 1:
            return True
        time.sleep(0.05)
    return False


def get_arm_feedback(robot, arm_idx: int):
    """Read only the two 7-element fields needed by the 2 ms control loop.

    Accessing robot.rt directly avoids building the large get_rt_dict()
    dictionary 500 times per second.
    """
    out = robot.rt.m_ARMS[arm_idx].m_ARM_OUT
    pos = [out.m_ARM_FBK_Joint_Pos[i] for i in range(7)]
    grav = [out.m_ARM_FBK_Joint_GravityTor[i] for i in range(7)]
    return pos, grav


def main() -> int:
    ap = argparse.ArgumentParser(description="Gento Skye MIT mode demo")
    ap.add_argument("--ip", default="192.168.1.190",
                    help="controller IPv4 address (default: 192.168.1.190)")
    ap.add_argument("--arm", choices=("left", "right"), default="right",
                    help="arm to control (left=ARM0, right=ARM1)")
    ap.add_argument("--mode", choices=("hold", "sine"), default="hold",
                    help="hold the current pose, or add a small sine motion")
    ap.add_argument("--joint", type=int, default=3, choices=range(7),
                    metavar="0..6", help="sine joint index (0=J1, 3=J4)")
    ap.add_argument("--amplitude", type=float, default=2.0,
                    help="sine amplitude in degrees (default: 2.0)")
    ap.add_argument("--frequency", type=float, default=0.2,
                    help="sine frequency in Hz (default: 0.2)")
    ap.add_argument("--duration", type=float, default=10.0,
                    help="MIT control duration in seconds (default: 10)")
    ap.add_argument("--sdk", type=Path, default=DEFAULT_SDK,
                    help="path to SDK00040701")
    ap.add_argument("--yes", action="store_true",
                    help="skip the confirmation prompt")
    args = ap.parse_args()

    GentoRobot, FXObjType, FXLogMask, state_map = load_sdk(args.sdk)

    arm = FXObjType.OBJ_ARM0 if args.arm == "left" else FXObjType.OBJ_ARM1
    arm_idx = 0 if args.arm == "left" else 1

    print("=== Gento Skye MIT demo ===")
    print(f"  controller : {args.ip}")
    print(f"  arm        : {args.arm} (ARM{arm_idx})")
    print(f"  mode       : {args.mode}, duration={args.duration:.1f}s")
    if args.mode == "sine":
        print(f"  sine       : J{args.joint + 1}, "
              f"{args.amplitude:.2f} deg, {args.frequency:.2f} Hz")
    print("  MIT supports arms only; body/head/lift are not supported.")

    if not args.yes:
        print("\nClear the workspace, keep the E-stop within reach.")
        input("Press Enter to continue, or Ctrl+C to abort... ")

    robot = GentoRobot()
    try:
        octets = [int(x) for x in args.ip.split(".")]
        if len(octets) != 4:
            fail(f"bad IPv4 address: {args.ip}")
        ret = robot.link(*octets, FXLogMask.FX_LOG_INFO_FLAG)
        if not robot._connected:
            fail(f"link failed: ret={ret} "
                 f"({robot._get_operate_error_msg(ret)})")

        sdk_v = robot.get_sdk_version()
        ctrl_v = robot.get_controller_version()
        robot_type = robot.get_robot_type()
        print(f"\n  SDK version        : {sdk_v}")
        print(f"  controller version : {ctrl_v}")
        print(f"  robot type         : {robot_type}")
        if "Skye" not in str(robot_type):
            print("  [WARN] robot type is not GentoSkye; continuing anyway.")

        print("\n[1/6] Preparing IDLE ...")
        ensure_idle(robot, arm, state_map)

        print("[2/6] Checking low-speed flag ...")
        if not wait_low_speed(robot, arm_idx):
            fail("LowSpdFlag is not 1; the arm is still moving. "
                 "Wait until it is stationary and retry.")

        print("[3/6] Reading current pose and gravity torque ...")
        q0, tau_g = get_arm_feedback(robot, arm_idx)
        if len(q0) != 7 or len(tau_g) != 7:
            fail("unexpected feedback length; is this a 7-DOF arm?")
        print(f"  q0      = {[round(v, 3) for v in q0]}")
        print(f"  gravity = {[round(v, 3) for v in tau_g]}")

        print("[4/6] Entering USER_MIT (low gains, zero velocity) ...")
        ret = robot.switch_to_user_mit_mode(
            arm, 3000,
            q0, [0.0] * 7, tau_g,
            K_ENTRY, D_ENTRY,
        )
        if ret != 0:
            fail(f"switch_to_user_mit_mode failed: ret={ret} "
                 f"({robot._get_operate_error_msg(ret)})")
        st = robot.current_state(arm)
        print(f"  state = {state_map.get(st, st)}")

        print(f"[5/6] Streaming MIT commands for {args.duration:.1f}s ...")
        q_des = list(q0)
        qd_des = [0.0] * 7
        t0 = time.perf_counter()
        next_t = t0
        last_cmd = t0
        count = 0
        overruns = 0
        max_period = 0.0

        while True:
            now = time.perf_counter()
            elapsed = now - t0
            if elapsed >= args.duration:
                break

            # Optional small sine on one joint.
            q_des = list(q0)
            qd_des = [0.0] * 7
            if args.mode == "sine":
                w = 2.0 * math.pi * args.frequency
                q_des[args.joint] = q0[args.joint] + args.amplitude * math.sin(w * elapsed)
                qd_des[args.joint] = args.amplitude * w * math.cos(w * elapsed)

            # Ramp K/D from the entry values to the hold values.
            alpha = min(1.0, elapsed / GAIN_RAMP_S)
            k = [K_ENTRY[i] + alpha * (K_HOLD[i] - K_ENTRY[i]) for i in range(7)]
            d = [D_ENTRY[i] + alpha * (D_HOLD[i] - D_ENTRY[i]) for i in range(7)]

            # Refresh gravity feedforward at the current body/arm pose.
            _, tau_g = get_arm_feedback(robot, arm_idx)

            ret = robot.runtime_set_joint_mit_cmd(
                arm, q_des, qd_des, tau_g, k, d
            )
            if ret != 0:
                print(f"\n  runtime_set_joint_mit_cmd failed: ret={ret} "
                      f"({robot._get_operate_error_msg(ret)})")
                break

            count += 1
            last_cmd = now
            next_t += CMD_PERIOD_S
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                overruns += 1
                next_t = time.perf_counter()

            period = time.perf_counter() - now
            max_period = max(max_period, period)
            if period > WATCHDOG_S:
                print(f"\n  [WARN] command period {period*1000:.1f} ms "
                      f"> 10 ms watchdog")

        print(f"  commands sent: {count}")
        print(f"  overruns     : {overruns}")
        print(f"  max period   : {max_period*1000:.2f} ms")

        print("[6/6] Holding, then returning to IDLE ...")
        t_hold = time.perf_counter()
        while time.perf_counter() - t_hold < HOLD_BEFORE_IDLE_S:
            q_now, tau_now = get_arm_feedback(robot, arm_idx)
            robot.runtime_set_joint_mit_cmd(
                arm, q_now, [0.0] * 7, tau_now, K_HOLD, D_HOLD
            )
            time.sleep(CMD_PERIOD_S)

        ret = robot.switch_to_idle(arm, 3000)
        print(f"  switch_to_idle: ret={ret}")

    except KeyboardInterrupt:
        print("\nInterrupted by user; trying to hold and go to IDLE ...")
        try:
            q_now, tau_now = get_arm_feedback(robot, arm_idx)
            for _ in range(100):
                robot.runtime_set_joint_mit_cmd(
                    arm, q_now, [0.0] * 7, tau_now, K_HOLD, D_HOLD
                )
                time.sleep(CMD_PERIOD_S)
            robot.switch_to_idle(arm, 2000)
        except Exception as exc:  # noqa: BLE001
            print(f"  cleanup failed: {exc}")
        return 130

    finally:
        try:
            robot.switch_to_idle(arm, 1000)
        except Exception:
            pass
        robot.unlink()
        print("Disconnected.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
