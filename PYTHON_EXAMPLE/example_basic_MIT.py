"""
@file example_basic_MIT.py
@brief Example demonstrating how to switch the L1 robot arm into MIT
       control mode (STATE_MIT) and stream joint commands from Python.

This example shows how to:
    - Query SDK and controller versions
    - Recover the arm from ERROR state / switch it to IDLE
    - Enter MIT control mode with initial PD gains
    - Send MIT commands at a 2 ms interval
    - Return the arm to IDLE state

MIT control law:
    tau = Kp * (q_des - q) + Kd * (qdot_des - qdot) + tau_ff

@warning IMPORTANT SAFETY NOTICE
    MIT mode supports only the left and right arms (FX_OBJ_ARM0 / FX_OBJ_ARM1).
    The Body module does NOT support this feature.

    In MIT mode the controller provides no additional trajectory protection or
    safety intervention. Control performance depends on the real-time capability
    of the host application and on reasonable PD gains. Unsafe conditions include:
        - unstable or too-slow command cycles;
        - trajectories exceeding joint/mechanical limits;
        - discontinuous or non-smooth commands;
        - unreasonable stiffness/damping gains.

    If no MIT command is received for more than about 10 ms, the controller
    stops the arm at its current position.

    This feature is intended for professional users. Test in a safe environment
    with the emergency stop within reach. FX Robotics is not liable for damage,
    injury, or loss caused by the use of MIT mode.
"""

import sys
import time
from pathlib import Path

# Allow running directly from PYTHON_EXAMPLE/ inside the SDK checkout.
root_dir = Path(__file__).parent.parent
if str(root_dir) not in sys.path:
    sys.path.insert(0, str(root_dir))

from PYTHON_SDK.GentoRobot import GentoRobot, FXObjType, FXLogMask, state_map


# ==================== Configuration ====================
ARM = FXObjType.OBJ_ARM1          # Change to FXObjType.OBJ_ARM0 for the other arm
ARM_IDX = 1                       # 0 = Arm0, 1 = Arm1 (index into RT/SG dicts)

CONTROL_TIME_S = 10.0             # Total MIT control duration (seconds)
CMD_PERIOD_S = 0.002              # Controller expects commands every ~2 ms

# PD gains for 7 joints: [Nm/deg] and [Nm*s/deg]
K = [5.0, 5.0, 5.0, 3.0, 2.0, 2.0, 2.0]
D = [0.4, 0.4, 0.4, 0.4, 0.15, 0.15, 0.15]


def ensure_idle(robot: GentoRobot, arm: int) -> None:
    """Reset ERROR or switch the arm to IDLE before entering MIT."""
    st = robot.current_state(arm)
    name = state_map.get(st, f"Unknown({st})")
    print(f"Current state: {name}")

    if name == "Error":
        print("Arm is in ERROR, resetting...")
        ret, system_errorcode = robot.reset_error(arm, 2000)
        if ret != 0:
            raise RuntimeError(
                f"reset_error failed: ret={ret}, "
                f"system_errorcode=0x{system_errorcode:08x}"
            )
    elif name != "IDLE":
        print("Arm is not IDLE, switching to IDLE...")
        ret = robot.switch_to_idle(arm, 2000)
        if ret != 0:
            raise RuntimeError(f"switch_to_idle failed: ret={ret}")


def main() -> int:
    robot = GentoRobot()

    print("### 1/6. Connecting...")
    ret = robot.link(6, 6, 7, 190, FXLogMask.FX_LOG_INFO_FLAG)
    if not robot._connected:
        print(f"Link failed. Error msg: {robot._get_operate_error_msg(ret)}")
        return -1

    print(f"Controller version: 0x{robot.get_controller_version():08x}")
    print(f"SDK version: 0x{robot.get_sdk_version():08x}")

    print("\n### 2/6. Preparing state...")
    ensure_idle(robot, ARM)

    print("\n### 3/6. Switching to MIT mode...")
    ret = robot.switch_to_mit_mode(ARM, 2000, K, D)
    if ret != 0:
        print(f"switch_to_mit_mode failed. Error msg: {robot._get_operate_error_msg(ret)}")
        robot.unlink()
        return -1
    print("MIT mode entered.")

    try:
        print("\n### 4/6. Reading current joint positions...")
        rt = robot.get_rt_dict()
        pos_hold = list(rt["arms"][ARM_IDX]["fb"]["fb_pos"])
        vel_zero = [0.0] * 7
        print(f"Hold position: {[round(v, 3) for v in pos_hold]}")

        print(f"\n### 5/6. Streaming MIT commands for {CONTROL_TIME_S:.0f} s...")
        t_end = time.time() + CONTROL_TIME_S
        loop_count = 0

        while time.time() < t_end:
            rt = robot.get_rt_dict()
            gravity_torque = list(rt["arms"][ARM_IDX]["fb"]["fb_gravity_torque"])

            ret = robot.runtime_set_joint_mit_cmd(
                ARM, pos_hold, vel_zero, gravity_torque, K, D
            )
            if ret != 0:
                print(f"runtime_set_joint_mit_cmd failed: ret={ret}")
                break

            loop_count += 1
            time.sleep(CMD_PERIOD_S)

        print(f"MIT command loop finished: {loop_count} commands sent.")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")

    finally:
        print("\n### 6/6. Returning to IDLE...")
        ret = robot.switch_to_idle(ARM, 1000)
        if ret != 0:
            print(f"switch_to_idle failed: ret={ret}")
        robot.unlink()
        print("Disconnected.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
