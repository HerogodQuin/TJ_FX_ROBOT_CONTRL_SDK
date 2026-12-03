"""
@file example_basic_FlangeFT.py
@brief Read the 6-axis flange force/torque (F/T) sensor output in real time.

The SDK exposes the end-effector F/T sensor in the 1 kHz real-time feedback:

    ROBOT_RT.m_ARMS[i].m_ARM_OUT.m_ARM_FBK_Flange_FTSensor[6]

Python equivalent:

    robot.get_rt_dict()["arms"][i]["fb"]["flange_force"]
    robot.rt.m_ARMS[i].m_ARM_OUT.m_ARM_FBK_Flange_FTSensor

Expected value order (common 6-axis F/T convention):
    [Fx, Fy, Fz, Mx, My, Mz]

Units depend on the sensor and robot configuration; verify against the hardware
manual. Typical units are N for forces and N*m for moments.

Notes:
    - The raw reading includes the tool/gripper weight and any preload.
    - To get an external force, tare the sensor at the start (capture a baseline
      and subtract it), or use the external torque estimate
      "fb_ext_torque" for joint-level external torque.
    - This example only reads feedback; it does not command motion.

@warning Keep the emergency stop within reach and make sure the workspace is
         clear when the robot is powered and enabled.
"""

import sys
import time
from pathlib import Path

root_dir = Path(__file__).parent.parent
if str(root_dir) not in sys.path:
    sys.path.insert(0, str(root_dir))

from PYTHON_SDK.GentoRobot import GentoRobot, FXObjType, FXLogMask


# ==================== Configuration ====================
ARM = FXObjType.OBJ_ARM1     # Change to FXObjType.OBJ_ARM0 for the other arm
ARM_IDX = 1                  # 0 = Arm0, 1 = Arm1 (index into RT struct)

READ_TIME_S = 10.0           # How long to read (seconds)
PRINT_PERIOD_S = 0.1         # Print every 100 ms (data is updated at 1 kHz)
SAVE_CSV = False             # Set True to record samples to CSV
CSV_PATH = "flange_ft.csv"


def read_flange_ft(robot: GentoRobot, arm_idx: int):
    """Read [Fx, Fy, Fz, Mx, My, Mz] directly from the RT struct.

    Direct struct access avoids building the full get_rt_dict() dictionary and
    is suitable for a 1 kHz read loop.
    """
    sensor = robot.rt.m_ARMS[arm_idx].m_ARM_OUT.m_ARM_FBK_Flange_FTSensor
    return [sensor[i] for i in range(6)]


def main() -> int:
    robot = GentoRobot()

    print("### 1/3. Connecting...")
    ret = robot.link(6, 6, 7, 190, FXLogMask.FX_LOG_INFO_FLAG)
    if not robot._connected:
        print(f"Link failed. Error msg: {robot._get_operate_error_msg(ret)}")
        return -1

    print(f"Controller version: 0x{robot.get_controller_version():08x}")
    print(f"SDK version: 0x{robot.get_sdk_version():08x}")

    # Optional sanity check: the dict interface returns the same data.
    rt = robot.get_rt_dict()
    print(f"RT frame: {rt['frame_serial']}")
    print(f"flange_force (dict): {rt['arms'][ARM_IDX]['fb']['flange_force']}")

    csv_file = None
    if SAVE_CSV:
        csv_file = open(CSV_PATH, "w", encoding="utf-8", newline="")
        csv_file.write("t,Fx,Fy,Fz,Mx,My,Mz\n")
        print(f"Recording to: {CSV_PATH}")

    print(f"\n### 2/3. Reading flange F/T for {READ_TIME_S:.0f} s...")
    print("Format: Fx, Fy, Fz, Mx, My, Mz")

    t_start = time.perf_counter()
    t_next_print = t_start
    last = [0.0] * 6
    count = 0

    try:
        while True:
            now = time.perf_counter()
            if now - t_start >= READ_TIME_S:
                break

            last = read_flange_ft(robot, ARM_IDX)
            count += 1

            if csv_file is not None:
                csv_file.write(
                    f"{now - t_start:.6f}," + ",".join(f"{v:.6f}" for v in last) + "\n"
                )

            if now >= t_next_print:
                t_next_print += PRINT_PERIOD_S
                print(
                    "t={:6.3f}s  Fx={:8.3f}  Fy={:8.3f}  Fz={:8.3f}  "
                    "Mx={:8.3f}  My={:8.3f}  Mz={:8.3f}".format(
                        now - t_start, *last
                    )
                )

            # The RT feedback is updated at 1 kHz. A small sleep keeps the
            # loop from consuming a full CPU core; remove it for maximum rate.
            time.sleep(0.001)

    except KeyboardInterrupt:
        print("\nInterrupted by user.")

    finally:
        if csv_file is not None:
            csv_file.close()
            print(f"CSV saved: {CSV_PATH}")

        print(f"\n### 3/3. Finished: {count} samples read.")
        print(f"Last sample: {[round(v, 6) for v in last]}")
        robot.unlink()
        print("Disconnected.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
