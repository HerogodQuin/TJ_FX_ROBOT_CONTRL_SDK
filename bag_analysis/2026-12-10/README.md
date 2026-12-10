# 右臂 7 轴轴外力 + 力传感器数据归档

- 归档日期：2026-12-10
- 数据包：`my-bag-26-12-09-12-02-43(1).zip`（ROS 2 MCAP，时长 7.95 s）
- 只分析**右臂**，不含六维力。

## 数据源

| 数据 | 话题 | 字段 |
|---|---|---|
| 轴外力矩 | `/tj/info/arm_external_torque` | `sensor_msgs/JointState.effort[14]`，取右臂 R1~R7 |
| 力传感器 | `/tj/info/joint_feedback` | `marvin_msgs/Jointfeedback.arm_efforts[14]`，取右臂 R1~R7 |

力传感器原始约 477 Hz，已按轴外力矩时间戳（约 47 Hz）线性对齐。

## 文件

- `bag_right_arm_torque_table.csv`：右臂总表，`t + ext_torque_R1..R7 + force_sensor_R1..R7`
- `right_arm_per_axis/bag_right_arm_R1.csv` … `R7.csv`：每个轴一张表（`t, ext_torque, force_sensor`）
- `right_arm_per_axis/bag_right_arm_R1.png` … `R7.png`：每个轴一张图
- `bag_right_arm_per_axis_grid.png`：7 轴总览图
- `bag_right_arm_torque_single_panel.png`：右臂 14 条曲线单面板图

## 关键现象

约 **6 s** 为插网线受力峰值：

| 轴 | 轴外力矩 | 力传感器 |
|---|---|---|
| R1 | 最低 **-4.54 Nm** | 最高 **14.05 Nm** |
| R4 | 最高 **2.55 Nm** | 最低 **-9.13 Nm** |
| R7 | 最低 **-1.89 Nm** | — |

峰值后（约 6.4~7.8 s）轴外力矩和力传感器持续出现较大波动，直到采集结束。

## 待分析

峰值后波动的原因需要结合以下话题继续定量分析：

- `/tj/info/joint_feedback` 右臂关节速度（判断退让运动/控制振荡）
- `/tj/info/eef_right` 末端轨迹和速度（判断退让路径）
- `/tj/control/joint_cmd_B` 右臂关节指令（判断是规划退让还是接触回弹）
- `/tj/control/gripperValueR`、`/tj/info/gripper_feedback_R`（判断夹爪释放时序）

候选原因：

1. 退让运动本身的加减速/惯性导致关节力矩波动；
2. 网线仍插在网口中，退出时拖拽/回弹（stick-slip）；
3. 夹爪释放瞬间的振动；
4. 阻抗/力控参数导致的控制器振荡。

## 脚本

- `right_arm_table.py`：提取右臂 7 轴轴外力 + 力传感器并对齐
- `per_axis.py`：生成每轴单独的表和图
- `plot_single_panel.py`：单面板总图
- `extract_bag.py` / `inspect_msgs.py` / `inspect_ctrl.py`：MCAP 解析与字段检查

## 说明

- 力传感器数据取 `joint_feedback.arm_efforts`；如果客户指的是 `/tj/joint_states.effort`，需要换源重新生成。
- 解析依赖 `rosbags`；本机缺少 `lz4/apsw`，使用 `stubs/` 下的最小桩模块绕过（MCAP 实际为 zstd 压缩，未使用 lz4/sqlite）。
