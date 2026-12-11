# Gento Skye MIT 模式使用教程

- 适用 SDK：`SDK00040701`（04.07.01 及以上）
- 适用机器人：Gento Skye（`get_robot_type()` 返回 `GentoSkye`）
- MIT 接口首次加入：SDK 4.6.0（2026-07-22）
- 示例代码：`example_skye_mit.py`（同目录）

---

## 1. MIT 模式是什么

MIT 模式把关节控制器切换为“位置 + 速度 + 前馈力矩”的底层力矩控制：

```text
tau = Kp * (q_des - q) + Kd * (qdot_des - qdot) + tau_ff
```

| 符号 | 含义 | 单位 |
|---|---|---|
| `q_des` | 目标关节位置 | deg |
| `q` | 当前关节位置 | deg |
| `qdot_des` | 目标关节速度 | deg/s |
| `qdot` | 当前关节速度 | deg/s |
| `tau_ff` | 前馈力矩 | Nm |
| `Kp` | 位置刚度 | Nm/deg |
| `Kd` | 速度阻尼 | Nm·s/deg |

注意单位是**度**，不是弧度。很多 MIT 论文用 `Nm/rad`，换算关系：

```text
K[Nm/rad] = K[Nm/deg] * 57.2958
```

例如 `Kp = 1 Nm/deg` 约等于 `57.3 Nm/rad`。

MIT 模式适合：

- 零重力/重力补偿；
- 柔顺位置保持；
- 阻抗整形；
- 外力交互、拖动示教；
- 自定义力控/导纳控制。

不适合：

- 需要控制器做轨迹规划、限速、碰撞保护的场景；
- 没有实时控制经验、没有急停和安全围栏的现场。

> 重要：MIT 模式下控制器**不再提供额外的轨迹保护和安全干预**。控制效果取决于上位机的实时性和参数是否合理。

---

## 2. Skye 的适用范围

Skye 的自由度：

| 模块 | 自由度 | 是否支持 MIT |
|---|---|---|
| 左臂 `FX_OBJ_ARM0` | 7 | 支持 |
| 右臂 `FX_OBJ_ARM1` | 7 | 支持 |
| 躯干 `FX_OBJ_BODY` | 3 | **不支持** |
| 头部 `FX_OBJ_HEAD` | 3 | **不支持** |
| 升降 `FX_OBJ_LIFT` | 2 | **不支持** |

如果对躯干/头部/升降调用 `FX_L1_Runtime_SetJointMITCmd`，SDK 会返回 `FUNC_RET_INVALID_OBJ (-9)`。Skye 的躯干、头部、升降继续使用各自的位置/PD 模式控制。

---

## 3. 两种 MIT 状态

| 状态 | 值 | 进入接口 | 特点 |
|---|---|---|---|
| `FX_STATE_MIT` | 12 | `FX_L1_State_SwitchToMITMode` | 控制器自动用当前关节位置、零速度、重力补偿力矩作为初始值 |
| `FX_STATE_USER_MIT` | 13 | `FX_L1_State_SwitchToUserMITMode` | 上位机显式给出初始 `pos/vel/tor`，适合做平滑切入 |

Python 对应：

```python
robot.switch_to_mit_mode(arm, timeout_ms, K, D)
robot.switch_to_user_mit_mode(arm, timeout_ms, pos, vel, tor, K, D)
```

推荐做法：

- 第一次测试、或者末端有负载：用 `switch_to_user_mit_mode`，把初始位置设为当前反馈位置、速度设 0、前馈力矩设为当前重力补偿力矩，K/D 先给小值；
- 如果只是快速验证：用 `switch_to_mit_mode`，它内部也会自动填当前位姿和重力力矩。

> 不能在 `MIT` 和 `USER_MIT` 之间直接切换。必须先回 `IDLE`，再进另一个状态。

### 3.1 普通 MIT 和 User MIT 到底差在哪

一句话：

> **普通 MIT：只给 K/D，SDK 自动把当前位姿、零速度、重力力矩填好再进。**
> **User MIT：`pos/vel/tor/K/D` 五项全部由用户提供，SDK 不补任何东西。**

| 项目 | 普通 MIT | User MIT |
|---|---|---|
| Python 接口 | `switch_to_mit_mode(arm, timeout, K, D)` | `switch_to_user_mit_mode(arm, timeout, pos, vel, tor, K, D)` |
| L1 状态 | `FX_STATE_MIT = 12` | `FX_STATE_USER_MIT = 13` |
| 控制器状态字 | `ARM_STATE_MIT = 4` | `ARM_STATE_USER_MIT = 5` |
| 进入时 `q_des` | SDK 自动取当前关节位置 | 用户传入 |
| 进入时 `qdot_des` | SDK 自动填 0 | 用户传入 |
| 进入时 `tau_ff` | SDK 自动填当前重力补偿力矩 | 用户传入 |
| 控制器过渡状态 | `TRANS_TO_MIT (104)` | `TRANS_TO_USER_MIT (105)` |
| 参数责任 | 控制器/SDK 负责初始参考，有“托底” | 用户负责全部参考，没有托底 |
| 适合场景 | 快速进入、保持当前姿态 | 外部控制器自己做 MIT 律、轨迹、重力补偿 |

关键点：

- 两边最终发的都是同一个 `UDP_ARMx_SP_CmdMIT` 包，35 个 float：`pos[7] + vel[7] + tor[7] + k[7] + d[7]`，见 `RobotCtrl.cpp:3161-3172`；
- 唯一的区别是控制器状态字 4 / 5，以及进入时谁来填初始参考；
- **“普通 MIT 下也能调用 `runtime_set_joint_mit_cmd` 传 User MIT 的参数”**，只是“在普通 MIT 状态下更新参考”，不会把状态变成 User MIT；
- 同样的数字，在两种状态下控制器对 `tor`、`K/D` 的解释不同，产生的关节力矩不同，所以一个能撑住、一个会掉。

工程结论：

> 普通 MIT 是“控制器托底的 MIT”，User MIT 是“用户全权负责的 MIT”。普通 MIT 能工作的参数，不能直接当成 User MIT 的参数使用；User MIT 必须自己把重力前馈、K/D、符号和单位配对。

---

## 4. 进入 MIT 的前置条件

`FX_L1_State_SwitchToMITMode` / `SwitchToUserMITMode` 内部会检查：

1. 机器人已连接（`FX_L1_System_GetLinkState() == 1`）；
2. 对应的 EtherCAT 主站 PDO 已完成（`m_DEVICE_FBK_Pdo_State[0/1] == 2`），否则返回 `-28 FUNC_RET_PDO_NO_COMPLETE`；
3. 当前状态必须是 `IDLE`，否则返回 `-6 FUNC_RET_INVALID_CONDITION`；
4. 手臂必须处于低速/静止状态（`m_ARM_FBK_LowSpdFlag == 1`），否则同样返回 `-6`；
5. 机器人类型不能是 `FX_ROBOT_NULL`，否则返回 `-20 FUNC_RET_INVALID_ROBOT_TYPE`。

所以标准流程是：

```text
连接
  -> 如果 ERROR：reset_error
  -> 如果不在 IDLE：switch_to_idle
  -> 等待 LowSpdFlag == 1
  -> 读取当前关节位置 / 重力力矩
  -> switch_to_user_mit_mode（低增益）
  -> 2 ms 周期发送 runtime_set_joint_mit_cmd
  -> 保持静止
  -> switch_to_idle
```

---

## 5. 接口清单

### 5.1 Python（`PYTHON_SDK/GentoRobot.py`）

| 接口 | 说明 |
|---|---|
| `switch_to_mit_mode(obj_type, timeout, k, d)` | 进入 `FX_STATE_MIT` |
| `switch_to_user_mit_mode(obj_type, timeout, pos, vel, tor, k, d)` | 进入 `FX_STATE_USER_MIT` |
| `runtime_set_joint_mit_cmd(obj_type, pos, vel, tor, k, d)` | 2 ms 周期更新 MIT 指令 |
| `current_state(obj_type)` | 读取当前状态（0=IDLE，12=MIT，13=UserMIT，100=Error） |
| `reset_error(obj_type, timeout)` | 清错误 |
| `switch_to_idle(obj_type, timeout)` | 回 IDLE |
| `get_sg_dict()` | 读取 `low_speed_flag`、关节温度等慢组数据 |
| `robot.rt` | 直接读取 RT 结构体，适合 2 ms 控制循环 |

`runtime_set_joint_mit_cmd` 每次都必须传满 7 个元素：

```python
pos = [0.0] * 7      # deg
vel = [0.0] * 7      # deg/s
tor = [0.0] * 7      # Nm
k   = [1.0] * 7      # Nm/deg
d   = [0.1] * 7      # Nm*s/deg
```

### 5.2 C++（`C_SDK/L1Robot/L1Robot.h`）

```cpp
int FX_L1_State_SwitchToMITMode(FXObjType obj_type,
                                unsigned int timeout,
                                double k[7],
                                double d[7]);

int FX_L1_State_SwitchToUserMITMode(FXObjType obj_type,
                                    unsigned int timeout,
                                    double pos[7],
                                    double vel[7],
                                    double tor[7],
                                    double k[7],
                                    double d[7]);

int FX_L1_Runtime_SetJointMITCmd(unsigned int thread_id,
                                 FXObjType obj_type,
                                 double pos_cmd[7],
                                 double vel_cmd[7],
                                 double tor_cmd[7],
                                 double k[7],
                                 double d[7]);
```

`thread_id` 范围 1~7。单线程控制用 1 即可；多线程同时调用时，每个线程用不同的 ID。

---

## 6. 最小可用代码

### 6.1 Python

```python
import time
from PYTHON_SDK.GentoRobot import GentoRobot, FXObjType, FXLogMask

ARM = FXObjType.OBJ_ARM1
IDX = 1

K_ENTRY = [0.30] * 7
D_ENTRY = [0.03] * 7
K_HOLD  = [1.00, 1.00, 1.00, 0.90, 0.70, 0.50, 0.40]
D_HOLD  = [0.10, 0.10, 0.10, 0.10, 0.08, 0.06, 0.05]

robot = GentoRobot()
robot.link(192, 168, 1, 190, FXLogMask.FX_LOG_INFO_FLAG)

# 1) 回 IDLE
if robot.current_state(ARM) == 100:
    robot.reset_error(ARM, 3000)
if robot.current_state(ARM) != 0:
    robot.switch_to_idle(ARM, 3000)

# 2) 等低速标志
while robot.get_sg_dict()["arms"][IDX]["get"]["low_speed_flag"] != 1:
    time.sleep(0.05)

# 3) 读当前位姿和重力力矩
out = robot.rt.m_ARMS[IDX].m_ARM_OUT
q0 = [out.m_ARM_FBK_Joint_Pos[i] for i in range(7)]
tau_g = [out.m_ARM_FBK_Joint_GravityTor[i] for i in range(7)]

# 4) 低增益切入 USER_MIT
ret = robot.switch_to_user_mit_mode(
    ARM, 3000, q0, [0.0] * 7, tau_g, K_ENTRY, D_ENTRY
)
assert ret == 0, ret

# 5) 2 ms 周期
try:
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 10.0:
        out = robot.rt.m_ARMS[IDX].m_ARM_OUT
        tau_g = [out.m_ARM_FBK_Joint_GravityTor[i] for i in range(7)]
        ret = robot.runtime_set_joint_mit_cmd(
            ARM, q0, [0.0] * 7, tau_g, K_HOLD, D_HOLD
        )
        assert ret == 0, ret
        time.sleep(0.002)
finally:
    robot.switch_to_idle(ARM, 3000)
    robot.unlink()
```

完整版见 `example_skye_mit.py`，它包含：

- 机器人类型检查；
- ERROR/IDLE 处理；
- `LowSpdFlag` 等待；
- K/D 从切入值线性爬升到保持值；
- 可选的单关节正弦运动；
- 2 ms 周期统计和 10 ms 看门狗告警；
- 退出前先保持 0.5 s 再回 IDLE。

### 6.2 C++

```cpp
double k[7] = {0.30, 0.30, 0.30, 0.25, 0.20, 0.15, 0.12};
double d[7] = {0.03, 0.03, 0.03, 0.03, 0.02, 0.02, 0.02};
double pos[7], vel[7] = {0}, tor[7];

FX_L1_State_SwitchToIdle(FX_OBJ_ARM1, 3000);
for (int i = 0; i < 7; ++i) {
    pos[i] = FX_L1_Fbk_GetRT()->m_ARMS[1].m_ARM_OUT.m_ARM_FBK_Joint_Pos[i];
    tor[i] = FX_L1_Fbk_GetRT()->m_ARMS[1].m_ARM_OUT.m_ARM_FBK_Joint_GravityTor[i];
}
FX_L1_State_SwitchToUserMITMode(FX_OBJ_ARM1, 3000, pos, vel, tor, k, d);

while (running) {
    FX_L1_Runtime_SetJointMITCmd(1, FX_OBJ_ARM1, pos, vel, tor, k, d);
    usleep(2000);
}
FX_L1_State_SwitchToIdle(FX_OBJ_ARM1, 3000);
```

---

## 7. 增益整定建议

### 7.1 分阶段调试

| 阶段 | Kp | Kd | 目的 |
|---|---|---|---|
| 0. 零重力 | 0 | 0 | 只发重力前馈，确认力矩方向正确、手臂能“浮”住（旁边必须有人扶住/急停，模型有偏差时会缓慢漂移） |
| 1. 软保持 | 0.2 ~ 0.5 | 0.02 ~ 0.05 | 轻微外力可推动，松手后缓慢回位 |
| 2. 硬保持 | 0.8 ~ 2.0 | 0.08 ~ 0.20 | 位置保持，抵抗小幅扰动 |
| 3. 轨迹跟踪 | 1.5 ~ 4.0 | 0.10 ~ 0.30 | 跟踪连续轨迹 |

> 上表是 7 轴协作臂的经验起点，Skye 的实际值取决于末端负载和安装姿态。**永远从低增益开始，逐级增加。**

### 7.2 调整规则

1. 先加 `Kp`，直到位置跟踪误差可接受；
2. 再慢慢加 `Kd`，直到超调/振荡消失；
3. `Kp` 太大：高频抖动、嗡嗡声、关节发热；
4. `Kd` 太大：动作发粘、响应变慢、驱动器发热；
5. 腕部（J6/J7）的惯量小，`Kp/Kd` 应明显小于肩部/肘部；
6. 每次只改一个关节、一次改 10%~20%，改完等 5~10 s 观察。

### 7.3 前馈力矩

- `tau_ff` 用 `m_ARM_FBK_Joint_GravityTor`（RT 里的 `fb_gravity_torque`）；
- 每一轮都重新读，不要用进入 MIT 时的旧值。Skye 的躯干/头部/升降移动后，手臂重力力矩会变化；
- 如果末端装了夹爪/相机，先正确设置工具质量、质心，否则重力前馈会偏差；
- 需要额外外力补偿时，可以在 `tau_ff` 上叠加自定义力矩，但必须先保证重力项正确。

---

## 8. 双臂同时使用 MIT

Skye 双臂可以同时进入 MIT，但注意线程 ID：

- `FX_L1_Runtime_SetJointMITCmd` 的 `thread_id` 范围是 1~7；
- Python 的 `GentoRobot` 默认 `_thread_id = 1`；
- 两个 Python 线程共享同一个 `GentoRobot` 实例时，都会用 1，可能互相覆盖指令缓冲；
- 推荐做法：
  1. **一个控制循环顺序发两条指令**（同一个 `thread_id`）：简单、最稳；
  2. 或者 C++ 里用两个线程，`thread_id` 分别为 1 和 2；
  3. 或者在 Python 里直接调 DLL，显式传不同的 `thread_id`。

示例（单循环双臂）：

```python
robot.runtime_set_joint_mit_cmd(FXObjType.OBJ_ARM0, pos_l, vel_l, tau_l, k_l, d_l)
robot.runtime_set_joint_mit_cmd(FXObjType.OBJ_ARM1, pos_r, vel_r, tau_r, k_r, d_r)
```

双臂首次测试时，保持躯干、头部、升降静止，避免重力前馈突变。

---

## 9. 常见错误码

| 返回值 | 名称 | 常见原因 | 处理 |
|---|---|---|---|
| `-6` | `FUNC_RET_INVALID_CONDITION` | 当前不是 IDLE；手臂还在动（LowSpdFlag=0） | 先 `switch_to_idle`，等手臂静止 |
| `-9` | `FUNC_RET_INVALID_OBJ` | 对躯干/头部/升降调 MIT | MIT 只支持 ARM0/ARM1 |
| `-10` | `FUNC_RET_OPERATION_TIMEOUT` | 状态切换超时 | 查当前状态、PDO、控制器日志 |
| `-19` | `FUNC_RET_FORMAT_CMD_FAILED` | 指令格式化失败 | 检查 7 个元素是否齐全、是否 NaN |
| `-20` | `FUNC_RET_INVALID_ROBOT_TYPE` | 机器人类型为空 | 检查连接和控制器版本 |
| `-23` | `FUNC_RET_INVALID_THREAD_ID` | `thread_id` 不在 1~7 | 改为 1~7 |
| `-27` | `FUNC_RET_LINK_LOST` | 网络/链路断开 | 检查网线、IP、`check_link_state()` |
| `-28` | `FUNC_RET_PDO_NO_COMPLETE` | EtherCAT PDO 未就绪 | 等控制器启动完成，查主站状态 |
| `-30` | `FUNC_RET_ROBOT_INTERFERED` | 碰撞检测拦截 | 检查规划/指令是否进入干涉区 |

状态码：

| 值 | 状态 |
|---|---|
| 0 | IDLE |
| 12 | MIT |
| 13 | UserMIT |
| 100 | Error |

---

## 10. 安全清单

使用前逐项确认：

- [ ] 急停按钮在操作者伸手可及的位置；
- [ ] 工作空间内无人员和障碍物；
- [ ] 手臂末端无未固定的工具/线缆；
- [ ] 已确认关节软限位，示例动作幅度远小于限位；
- [ ] 首次测试使用低增益、小幅度、低速；
- [ ] 控制循环周期稳定在 2 ms 左右，最大不超过 10 ms；
- [ ] 出现异常振动、异响、过热时立即急停；
- [ ] 退出时先保持静止，再切 IDLE，不要带着速度直接切。

> 10 ms 看门狗：如果上位机超过约 10 ms 没有发送 MIT 指令，控制器会把当前关节位置设为目标位置，手臂停在原地。这能防止上位机崩溃后手臂继续运动，但**不能替代急停**。

---

## 11. 快速开始

```bash
# 右臂，保持当前位置 10 秒
python example_skye_mit.py --ip 192.168.1.190 --arm right --yes

# 左臂，J4 做 ±2°、0.2 Hz 的正弦运动
python example_skye_mit.py --ip 192.168.1.190 --arm left \
    --mode sine --joint 3 --amplitude 2.0 --frequency 0.2 --duration 10 --yes
```

运行前把 `--ip` 换成 Skye 控制器的实际 IP。脚本会打印：

```text
q0      = [...]
gravity = [...]
state   = UserMIT
commands sent: 5000
overruns     : 0
max period   : 2.13 ms
switch_to_idle: ret=0
```

如果 `state` 不是 `UserMIT`，或者 `switch_to_user_mit_mode` 返回负值，按第 9 节的错误码排查。

---

## 12. 参考

- SDK 头文件：`C_SDK/L1Robot/L1Robot.h`（MIT 接口定义）
- SDK 实现：`C_SDK/L1Robot/L1Robot.cpp`（状态切换检查、L0 指令）
- 官方 C++ 示例：`C_EXAMPLE/example_basic_MIT.cpp`
- Python 封装：`PYTHON_SDK/GentoRobot.py`
- 本文示例：`example_skye_mit.py`
- 高频问题：[SKYE_MIT_FAQ.md](SKYE_MIT_FAQ.md)
- 普通 MIT 与 User MIT 对比：[SKYE_MIT_FAQ.md](SKYE_MIT_FAQ.md) Q1/Q2
