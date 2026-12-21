# 力传感器清零（EtherCAT SDO）

对应 FXPlatform 界面：**EtherCAT SDO → Write SDO**。

| 字段 | 值 | 说明 |
|---|---|---|
| master | `0` / `1` | 0 = 左臂 (Arm0)，1 = 右臂 (Arm1) |
| slave | `8` | 两条臂相同 |
| index (hex) | `0x2021` | 两条臂相同 |
| subindex (hex) | `0x2E` | 两条臂相同 |
| 类型 | `int32` | 两条臂相同 |
| value | `0x100` | 清零指令，两条臂相同 |

SDK 接口：

```python
robot.config_sdo_write_int32(master, 8, "0x2021", "0x2E", 0x100)
```

## 文件

| 文件 | 作用 |
|---|---|
| `zero_force_sensor.py` | Python 实现：连接控制器（默认 `6.6.7.190`），对指定臂下发清零 SDO |
| `zero_force_sensor.sh` | Shell 封装：自动查找 Python 3 并调用上面的 py 文件 |

## 用法

```bash
# 双臂都清零（先 master 0 左臂，再 master 1 右臂）
./zero_force_sensor.sh
# 或
python zero_force_sensor.py

# 只清左臂 (master 0)
./zero_force_sensor.sh 0        # 或 left
# 只清右臂 (master 1)
./zero_force_sensor.sh 1        # 或 right

# 指定控制器 IP
./zero_force_sensor.sh --ip 6.6.7.190
```

Windows 下用 Git Bash 运行 `.sh`；也可以直接运行 `python zero_force_sensor.py ...`。
如果 SDK 不在默认路径，设置环境变量 `GENTO_SDK_ROOT` 指向包含 `PYTHON_SDK/GentoRobot.py` 的目录。

## 输出与返回码

- 每成功一条臂打印 `[OK] ...`；最终打印 `[DONE] Force sensor zeroing completed.`
- 退出码：`0` 全部成功；`1` 连接失败；`2` 至少一条臂写入失败。

## 说明

- 该操作只发送 SDO 清零指令，不下发任何运动指令，机械臂保持当前状态。
- 清零后传感器反馈（`ROBOT_RT.m_ARMS[i].m_ARM_OUT.m_ARM_FBK_Flange_FTSensor` / `flange_force`）的零点会以当前受力为基准；清零时应确保末端无外力/空载。
