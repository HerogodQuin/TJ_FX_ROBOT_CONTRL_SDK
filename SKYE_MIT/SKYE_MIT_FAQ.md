# Skye MIT 高频问题（Q&A）

配套教程：[SKYE_MIT_TUTORIAL.md](SKYE_MIT_TUTORIAL.md)

---

## Q1. 普通 MIT 和 User MIT 有什么区别？

一句话：

> 普通 MIT 只给 K/D，SDK 自动补“当前位姿、零速度、重力力矩”；
> User MIT 的 `pos / vel / tor / K / D` 全部由用户提供，SDK 不补。

| 项目 | 普通 MIT | User MIT |
|---|---|---|
| 接口 | `switch_to_mit_mode(arm, timeout, K, D)` | `switch_to_user_mit_mode(arm, timeout, pos, vel, tor, K, D)` |
| L1 状态 | `FX_STATE_MIT = 12` | `FX_STATE_USER_MIT = 13` |
| 控制器状态字 | `ARM_STATE_MIT = 4` | `ARM_STATE_USER_MIT = 5` |
| 进入时 `q_des` | 当前关节位置 | 用户传入 |
| 进入时 `qdot_des` | 0 | 用户传入 |
| 进入时 `tau_ff` | 当前重力补偿力矩 | 用户传入 |
| 过渡状态 | `TRANS_TO_MIT (104)` | `TRANS_TO_USER_MIT (105)` |
| 定位 | 控制器托底，适合快速进入/保持 | 用户全权负责，适合自定义 MIT 律 |

---

## Q2. 为什么普通 MIT 能用的参数，User MIT 会掉下来？

因为两个是**不同的控制器状态**，不是同一个算法换了个入口。

- SDK 两边发的都是同一个 35-float 包：`pos[7] + vel[7] + tor[7] + k[7] + d[7]`；
- 普通 MIT 状态（4）里，控制器还有一层内部补偿/处理，进入时还会自动填当前位姿、零速度、重力力矩；
- User MIT 状态（5）里，控制器把这组参数当成“用户自己算好的 MIT 指令”，不再帮忙补重力/PD；
- 所以同样的数字，在两种状态下产生的**关节力矩不同**。普通 MIT 能撑住，不代表 User MIT 也能撑住。

结论：普通 MIT 的参数不能直接复用到 User MIT。User MIT 需要自己把重力前馈、K/D、符号和单位配对。

---

## Q3. 在普通 MIT 下也能调用 `runtime_set_joint_mit_cmd` 传 User MIT 的参数，为什么不算 User MIT？

`runtime_set_joint_mit_cmd` 只是更新“当前状态下的 MIT 参考”，它不会改变状态。

- 当前是普通 MIT（12），传完还是普通 MIT；
- 当前是 User MIT（13），传完才是 User MIT 的参考；
- 状态由 `switch_to_mit_mode` / `switch_to_user_mit_mode` 决定，不由传参的格式决定。

---

## Q4. 应该用哪个？

| 需求 | 推荐 |
|---|---|
| 快速进入 MIT、保持当前姿态、不想自己算重力 | 普通 MIT |
| 外部控制器自己做 MIT 律、轨迹跟踪、阻抗/力控 | User MIT |
| 末端有负载、需要精确重力补偿 | 两者都要先设置好工具负载参数；User MIT 还需要自己把重力前馈算对 |
| 第一次上机验证 | 普通 MIT，低增益、小幅度 |

---

## Q5. 能不能从普通 MIT 直接切到 User MIT？

不能。两个状态之间必须经过 `IDLE`：

```text
普通 MIT -> switch_to_idle -> switch_to_user_mit_mode
User MIT -> switch_to_idle -> switch_to_mit_mode
```

直接切换会返回 `FUNC_RET_INVALID_CONDITION (-6)`。

---

## Q6. User MIT 的 K/D 能不能直接抄普通 MIT 的？

不建议。原因见 Q2：

- 普通 MIT 有控制器内部补偿，K/D 的实际作用可能被混合；
- User MIT 更接近“用户全权负责”，同样的 K/D 数值不一定产生同样的刚度；
- 建议 User MIT 从低增益重新整定，先确认重力前馈方向正确，再逐步加 K/D。

---

## Q7. User MIT 切入时 `pos/vel/tor` 怎么给？

最安全的做法：

```python
q0    = 当前关节位置
tau_g = 当前重力补偿力矩

robot.switch_to_user_mit_mode(
    arm, 3000,
    q0, [0.0] * 7, tau_g,
    K_ENTRY, D_ENTRY
)
```

- `pos` 用切换瞬间的反馈位置；
- `vel` 全 0；
- `tor` 用切换瞬间的重力补偿力矩；
- K/D 先小，再在 1 s 内线性爬升。

---

## Q8. 为什么 User MIT 切入后“直接就掉”？

如果已经确认 `tor` 传了重力、并且随姿态更新，优先查状态语义，而不是继续怀疑重力：

1. 普通 MIT 的内部补偿在 User MIT 里没有，同样的 K/D 可能不足以单独撑住；
2. `tor` 的符号/单位/关节顺序与控制器不一致（例如普通 MIT 按度、User MIT 按弧度，或力矩符号相反）；
3. 切入时 `pos` 不是当前实际位置，或 `vel` 不为 0；
4. `tor` 虽然给了，但用的是进入瞬间的旧值，没有随姿态更新；
5. 控制器报错（`state.cur = 100`）导致卸力，不是参数问题。

先确认是“力矩不够掉”还是“报错掉”，再调参数。不要直接把普通 MIT 的 K/D 当成 User MIT 的 K/D 使用。

---

## Q9. 普通 MIT 和 User MIT 都支持哪些对象？

只支持左右 7 轴手臂：

- `FX_OBJ_ARM0`（左臂）
- `FX_OBJ_ARM1`（右臂）

Skye 的躯干、头部、升降不支持 MIT，调用会返回 `FUNC_RET_INVALID_OBJ (-9)`。

---

## Q10. 指令周期和看门狗是多少？

- 建议 2 ms（500 Hz）发送一次 `runtime_set_joint_mit_cmd`；
- 超过约 10 ms 没有收到 MIT 指令，控制器会把当前位置设为目标位置，手臂停在原地；
- 这不是轨迹保护，不能替代急停。
