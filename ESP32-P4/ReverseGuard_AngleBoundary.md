# 反转保护说明与 21 关节推广计划

本文档记录当前反转保护的落地逻辑、和之前版本相比的变化、在不同控制模式下如何生效，以及从当前 `M08 -> J10` 推广到 21 个关节需要补齐的工作。

## 当前结论

当前保护已经收敛为一套“运动响应状态机”框架，再按方向使用不同策略：

- `M+ / tighten / 收紧方向`：同一状态机先进入预张紧，必须看到关节角被带动超过阈值后才 armed；armed 后再判断继续拉紧、卡滞、机械限位。
- `M- / release / 放松方向`：同一状态机直接监测放线响应；如果放线很多但关节没有按释放方向回退，就触发反绕/放线异常保护。

M+ 方向当前最可行的保护思路是：

> 舵机实际 `ServoAbs(now)` 持续朝危险收紧方向运动，但磁编码器关节角 `ActualDeg` 基本不变化，就认为绳子可能正在空走、刚绷紧、卡滞或到达机械极限，需要停止继续收紧。

这套检测不强依赖某一个固定最大角。它更像“运动响应保护”：只要电机在消耗绳长，而关节没有按预期响应，就拦截继续收紧。

需要特别注意：如果开机时绳子本来是松的，舵机开始 M+ 收线时关节角可能暂时不变。这个阶段不能立刻判定为故障，否则正常“收松绳到预张紧”也会被误杀。因此 M+ 保护需要保守触发：必须同时满足“真实舵机累计运动量足够、有效运动次数足够、观察时间足够、角度净变化仍然很小”。当前建议用约 3 秒观察窗口和 8 次有效运动确认，而不是 1-2 个周期立即停。

本次串口发现也写入结论：自测启动时不能给所有 22 路写 `motorTargetRaw` 并打开全局 `DIRECT_MOTOR`，否则虽然只测 `M08`，`M09/M10/M11` 也可能被一起下发“保持目标”而误动。自测模式应只给当前 `REVERSE_GUARD_SELF_TEST_MOTOR` 下发。

当前固件中，Direct/Openloop 和 Joint/PID 两条实际下发路径都会调用同一套运动响应保护。Teleop/Algorithm 只要最终落到这两条路径之一，也会被同一套保护覆盖。

## 和最初版反转保护的变化

这里对比的是项目最开始已有的反绕/release guard 保护，不是后来讨论过的固定最大角方案。

最初版已有保护主要做的是 release 方向异常检测：

- 它关注目标角进入 release 窗口后，舵机是否 release 了很多。
- 它检查关节角是否按预期回退，或者是否反而朝错误方向前进。
- 它使用 `updateReleaseGuardState()` 状态机，累计 `releaseServoAccumCounts`、`actualReturnAccumDeg`、`forwardAnomalyCycles` 等变量。
- 它更适合防“放松/回退方向不正常”，例如舵机松了很多但关节没回退。
- 它原本不是专门用来防“继续收紧时绳子空走、绷紧、卡住、到机械限位”的。

当前版本新增/强化的是收紧方向运动响应保护：

- 它关注危险收紧方向，当前实测 `M08~M11` 都是 `M+` 收紧。
- 它不再只看目标命令，而是只累计舵机真实 `ServoAbs(now)` 朝危险方向走了多少。
- 它同时观察磁编码器 `ActualDeg` 是否响应。
- 如果舵机真实走了足够距离，但关节角基本没变，就触发 `FAULT_STALL`。
- 它可以覆盖松绳空走、绳子刚绷紧、机构卡滞、机械限位等“电机在消耗绳长但关节没动”的情况。
- 它和最初版 release guard 共存，最终都写入 `reverse_release_fault_bitmap`，所以上位机故障显示暂时共用。

两者关系可以理解为：

| 保护 | 主要方向 | 判断对象 | 防护目标 |
| --- | --- | --- | --- |
| 最初版 release guard | release/放松方向 | release 累计量、关节回退量、方向异常 | 防止放松方向反馈不合理 |
| 当前运动响应保护 | tighten/收紧方向 | 舵机真实运动量、关节角响应量 | 防止继续收紧时空走、绷紧、卡滞、到限位 |

因此当前版本不是替代最初版，而是在最初版基础上补上“收紧方向”的保护层。

当前参数位置：

`ESP32-P4/ServoBoardMain/AngleSolver.cpp`

| 参数 | 当前值 | 作用 |
| --- | ---: | --- |
| `kAngleBoundaryStallActualDeltaDeg` | `0.6f` | 窗口内关节角净变化小于该值，认为角度基本没响应 |
| `kAngleBoundaryTightenArmActualDeltaDeg` | `1.0f` | M+ 预张紧阶段，关节角按收紧方向变化超过该值后才 armed |
| `kAngleBoundaryStallServoDeltaCounts` | `1` | 舵机每次实际朝危险方向变化至少多少 counts 才累计 |
| `kAngleBoundaryStallAccumCounts` | `100` | 窗口内舵机真实累计朝危险方向运动超过多少 counts 后允许触发 |
| `kAngleBoundaryTightenPreloadMaxCounts` | `2000` | M+ 未 armed 时允许的最大预张紧空走量，超过仍无角度响应则停 |
| `kAngleBoundaryStallCycles` | `8` | 至少多少次检测到舵机实际朝危险方向运动后允许触发 |
| `kAngleBoundaryStallMinObserveMs` | `2500` | 最少观察时间，避免刚启动或松绳预张紧阶段误判 |
| `kAngleBoundaryStallWindowMs` | `3000` | 统计窗口，超过后未触发则重新开窗 |
| `kAngleBoundaryHardLimitEnable` | `false` | 固定关节角硬边界兜底，当前默认关闭 |
| `kAngleBoundaryStallRequireNearMax` | `false` | 是否只在接近最大角时启用卡滞检测，当前默认不要求 |

当前这组参数的含义是：M+ 收紧时不要太灵敏，不能因为角度短时间没动就立刻停；上电后先处于 `PRELOAD`，只有关节角按收紧方向变化超过 `1.0°` 才进入 `ARM_TIGHTEN`。armed 状态不会因为暂时没有命令而清掉，后续 M+ 会继续受保护；只有输入失效或明确 M- 放松才会解除 armed。armed 之后，如果 2.5 秒以上观察窗口内累计到 8 次有效舵机运动和 100 counts 以上的真实运动，但关节角净响应仍小于 `0.6°`，才触发 `FAULT_STALL`。如果 M+ 预张紧走到 2000 counts 仍完全看不到角度响应，则触发 `FAULT_PRELOAD`，防止松绳状态下无限收线。

## 当前已配置的关节

当前 `kAngleBoundaryGuards` 只覆盖一个手指的 4 个关节：

| 电机 | 观察关节 | 危险方向 | M+ 对角度影响 | 备注 |
| --- | --- | --- | --- | --- |
| `M08` | `J10` | `M+` 收紧 | 角度增大 | 当前重点调试对象 |
| `M09` | `J09` | `M+` 收紧 | 角度增大 | 已记录关系，待完整测试 |
| `M10` | `J08` | `M+` 收紧 | 角度增大 | 已记录关系，待完整测试 |
| `M11` | `J11` | `M+` 收紧 | 角度增大 | 已记录关系，待完整测试 |

目前表中保留了 `minDeg/maxDeg/tightServoAbs/tightActualDeg`，但主保护不靠这些固定角触发。它们主要用于以后打开固定角度兜底，或用于追踪装配数据。

## 状态机怎么判断故障

每个受保护关节维护一份运行状态：

- `windowStartActualDeg`：本窗口开始时的关节角。
- `prevServoAbs`：上一周期舵机实际绝对位置。
- `nearMaxServoAccumCounts`：窗口内舵机实际朝危险方向累计走了多少 counts。
- `nearMaxStallCycles`：窗口内有多少次检测到舵机真实朝危险方向运动。
- `windowStartMs`：窗口开始时间。

触发条件同时满足才会报 `FAULT_STALL`：

- 当前命令方向是危险收紧方向。
- 舵机实际 `ServoAbs(now)` 持续朝危险方向变化。
- 窗口内累计真实运动量达到 `kAngleBoundaryStallAccumCounts`。
- 窗口内运动次数达到 `kAngleBoundaryStallCycles`。
- 观察时间达到 `kAngleBoundaryStallMinObserveMs`。
- 关节角净变化小于 `kAngleBoundaryStallActualDeltaDeg`。

如果关节角变化超过阈值，说明关节确实在响应，状态机会 `RESET_ANGLE` 重新开窗。

如果窗口到 `kAngleBoundaryStallWindowMs` 仍未满足故障条件，状态机会 `RESET_WINDOW` 重新统计。

当前串口诊断格式：

```text
[RG GUARD] M08 J10 RUN req=1 abs=... tgt=... eff=... acc=... cyc=... angle=... winDeg=... winMs=...
```

关键字段含义：

| 字段 | 含义 |
| --- | --- |
| `req=1` | 当前命令正在朝危险收紧方向走 |
| `abs` | 当前舵机真实绝对位置 |
| `tgt` | 当前目标位置 |
| `eff` | 本周期舵机实际朝危险方向走了多少 counts |
| `acc` | 当前窗口内累计真实危险方向运动量 |
| `cyc` | 当前窗口内累计有效运动次数 |
| `angle` | 当前关节角 |
| `winDeg` | 当前角度相对窗口起点的净变化 |
| `winMs` | 当前窗口持续时间 |

## 所有模式下如何保护

### 1. Direct Motor / Openloop 模式

这是当前调试最可靠的路径。

代码入口：

- `AngleSolver.cpp`
- `sharedData->control_mode == CONTROL_MODE_DIRECT_MOTOR`
- `findAngleBoundaryGuardByMotor(ch)`

保护流程：

1. 根据电机通道找保护表，例如 `M08 -> J10`。
2. 读取 `servoData.servoAngles[ch]` 作为当前 `ServoAbs(now)`。
3. 读取 `magAngles[guardJoint]` 作为当前关节角。
4. 根据 `targetPos - ServoAbs(now)` 和 `motorPositiveAngleDir` 判断命令是否朝危险方向。
5. 调用 `updateAngleBoundaryStallGuard()`。
6. 如果触发故障，把 `targetPos` 改成当前 `ServoAbs(now)`，即保持当前位置，不继续收紧。
7. 把对应关节 bit 写入故障位图。

适用上位机：

- `openloop_motor_test_ui.py`
- 单电机 `+Step/-Step`
- 直接 `Target Abs`
- 自测宏 `REVERSE_GUARD_SELF_TEST_ENABLE`

### 2. Joint / PID 模式

代码入口：

- `AngleSolver.cpp`
- 非 `CONTROL_MODE_DIRECT_MOTOR`
- `findAngleBoundaryGuardByJoint(jointIndex)`

保护流程：

1. 根据关节号找保护表，例如 `J10 -> M08`。
2. 读取 PID 目标角 `localTargets[jointIndex]`。
3. 读取实际角 `magAngles[jointIndex]`。
4. 读取该关节对应舵机反馈 `servoData.servoAngles[jointMotorCh]`。
5. 判断目标角是否仍在朝危险方向走。
6. 调用同一个 `updateAngleBoundaryStallGuard()`。
7. 如果触发，进入 `emergency` 路径，舵机保持当前位置，不继续追目标。

适用上位机模式：

- Manual whole-hand PID。
- Teleop，如果最终写入 joint target。
- Algorithm，如果最终写入 joint target。

### 3. Teleop / Algorithm 模式

这两个模式本质上要看最后写入的是哪类命令：

- 如果写入 `joint target`，走 Joint / PID 保护。
- 如果写入 `motor direct target`，走 Direct Motor / Openloop 保护。

因此推广时不需要为 Teleop/Algorithm 单独写一套反转保护，关键是保证它们最后进入的是上述两条路径之一。

### 4. 上位机故障显示和复位

当前边界/卡滞保护和原 release guard 共用：

- `sharedData->reverse_release_fault_bitmap`
- 上报包：`PACKET_TYPE_RELEASE_FAULT = 0x08`
- 通信文件：`ESP32-P4/ServoBoardMain/UpperCommTask.cpp`

`CMD_START` 和 `CMD_RESET` 会增加：

- `reverse_release_fault_reset_token`

AngleSolver 检测到 reset token 后会清空 release guard 和 boundary guard 状态。

## 和原 release guard 的关系

当前有两类保护叠加：

| 保护 | 主要防什么 | 当前状态 |
| --- | --- | --- |
| 运动响应保护，也就是本文重点 | M+ 收紧时，舵机继续走但关节角不响应 | 当前主策略，用于防拉断、卡滞、到限位后继续拉 |
| release guard | M- 放松时，release 很多但关节没回退，或反馈方向异常 | 保留原状态机，用于防松弛、脱槽、反绕 |

二者都会写入 `reverse_release_fault_bitmap`，所以上位机显示可以先共用故障位。后续如果负责人需要区分故障原因，可以再扩展成不同故障码。

### M+ 和 M- 的分工

当前这根手指实测为 `M+` 收紧，因此：

- `M+` 时走同一个 `updateAngleBoundaryStallGuard()`，但先经历 `PRELOAD -> ARM_TIGHTEN`，armed 后才判断绷紧/卡滞/机械限位。
- `M-` 时也走同一个 `updateAngleBoundaryStallGuard()`，但不需要 M+ 的 armed 阶段，直接判断放线后关节是否按释放方向回退。
- 已配置到 `AngleBoundaryGuardConfig` 的关节，旧 release guard 不再作为主判断路径，避免两套状态机同时判断同一关节。
- 如果后续某个关节不是 `M+` 收紧，需要在 `AngleBoundaryGuardConfig` 中正确配置方向，不能直接照抄当前 M08 的方向。

### 松绳起步为什么容易误判

如果原来绳是松的，再给 `M+`，一开始舵机确实在收线，但关节角可能完全不变。这个现象有两种可能：

- 正常情况：绳子还没收紧，只是在消除松弛行程。
- 危险情况：已经卡住、绕错、脱槽、到机械限位，继续 M+ 会越拉越危险。

仅靠“舵机动、角度不动”无法立刻区分这两种情况，所以不能太灵敏。当前建议先保守处理：约 3 秒窗口内观察，如果舵机累计 M+ 运动超过阈值、有效运动次数达到 8 次、角度仍小于 `0.6°`，再触发故障。后续如果要允许更长的自动收松绳，需要新增一个“预张紧状态机”：在电流/负载未升高、角度未响应时，只允许有限 counts 的慢速收线；超过预张紧行程仍无响应才转入故障。

### 为什么保护后会出现“回拉”

之前串口中出现过类似：

```text
abs=7475 tgt=7478
```

这里的 `abs` 不是写死的，是当前实时读到的 `ServoAbs(now)`；`tgt` 也不是写死的，是当前目标位置。旧逻辑在触发保护时会把目标设成“故障瞬间的 abs”，但下一周期真实 `abs` 可能已经滑动了几个 counts，于是会出现 `abs` 和 `tgt` 有小差值。如果这个差值方向刚好是收紧方向，看起来就像保护后又回拉了一下。

是否需要保留回拉逻辑：当前不建议保留自动回拉。原因是我们还没有可靠区分“松弛需要补一点”和“已经危险不能再拉”，自动回拉可能把已经紧的绳继续拉紧。更安全的策略是：保护触发后停止继续下发运动命令，等待人工确认；如果需要恢复，只允许人工或上位机明确发 `M-` 小步松绳，或者后续设计一个单独的、限速限距的 recovery 流程。

## 推广到 21 个关节需要做的事

### A. 每个关节必须实测的数据

对每个要保护的关节，至少记录：

| 字段 | 示例 | 说明 |
| --- | --- | --- |
| `motorIndex` | `8` | 舵机通道 Mxx |
| `jointIndex` | `10` | 观察的磁编码器关节 Jxx |
| `dangerDir` | `M+` 或 `M-` | 哪个方向会继续收紧/危险 |
| `motorPositiveAngleDir` | `1` 或 `-1` | 舵机 abs 增加时，关节角是增大还是减小 |
| `tightServoAbs` | `1704` | 绳开始绷紧附近的舵机位置，主要用于记录 |
| `tightActualDeg` | `-42.6` | 绳开始绷紧附近的关节角，主要用于记录 |
| `safeMinDeg/safeMaxDeg` | 可选 | 固定角度兜底用，主保护不强依赖 |

如果某个关节由多个舵机耦合驱动，需要额外记录“主保护电机”和“联动电机”，不能简单一关节一舵机照抄。

### B. 固件里要改的位置

1. `ESP32-P4/ServoBoardMain/AngleSolver.cpp`

需要扩展：

```cpp
static const AngleBoundaryGuardConfig kAngleBoundaryGuards[] = {
    {1, jointIndex, motorIndex, minDeg, maxDeg, motorPositiveAngleDir, tightServoAbs, tightActualDeg},
};
```

这是最核心的保护映射表。21 个关节要保护，就要在这里补齐 21 条或更多条配置。

2. `ESP32-P4/ServoBoardMain/SystemTask.cpp`

需要确认：

- `motorMap[]` 中每个 `Mxx` 对应哪个 bus、哪个 servo ID。
- `jointMap[]` 中每个 `Jxx` 对应哪个主舵机。
- 如果装配后更换 bus/id，这里必须同步。

3. `ESP32-P4/ServoBoardMain/AngleSolver.cpp` 参数区

后续根据更多关节测试结果调：

- `kAngleBoundaryStallActualDeltaDeg`
- `kAngleBoundaryStallAccumCounts`
- `kAngleBoundaryStallCycles`
- `kAngleBoundaryStallMinObserveMs`
- `kAngleBoundaryStallWindowMs`

建议先全局共用一套保守参数；如果不同手指差异很大，再把这些参数下放到每条 `AngleBoundaryGuardConfig` 中，做成每关节独立阈值。

4. `ESP32-P4/ServoBoardMain/UpperCommTask.cpp`

当前故障上报共用 `PACKET_TYPE_RELEASE_FAULT = 0x08`。

如果后续要区分：

- release fault
- stall fault
- hard angle fault
- encoder invalid fault

就需要扩展协议包或增加故障原因 bitmap。

5. `ESP32-P4/desktop/protocol.py`

如果扩展协议，需要同步解析新的故障原因。

6. `ESP32-P4/desktop/openloop_motor_test_ui.py`

需要补：

- 21 个关节的测试预设。
- 每个 Mxx 自动显示对应 Jxx 的 `ActualDeg`。
- 显示 `ReverseFault`、`fault reason`、`acc/cyc/window`。
- 每个电机的安全步长和最大单次移动限制。

7. 文档和测试记录表

每个关节都要有一份记录：

- 初始姿态。
- M+ 是否收紧。
- M- 是否收紧。
- 角度响应方向。
- 绳松时空走多少 counts。
- 触发保护时的 `acc/cyc/angle/winDeg/winMs`。

### C. 推广测试顺序

建议按下面顺序做，不要一次打开 21 个：

1. 每次只启用一个 `AngleBoundaryGuardConfig`。
2. 用 openloop 单电机测试，不先用 PID。
3. 先确认方向：M+ 时角度增大还是减小，危险方向是哪边。
4. 再确认松绳空走：舵机走多少 counts 角度才开始响应。
5. 再确认接近绷紧/机械限位时：舵机继续走但角度是否停住。
6. 记录触发时 `acc/cyc/angle/winDeg/winMs`。
7. 每个手指单独稳定后，再启用整根手指。
8. 所有手指稳定后，再启用 whole-hand PID / teleop / algorithm。

## 当前需要注意的问题

1. 松绳起步会触发是预期风险，不是纯 bug。因为保护看到的是“舵机在收绳、关节没动”。当前用 3 秒、8 次有效运动、100 counts 累计量来降低误判。如果产品希望允许更长的自动收松绳，就需要增加“张紧前允许空走距离”或“先进入预张紧流程”的状态机。

2. 当前主策略偏安全，宁愿早停也不持续收紧。调试时可以反向 `M-` 退出危险方向，但 `M-` 仍要受原 release guard 约束，不能无限放线。

3. 21 关节推广前，不建议把自测宏一直开着。自测宏只用于单关节验证，测完要关回 `0`。如果自测宏打开，固件必须只给 `REVERSE_GUARD_SELF_TEST_MOTOR` 下发，不能再给 22 路全部写目标。

4. 如果 `ServoOnline=0` 或编码器角无效，保护依据不可靠，应优先进入停机/保持，而不是继续运动。

5. 当前固定角度兜底默认关闭。等 21 个关节安全角都实测稳定后，可以考虑再打开作为第二层保护。
