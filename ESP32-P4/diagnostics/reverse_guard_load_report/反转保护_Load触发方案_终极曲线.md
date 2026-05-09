# 反转保护 Load 触发方案：基于终极曲线

日期：2026-05-02

数据文件：`终极曲线.csv`

## 结论

这组数据把反转保护的真实过程跑出来了：

```text
正常松绳
-> 松完后继续放线/空转风险
-> 绳子在舵机轮上反向缠绕
-> 反向缠绕后再次绷紧，开始反向拉关节
```

反转保护真正要防的是第三、四段，尤其不能等到第四段已经重新绷紧才停。

这次数据说明：

```text
Load 不能只理解成“绳张力”。
在松完后继续放线阶段，关节角几乎不动，但 Load 仍然很高。
所以反转保护不能写成“Load 低就停”。
更合理的是“Load 仍处于运动负载状态 + ServoAbs 继续放线 + ActualDeg 不再跟随”。
```

## 三段模型

### P1 正常松绳

M- 放线时，关节角正常跟随，说明绳子还在有效控制关节。

表现：

```text
ServoAbs 持续朝 M- 方向变化
ActualDeg 同步朝释放方向变化
Load 较高
```

这段不能触发保护。

### P2 松完后继续放线/空转风险

关节已经到释放端，继续 M- 时关节角几乎不动。

表现：

```text
ServoAbs 继续朝 M- 方向变化
ActualDeg 基本不变
Load 仍然不低，平均约 209
```

这段就是最应该触发反转保护的位置。

### P3 反向缠绕重新拉动关节

如果 P2 没有停，舵机继续 M-，绳子可能开始在舵机轮上反向卷绕，关节角会反向回到另一侧。

表现：

```text
ServoAbs 继续朝 M- 方向变化
ActualDeg 反而朝相反方向大幅变化
Load 仍有明显运动负载
```

这已经是危险段，应该作为强故障立即停。

### P4 反绕后绷紧/接近损坏区

反向缠绕后，绳子又被拉紧，关节到另一侧极限，Load 继续升高。

表现：

```text
ActualDeg 又基本不动
ServoAbs 仍继续 M-
Load 重新升高，最高达到 412
```

这段已经接近损坏区，不能把保护触发点放到这里。

## 终极曲线阶段统计

| 阶段 | 行号 | 时长 s | ServoAbs 起止 | ΔAbs | ActualDeg 起止 | ΔDeg | Load 均值 | Load 范围 | LoadFilt 均值 | 说明 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| P0 起始延迟/未响应 | 14-33 | 0.68 | 11679 -> 11186 | -493 | -67.874 -> -67.983 | -0.109 | 218.20 | 48~300 | 209.82 | 起始死区，不能误触发 |
| P1 正常松绳关节跟随 | 34-64 | 1.10 | 11147 -> 10121 | -1026 | -69.016 -> -140.537 | -71.521 | 278.58 | 220~304 | 279.55 | 正常释放 |
| P2 松完后继续放线/空转风险 | 65-1214 | 56.10 | 10064 -> -26574 | -36638 | -141.086 -> -140.933 | 0.153 | 209.03 | 0~316 | 209.41 | 最佳保护触发段 |
| P3 反向缠绕重新拉动关节 | 1215-1275 | 4.23 | -26593 -> -28054 | -1461 | -140.933 -> -68.027 | 72.906 | 138.82 | 32~220 | 128.46 | 已经反绕并拉动关节 |
| P4 反绕后绷紧/接近损坏区 | 1276-1353 | 5.54 | -28120 -> -30010 | -1890 | -68.071 -> -67.566 | 0.505 | 246.10 | 72~412 | 235.73 | 危险绷紧区 |
| P5 目标饱和后静止保持 | 1354-1572 | 37.38 | -30044 -> -30048 | -4 | -67.566 -> -67.588 | -0.022 | 200.77 | 192~224 | 201.00 | 已饱和，不能作为正常控制依据 |

## 为什么不能只靠 Load 低触发

之前“Load 低表示松弛”的理解不适合这组终极曲线。

关键证据：

```text
P2 松完后继续放线阶段：
  ServoAbs 继续走了 36638 counts
  ActualDeg 只变了 0.153°
  Load 均值仍然是 209
```

也就是说：

```text
绳已经不再有效带动关节时，Load 不一定低。
```

原因可能包括：

```text
舵机自身运动负载
线轮摩擦
绳在轮槽/结构中的摩擦
反向缠绕前的乱线阻力
速度和控制输出造成的负载反馈
```

因此 Load 的正确用法不是：

```text
Load 低 -> 触发反转保护
```

而应该是：

```text
Load 仍然处于运动负载状态
+ ServoAbs 继续朝 M- 放线
+ ActualDeg 不再跟随
=> 说明电机还在做功，但关节没有被有效释放
=> 继续放线有反向缠绕风险
```

## 触发条件设计

### 先决条件：必须先观察到正常松绳

起始 P0 阶段也会出现“ServoAbs 在动但角度暂时不动”，如果直接触发，会误判。

所以必须先建立一个状态：

```text
release_has_followed = true
```

满足条件：

```text
当前命令方向是 M-
ServoAbs 已经朝 M- 累计变化
ActualDeg 在释放方向累计变化 >= 5°~10°
```

只有本次 M- 已经出现过正常关节跟随，才允许进入反转保护判定。

### 主触发：松完后继续放线

推荐触发条件：

```text
release_has_followed == true
当前命令方向是 M-
ServoAbs 在窗口内继续朝 M- 变化 >= 500 counts
ActualDeg 在窗口内变化 <= 1.0°
LoadFilt 窗口均值 >= load_active_threshold
持续 600~1000 ms
=> FAULT_REVERSE_WIND_RISK
```

根据本次数据，推荐初始参数：

```text
window_ms = 800
release_window_abs_counts = 500
angle_no_follow_eps_deg = 1.0
load_active_threshold = 120
release_arm_angle_deg = 5~10
```

解释：

```text
P2 阶段 LoadFilt 均值约 209，远高于 120。
P1 正常松绳阶段虽然 Load 更高，但 ActualDeg 正在快速跟随，所以不会触发。
P0 起始未响应阶段虽然也可能 Load 高，但 release_has_followed 还没置位，所以不会触发。
```

### 强触发：反向缠绕已经开始

如果错过 P2，P3 会表现为关节角反向大幅运动。

推荐强触发条件：

```text
当前命令方向是 M-
ServoAbs 仍朝 M- 变化
ActualDeg 朝收紧方向/反方向变化 >= 3°~5°
LoadFilt >= load_active_threshold
=> 立即触发 FAULT_REVERSE_WINDING
```

这条是补救，不是理想触发点。

### 紧急触发：反绕后再次绷紧

P4 阶段 Load 最高到 412，关节又不动，说明已经进入硬绷紧/极限风险。

推荐紧急条件：

```text
当前命令方向是 M-
ServoAbs 继续变化
ActualDeg 基本不动
LoadFilt >= load_high_threshold
=> 立即急停
```

根据本次数据，初始参数可取：

```text
load_high_threshold = 300
```

但这只是最后兜底，不能依赖它作为主要保护。

## 推荐状态机

```text
IDLE
  未进入 M- 放线。

RELEASE_OBSERVE
  检测到 M-，开始观察。

RELEASE_FOLLOWED
  本次 M- 已经让 ActualDeg 正常跟随 >= 5~10°。
  只有进入这个状态后，才允许判定“松完后继续放线”。

NO_FOLLOW_ACTIVE_LOAD
  ServoAbs 继续 M-，ActualDeg 不再跟随，Load 仍处于运动负载。
  持续窗口满足后触发保护。

FAULT_REVERSE_WIND_RISK
  判断继续 M- 有反向缠绕风险。
  禁止继续 M-，只允许慢速 M+ 恢复。

FAULT_REVERSE_WINDING
  已观察到 ActualDeg 反向运动，说明反向缠绕可能已经发生。
  立即停止 M-。
```

## 固件判定伪代码

```cpp
if (cmdDir == RELEASE_M_MINUS && servoAbsDelta < -absMinForWindow) {
    if (!releaseHasFollowed) {
        if (actualReleaseAccumDeg >= releaseArmAngleDeg) {
            releaseHasFollowed = true;
        }
        return NO_FAULT;
    }

    bool angleNotFollowing = fabsf(windowActualDeltaDeg) <= angleNoFollowEpsDeg;
    bool activeLoad = windowLoadFiltAvg >= loadActiveThreshold;
    bool enoughRelease = -windowServoAbsDelta >= releaseWindowAbsCounts;

    if (enoughRelease && angleNotFollowing && activeLoad && windowMs >= observeMs) {
        return FAULT_REVERSE_WIND_RISK;
    }

    bool reverseAngleMove = windowActualDeltaDeg >= reverseAngleFaultDeg;
    if (enoughRelease && reverseAngleMove && activeLoad) {
        return FAULT_REVERSE_WINDING;
    }

    bool hardTension = windowLoadFiltAvg >= loadHighThreshold;
    if (enoughRelease && angleNotFollowing && hardTension) {
        return FAULT_REVERSE_HARD_TENSION;
    }
}
```

## 最终建议

这份终极曲线证明：反转保护应该在 P2 触发。

也就是：

```text
已经正常松过绳
+ 舵机继续 M- 放线
+ 关节角不再跟随
+ Load 仍然处于明显运动负载
=> 立即停 M-，防止进入反向缠绕
```

不要等到：

```text
ActualDeg 反向大幅变化
或者 Load 冲到 300~400
```

因为那时已经进入 P3/P4，绳可能已经反向缠绕并重新绷紧了。

