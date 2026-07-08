# RE200B + 超声波人体检测：先实现概率融合，再尝试 BOCPD

## 1. 任务目标

课程中人体检测部分的核心目标不是让 RE200B 精确测距，而是让小车在行进前方具备行人检测、停车警示和安全避让能力。

最终目标分解为：

1. **人体检测**：前方 1 m 范围内能够检测到行人，左右敏感范围不小于 ±30°。
2. **停车警示**：检测到前方有人后，小车应立即停止或先减速再停止，并给出灯光或蜂鸣警示。
3. **靠近避让**：如果行人继续靠近，小车需要保持安全距离。若允许倒退，则小车低速后退；若不允许倒退，则保持停车并强警示。
4. **恢复前进**：行人离开后，小车等待短暂确认时间，再保持原方向继续前进。

本方案采用：

> RE200B + LM358 判断“前方是否有人体红外变化”，超声波判断“距离和靠近趋势”，Arduino 用概率融合和状态机完成控制。

---

## 2. 传感器分工

### 2.1 RE200B + LM358

RE200B 输出不是稳定的“有人高电平”，而是人体红外变化引起的模拟波形。它的作用是判断：

```text
前方视场内是否出现人体热变化
```

它不能可靠判断距离，也不能保证人静止时一直有强信号。

当前实测现象：

```text
人靠近时：电压先降后升
人远离时：电压先升后降
```

这说明可以从 PIR 波形中提取“靠近 / 远离”的趋势，但这个趋势必须结合超声波距离使用，不能单独决定倒退。

### 2.2 超声波

超声波负责：

```text
1. 当前前方距离 distance_cm
2. 是否小于 1 m
3. 是否小于 0.5~0.6 m
4. 距离是否持续减小，即目标是否靠近
```

最终倒退避让主要依赖超声波，而不是 RE200B。

---

## 3. 第一阶段：先实现简化概率融合

第一阶段不直接上 BOCPD，而是先实现一个轻量、可调、容易在 Arduino 上运行的概率融合逻辑。

核心变量：

```text
P_human      前方有人概率
P_approach   前方目标正在靠近的概率
```

这两个概率不需要严格建模成复杂贝叶斯网络，可以先用“证据累积 + 衰减”的方式实现。

---

## 4. PIR 信号处理

### 4.1 原始采样

Arduino 从 A2 读取 LM358 第二级输出：

```cpp
int x = analogRead(A2);
```

静止状态下，A2 应在 500 左右，对应 LM358 输出约 2.5 V。

### 4.2 基准与变化量

定义：

```cpp
float y  = x - baseline;
float dy = y - y_last;
```

其中：

```text
y   表示当前电压相对静止基准的偏离
dy  表示当前变化率
```

### 4.3 PIR 强度分数

使用幅度和变化率共同判断：

```cpp
pir_score = abs(y) + k * abs(dy);
```

推荐初值：

```cpp
k = 2.0 ~ 3.0
```

原因：

1. 只看 `abs(y)`，响应可能较慢。
2. 加上 `abs(dy)` 后，对人靠近、横向移动、快速进入视场更敏感。
3. PIR 波形可能正负都有，不能只判断大于某个固定电压。

### 4.4 baseline 更新原则

baseline 只能在“当前认为无人”时慢速更新：

```cpp
if (P_human < 0.35) {
    baseline = 0.998 * baseline + 0.002 * x;
}
```

不要在人已经进入视场时快速更新 baseline，否则会把人体信号当成新的背景，导致检测消失。

---

## 5. PIR 靠近 / 远离波形识别

根据实测：

```text
靠近：先负峰，再正峰
远离：先正峰，再负峰
```

可以用一个短时间窗口记录波形符号变化。

### 5.1 阈值定义

```cpp
NEG_TH = -35;
POS_TH = 35;
WINDOW_MS = 800;
```

具体数值要根据串口绘图器实测调整。

### 5.2 波形事件

```text
如果先检测到 y < NEG_TH，随后在 WINDOW_MS 内检测到 y > POS_TH：
    pir_approach = true

如果先检测到 y > POS_TH，随后在 WINDOW_MS 内检测到 y < NEG_TH：
    pir_leave = true
```

注意：

1. 这个方向是根据当前实测标定的。
2. 如果更换透镜、传感器方向或电路极性，可能需要重新标定。
3. PIR 靠近事件只作为概率证据，不直接触发倒退。

---

## 6. 超声波信号处理

### 6.1 距离滤波

超声波每次测距容易有跳点，建议每轮测 3~5 次，取中值：

```cpp
distance_cm = median(d1, d2, d3, d4, d5);
```

### 6.2 距离变化趋势

```cpp
float dd = distance_cm - last_distance_cm;
```

判断：

```text
dd < -3 cm，连续 3 次：目标正在靠近

dd > 3 cm，连续 3 次：目标正在远离
```

不要用一次距离变化直接判断，因为超声波会跳变。

### 6.3 距离区间

建议初始阈值：

```text
distance_cm > 120 cm    安全距离
80~120 cm               预警距离
50~80 cm                停车距离
<50~60 cm               危险距离，考虑倒退或强警示
```

---

## 7. 简化贝叶斯式概率融合

### 7.1 使用 log-odds

为了让概率更新稳定，可以维护两个 log-odds：

```cpp
float L_human = 0;
float L_approach = 0;
```

再用 sigmoid 转换成概率：

```cpp
P_human = 1.0 / (1.0 + exp(-L_human));
P_approach = 1.0 / (1.0 + exp(-L_approach));
```

如果 Arduino UNO 上觉得 `exp()` 太慢，可以不转概率，直接用 `L_human` 和 `L_approach` 阈值控制。

例如：

```text
P = 0.4 对应 L ≈ -0.41
P = 0.65 对应 L ≈ 0.62
P = 0.8 对应 L ≈ 1.39
```

### 7.2 P_human 证据设计

每一轮根据观测生成 evidence_human：

```text
PIR score 超过阈值          +1.2
超声波距离 < 120 cm         +0.5
超声波距离 < 100 cm         +0.8
超声波距离 < 80 cm          +1.0
PIR 出现远离波形             -0.8
PIR 长时间安静且距离 >120 cm -0.3
```

更新：

```cpp
L_human = 0.92 * L_human + evidence_human;
```

其中 `0.92` 是记忆衰减系数。它让概率不会因为一个噪声点瞬间跳变，也不会永远保持触发。

### 7.3 P_approach 证据设计

```text
PIR 先降后升                 +1.0
超声波距离持续减小            +1.5
超声波距离 < 80 cm            +0.8
超声波距离 < 60 cm            +1.2
PIR 先升后降                 -1.0
超声波距离持续增大            -1.5
```

更新：

```cpp
L_approach = 0.88 * L_approach + evidence_approach;
```

`L_approach` 的衰减可以比 `L_human` 略快，因为靠近趋势应该及时更新。

---

## 8. 控制状态机

建议使用 5 个状态。

```cpp
enum State {
    NORMAL_FORWARD,
    WARNING_SLOW,
    STOP_FOR_PERSON,
    BACK_OFF,
    WAIT_CLEAR
};
```

### 8.1 NORMAL_FORWARD：正常前进

条件：

```text
P_human < 0.4
并且 distance_cm > 120 cm
```

动作：

```text
正常低速前进
警示灯关闭或慢闪
```

### 8.2 WARNING_SLOW：减速预警

触发条件：

```text
P_human > 0.4
或者 pir_score 明显超过预警阈值
```

动作：

```text
小车减速到正常 PWM 的 40%~60%
警示灯慢闪
蜂鸣器短响
```

目的：

```text
不要等到完全确认有人才刹车。先减速，给后续停车留时间。
```

### 8.3 STOP_FOR_PERSON：停车警示

触发条件：

```text
P_human > 0.65
并且 distance_cm < 100 cm
```

动作：

```text
停车
警示灯快闪
蜂鸣器报警
```

### 8.4 BACK_OFF：低速倒退

触发条件：

```text
P_human > 0.65
P_approach > 0.6
并且 distance_cm < 55~60 cm
```

更保守的触发条件：

```text
distance_cm < 50 cm
```

动作：

```text
低速倒退
PWM 为正常前进的 30%~40%
每次倒退 0.3~0.5 秒
倒退后停止并重新测距
```

停止倒退条件：

```text
distance_cm > 85~100 cm
```

安全注意：

```text
如果小车没有后方传感器，倒退必须低速、短时间、分段执行。
```

### 8.5 WAIT_CLEAR：等待安全

进入条件：

```text
刚刚停车或倒退完成
```

恢复前进条件：

```text
P_human < 0.35
并且 distance_cm > 100 cm
持续 0.5~1 秒
```

动作：

```text
保持停止或慢闪
确认安全后继续前进
```

---

## 9. 总控制伪代码

```cpp
loop() {
    // 1. 读取 PIR
    x = analogRead(A2);
    y = x - baseline;
    dy = y - y_last;
    pir_score = abs(y) + 2.5 * abs(dy);

    // 2. 识别 PIR 波形方向
    pir_motion = pir_score > PIR_THRESHOLD;
    pir_approach = detectNegativeThenPositive(y);
    pir_leave = detectPositiveThenNegative(y);

    // 3. 读取并滤波超声波
    distance_cm = readUltrasonicMedian();
    dd = distance_cm - last_distance_cm;
    us_approach = checkConsecutive(dd < -3);
    us_leave = checkConsecutive(dd > 3);

    // 4. 更新 P_human
    evidence_human = 0;
    if (pir_motion) evidence_human += 1.2;
    if (distance_cm < 120) evidence_human += 0.5;
    if (distance_cm < 100) evidence_human += 0.8;
    if (distance_cm < 80) evidence_human += 1.0;
    if (pir_leave) evidence_human -= 0.8;
    if (!pir_motion && distance_cm > 120) evidence_human -= 0.3;
    L_human = 0.92 * L_human + evidence_human;

    // 5. 更新 P_approach
    evidence_approach = 0;
    if (pir_approach) evidence_approach += 1.0;
    if (us_approach) evidence_approach += 1.5;
    if (distance_cm < 80) evidence_approach += 0.8;
    if (distance_cm < 60) evidence_approach += 1.2;
    if (pir_leave) evidence_approach -= 1.0;
    if (us_leave) evidence_approach -= 1.5;
    L_approach = 0.88 * L_approach + evidence_approach;

    // 6. baseline 只在低风险时更新
    if (L_human < -0.4) {
        baseline = 0.998 * baseline + 0.002 * x;
    }

    // 7. 状态机控制
    switch (state) {
        case NORMAL_FORWARD:
            if (L_human > -0.4) state = WARNING_SLOW;
            else forwardNormal();
            break;

        case WARNING_SLOW:
            forwardSlow();
            warningSlow();
            if (L_human > 0.62 && distance_cm < 100) state = STOP_FOR_PERSON;
            if (L_human < -0.6 && distance_cm > 120) state = NORMAL_FORWARD;
            break;

        case STOP_FOR_PERSON:
            stopCar();
            warningStrong();
            if (L_human > 0.62 && L_approach > 0.4 && distance_cm < 55) state = BACK_OFF;
            if (L_human < -0.6 && distance_cm > 100) state = WAIT_CLEAR;
            break;

        case BACK_OFF:
            backwardSlowShortPulse();
            warningStrong();
            if (distance_cm > 85) state = WAIT_CLEAR;
            break;

        case WAIT_CLEAR:
            stopCar();
            warningSlow();
            if (L_human < -0.6 && distance_cm > 100 for 0.5~1s) state = NORMAL_FORWARD;
            break;
    }

    y_last = y;
    last_distance_cm = distance_cm;
}
```

---

## 10. 第二阶段：尝试引入 BOCPD

第一阶段跑通后，再尝试 BOCPD。BOCPD 不建议一开始就作为主控制逻辑，因为：

1. Arduino UNO 计算资源有限。
2. 参数调试比阈值和状态机复杂。
3. BOCPD 只能检测统计分布突变，不能直接判断距离。
4. 倒退避让仍然必须依赖超声波。

因此 BOCPD 的定位应该是：

```text
辅助判断“PIR 信号是否发生异常变化 / 有人进入视场”
```

而不是：

```text
直接决定停车或倒退
```

---

## 11. BOCPD 输入信号选择

建议先只对一个一维信号做 BOCPD：

```text
z_t = pir_score
```

或者更稳一点：

```text
z_t = normalized_pir_score = (pir_score - mean_idle) / std_idle
```

也可以后续尝试多信号融合：

```text
z_t = w1 * normalized_pir_score + w2 * normalized_abs_dy + w3 * normalized_distance_approach
```

第一版不要太复杂，优先使用 `pir_score`。

---

## 12. BOCPD 的离线验证流程

先在电脑上用串口记录数据：

```text
time_ms
A2
baseline
y
dy
pir_score
distance_cm
state
人工标签：无人 / 人靠近 / 人远离 / 马达干扰
```

采集场景：

1. 无人静止 30 s。
2. 马达空转无人 30 s。
3. 人在 1 m 前横向经过 10 次。
4. 人从 1.5 m 靠近到 0.5 m 10 次。
5. 人从 0.5 m 远离到 1.5 m 10 次。
6. 小车正常前进遇到人。

离线目标：

```text
BOCPD 在人进入视场时给出高 changepoint probability。
无人和马达干扰时不要频繁触发。
```

---

## 13. BOCPD 简化嵌入方案

完整 BOCPD 会维护 run length 分布，Arduino UNO 上实现比较重。可以先做轻量版本：

### 13.1 窗口统计近似变点

维护两个窗口：

```text
past_window     过去一段时间的 pir_score
recent_window   最近一段时间的 pir_score
```

计算：

```text
change_score = |mean_recent - mean_past| / (std_past + epsilon)
```

如果：

```text
change_score > threshold
```

则认为有变点。

它不是严格 BOCPD，但非常容易上车验证。

### 13.2 BOCPD 输出如何接入概率融合

把 BOCPD 或近似变点输出作为一个证据项：

```cpp
if (bocpd_change_prob > 0.6) {
    evidence_human += 1.0;
}

if (bocpd_change_prob > 0.8 && pir_score > PIR_THRESHOLD) {
    evidence_human += 1.5;
}
```

不要让 BOCPD 单独控制电机。

最终仍然需要：

```text
P_human + distance_cm + P_approach + state machine
```

---

## 14. 对比指标

比较第一阶段和 BOCPD 阶段：

| 指标 | 含义 |
|---|---|
| TP | 人出现时成功检测 |
| FP | 无人或马达干扰时误触发 |
| Delay | 人出现到减速 / 停车的时间 |
| Stop distance | 停车时与人的距离 |
| Back-off success | 人靠近时是否保持 >0.5 m 安全距离 |
| Recovery time | 人离开后恢复前进的时间 |

BOCPD 只有在以下结果更好时才保留：

```text
误触发不增加太多，同时检测延迟更低，或者人出现时更稳定触发。
```

---

## 15. 推荐实施顺序

### Step 1：先跑通基础串口输出

输出：

```text
A2, baseline, y, dy, pir_score, distance_cm
```

目标：确认 PIR 和超声波数据都稳定。

### Step 2：加入 PIR 波形方向识别

输出：

```text
pir_approach, pir_leave
```

验证：

```text
靠近确实多数为先降后升；远离确实多数为先升后降。
```

### Step 3：加入 P_human 和 P_approach

输出：

```text
L_human, L_approach, state
```

目标：无人时低，人靠近时升高，人离开后下降。

### Step 4：加入状态机控制

先不倒退，只做：

```text
正常前进 -> 减速 -> 停车 -> 等待 -> 前进
```

确认安全后再加入倒退。

### Step 5：加入低速倒退

倒退必须：

```text
低速、短时间、分段、重新测距
```

### Step 6：记录数据并离线测试 BOCPD

先不要直接控制电机，只观察 BOCPD 触发效果。

### Step 7：把 BOCPD 作为 evidence_human 的辅助项

如果 BOCPD 确实能降低漏检或延迟，再接入最终控制。

---

## 16. 最终结论

最终控制逻辑应分两阶段完成：

### 第一阶段

```text
RE200B 波形特征 + 超声波距离趋势 + 简化贝叶斯概率融合 + 状态机控制
```

实现：

```text
正常前进 -> 减速预警 -> 停车警示 -> 低速倒退 -> 等待安全 -> 继续前进
```

### 第二阶段

在第一阶段稳定运行后，再引入 BOCPD 或窗口变点检测：

```text
BOCPD 只作为“人出现变点”的辅助证据，不直接控制电机。
```

最终原则：

> PIR 判断“像不像人”，超声波判断“离得多近、是否靠近”，概率滤波让判断更稳定，状态机保证小车动作安全，BOCPD 只作为后续增强模块。
