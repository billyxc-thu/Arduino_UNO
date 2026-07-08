# Motor State Machine Description

本文档总结 `src/motor.cpp` 中的小车电机状态机行为。状态名采用当前 OLED/串口显示使用的短名：

| 程序枚举 | 显示名 | 含义 |
|---|---|---|
| `STARTUP_WAIT` | `STARTUP` | 上电等待 PIR 标定 |
| `CRUISE_FORWARD` | `CRUISE` | 正常前进 |
| `PEDESTRIAN_STOP` | `STOP` | 行人威胁停车 |
| `PEDESTRIAN_RETREAT` | `RETREAT` | 行人威胁下短时后退 |
| `PARKED` | `PARKED` | 停车完成或前方墙体过近 |
| `SENSOR_FAULT_STOP` | `FAULT` | 传感器故障停车，当前默认禁用 |

## 1. 硬件与基础动作

电机控制使用四个独立车轮通道：

| 车轮 | IN1 | IN2 | PWM | 方向反相 |
|---|---:|---:|---:|---|
| 左前 `LF` | D2 | D4 | D3 | 是 |
| 左后 `LR` | D7 | D8 | D5 | 否 |
| 右前 `RF` | D12 | D13 | D11 | 是 |
| 右后 `RR` | D10 | D9 | D6 | 否 |

保留给传感器的引脚：

| 引脚 | 用途 |
|---|---|
| A0 | 超声波 40 kHz 发射 |
| A1 | 超声波回波输入 |
| A2 | PIR 模拟输入 |

D9/D10 只作为方向控制引脚使用，不使用 Timer1 PWM，因为 Timer1 已由超声波模块占用。

基础动作：

- `stopAllMotors()`：四轮 PWM 为 0，方向引脚全部拉低。
- `driveForward()`：四轮以独立前进速度前进，当前均为 `80`。
- `driveBackward(level)`：四轮按后退等级缩放后反向运行。

## 2. 传感器与滤波输入

`motorUpdate()` 每次运行时会先调用 `pirUpdate()`，然后更新：

- `debugInfo.pirReady`：PIR 是否完成启动标定。
- `debugInfo.pirThreat`：是否存在靠近威胁。
- `debugInfo.waveStatus`：超声波本次测距是否有效。
- `debugInfo.rawDistanceCm`：超声波原始距离。
- `debugInfo.filteredDistanceCm`：3 点窗口滤波后的距离。

超声波测距在 PIR 标定完成后才启用，测距间隔为 `60 ms`。

距离滤波规则：

- 1 个样本：直接使用该样本。
- 2 个样本：取平均值。
- 3 个样本：取中值。

停车确认规则：

- 停车区间：`30 cm <= distance <= 50 cm`
- 连续确认次数：`3`
- PIR 当前状态必须为 `IDLE`

## 3. 状态响应

### STARTUP

对应枚举：`STARTUP_WAIT`

动作：

- 电机停止。
- 后退等级清零为 `NONE`。
- 等待 PIR 完成 5 秒静态标定。

进入条件：

- `motorBegin()` 初始化后默认进入。
- 运行中如果 PIR 变为未就绪，也会回到该状态。

退出条件：

- `pirReady()` 为真后进入 `CRUISE`。

状态转移：

```text
STARTUP --PIR calibration complete--> CRUISE
```

### CRUISE

对应枚举：`CRUISE_FORWARD`

动作：

- 四轮正常前进。
- 当前四轮前进 PWM 均为 `80`。

保持时持续检查：

- PIR 靠近威胁。
- 超声波停车区间。
- 前方墙体过近。
- 传感器故障，当前默认禁用。

退出条件：

| 条件 | 下一个状态 |
|---|---|
| `debugInfo.pirThreat == true` | `STOP` |
| 距离连续 3 次处于 `30~50 cm`，且 PIR 为 `IDLE` | `PARKED` |
| 有效距离 `< 30 cm` | `PARKED` |
| 超声波连续超时达到故障阈值且故障检测启用 | `FAULT` |

状态转移：

```text
CRUISE --PIR approach threat--> STOP
CRUISE --parking band confirmed--> PARKED
CRUISE --wall too close--> PARKED
CRUISE --ultrasonic timeout fault--> FAULT
```

### STOP

对应枚举：`PEDESTRIAN_STOP`

动作：

- 四轮立即停止。
- 后退等级清零为 `NONE`。
- 进入后至少保持 `300 ms`。

保持期间优先检查：

- 传感器故障。
- 是否已经满足停车区间。
- 是否已达到最小停车保持时间。

退出条件：

| 条件 | 下一个状态 |
|---|---|
| 传感器故障成立 | `FAULT` |
| 停车区间确认，且 PIR 当前为 `IDLE` | `PARKED` |
| 保持 300 ms 后 PIR 威胁仍存在，且距离支持后退 | `RETREAT` |
| PIR 威胁解除，但前方墙体过近 | `PARKED` |
| PIR 威胁解除，距离未过近 | `CRUISE` |

注意：

- 如果 PIR 威胁仍存在但没有有效超声波距离，或距离不在后退危险范围内，状态会继续保持 `STOP`。
- 当前代码不会因为 `STOP` 状态自动绕行，只会停止、判断是否短时后退、或恢复前进。

状态转移：

```text
STOP --pedestrian inside retreat range--> RETREAT
STOP --PIR threat cleared--> CRUISE
STOP --parking band while stopped--> PARKED
STOP --front wall too close after threat--> PARKED
STOP --ultrasonic timeout fault--> FAULT
```

### RETREAT

对应枚举：`PEDESTRIAN_RETREAT`

动作：

- 四轮后退。
- 后退速度由 `RetreatLevel` 决定。
- 进入时调用 `pirNotifyMotorChange(true)`，用于通知 PIR 当前有电机切换瞬态。

后退等级选择：

| 距离条件 | 等级 | PWM 比例 | 持续时间 |
|---|---|---:|---:|
| `distance < 50 cm` | `URGENT` | 120% | 800 ms |
| `distance < 70 cm` | `NORMAL` | 100% | 600 ms |
| `distance < 100 cm` | `SLOW` | 75% | 400 ms |
| 无 PIR 威胁、无有效距离、或距离 `>= 100 cm` | `NONE` | 0% | 不进入后退 |

后退基础 PWM：

| 车轮 | 基础后退 PWM |
|---|---:|
| LF | 80 |
| LR | 80 |
| RF | 80 |
| RR | 80 |

退出条件：

- 对应后退等级的持续时间结束后，回到 `STOP`。

状态转移：

```text
RETREAT --retreat pulse complete--> STOP
```

### PARKED

对应枚举：`PARKED`

动作：

- 四轮停止。
- 后退等级清零为 `NONE`。

进入条件：

- 正常前进时，距离连续 3 次处于 `30~50 cm`，且 PIR 当前为 `IDLE`。
- 正常前进时，有效距离 `< 30 cm`。
- 行人停车状态下，停车区间确认且 PIR 当前为 `IDLE`。
- 行人威胁解除后，前方墙体仍然过近。

退出条件：

- 当前代码没有自动退出逻辑。

状态转移：

```text
PARKED --no automatic transition--> PARKED
```

### FAULT

对应枚举：`SENSOR_FAULT_STOP`

动作：

- 四轮停止。
- 后退等级清零为 `NONE`。

进入条件：

- `ENABLE_SENSOR_FAULT_STOP == true`
- 且超声波连续 timeout 次数达到 `SENSOR_FAULT_TIMEOUT_COUNT`

当前配置：

```cpp
ENABLE_SENSOR_FAULT_STOP = false
SENSOR_FAULT_TIMEOUT_COUNT = 25
```

因此当前实验中该状态理论存在，但默认不会因超声波 timeout 自动触发。

退出条件：

- 当前代码没有自动退出逻辑。

状态转移：

```text
FAULT --no automatic transition--> FAULT
```

## 4. 总体状态图

```text
STARTUP
  |
  | PIR ready
  v
CRUISE
  |-- PIR threat ----------------------> STOP
  |-- parking confirmed ---------------> PARKED
  |-- wall too close -------------------> PARKED
  |-- sensor fault, currently disabled -> FAULT

STOP
  |-- retreat needed -------------------> RETREAT
  |-- threat cleared -------------------> CRUISE
  |-- parking confirmed ----------------> PARKED
  |-- wall too close -------------------> PARKED
  |-- sensor fault, currently disabled -> FAULT

RETREAT
  |-- retreat time elapsed -------------> STOP

PARKED
  |-- no automatic transition ----------> PARKED

FAULT
  |-- no automatic transition ----------> FAULT
```

## 5. 关键参数汇总

| 参数 | 当前值 | 作用 |
|---|---:|---|
| 前进 PWM | 80 | 四轮正常前进速度 |
| 后退基础 PWM | 80 | 四轮后退基础速度 |
| `PEDESTRIAN_VERY_CLOSE_CM` | 50 cm | 小于该距离触发 `URGENT` 后退 |
| `PEDESTRIAN_CLOSE_CM` | 70 cm | 小于该距离触发 `NORMAL` 后退 |
| `PEDESTRIAN_DANGER_CM` | 100 cm | 小于该距离触发 `SLOW` 后退 |
| `PARKING_MIN_CM` | 30 cm | 停车距离下限 |
| `PARKING_MAX_CM` | 50 cm | 停车距离上限 |
| `PARKING_CONFIRM_COUNT` | 3 | 停车区间连续确认次数 |
| `WAVE_MEASUREMENT_INTERVAL_MS` | 60 ms | motor 状态机内超声波测距间隔 |
| `PEDESTRIAN_STOP_HOLD_MS` | 300 ms | 行人威胁停车最短保持时间 |
| `RETREAT_SLOW_TIME_MS` | 400 ms | 慢速后退时间 |
| `RETREAT_NORMAL_TIME_MS` | 600 ms | 正常后退时间 |
| `RETREAT_URGENT_TIME_MS` | 800 ms | 紧急后退时间 |
| `ENABLE_SENSOR_FAULT_STOP` | false | 是否启用超声波故障停车 |
| `SENSOR_FAULT_TIMEOUT_COUNT` | 25 | 故障停车 timeout 次数阈值 |

## 6. 串口调试输出

状态切换时输出：

```text
Motor state: <state>, reason=<reason>
```

周期调试输出间隔为 `300 ms`，格式包含：

- 当前状态
- 当前后退等级
- 超声波状态
- 原始距离
- 滤波距离
- PIR ready
- PIR threat
- 四轮 PWM
- 超声波 timeout 计数
- 停车确认计数
- 最近一次状态切换原因

后退状态进入时会额外输出：

```text
Motor retreat: level=<level>, duration_ms=<duration>, pwm=<lf>,<lr>,<rf>,<rr>
```
