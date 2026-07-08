# RE200B 阶段A波形采集程序使用说明

## 1. 程序用途

当前程序用于采集真实人体以慢、中、快三档速度靠近和远离时A2上的PIR基础波形，并同时保留算法给出的方向判断。程序不记录目标距离或目标运动时长；三档速度由实验人员按统一规则执行。

程序仅执行 `analogRead(A2)`，不会配置或控制A0、A1、A3、A4、A5、超声波、电机、LED、蜂鸣器或OLED。

## 2. 六组实验

| 命令 | 实验组 | 人员动作 |
| --- | --- | --- |
| `1` | `APPROACH_SLOW` | 人体慢速靠近 |
| `2` | `APPROACH_MEDIUM` | 人体中速靠近 |
| `3` | `APPROACH_FAST` | 人体快速靠近 |
| `4` | `DEPART_SLOW` | 人体慢速远离 |
| `5` | `DEPART_MEDIUM` | 人体中速远离 |
| `6` | `DEPART_FAST` | 人体快速远离 |

程序不限制每组重复次数。同一组再次输入 `g` 时，`Trial` 自动加1；建议每组至少重复3次。

`SLOW`、`MEDIUM`、`FAST` 是相对速度档位，不对应具体距离或秒数。正式采集时应让同一受试者清楚地区分慢速、正常速度和快速，并在所有轮次中尽量保持执行标准一致。

## 3. 编译、上传和自动保存

```powershell
pio run -e stage_a_uno
pio run -e stage_a_uno --target upload
pio device monitor -e stage_a_uno
```

串口波特率为115200。`platformio.ini` 已配置：

```ini
monitor_filters = log2file
```

因此，通过上述PlatformIO命令或PlatformIO串口监视器打开串口后，接收到的全部内容会自动保存在工作区：

```text
logs/device-monitor-YYMMDD-HHMMSS.log
```

每次重新打开串口监视器都会创建新的日志文件。不要使用不带日志功能的其他串口终端进行正式采集，否则数据只会显示在屏幕上而不会自动写入工作区。

## 4. 开机标定

烧录或复位后，保持传感器视场内没有手掌、人员或其他热源移动。程序进行5秒空场标定；如果原始ADC跨度超过80，会自动重新标定。

看到以下信息后才可开始：

```text
[CAL] 标定完成。
[READY] 请选择实验组1~6，然后输入g开始记录。
```

## 5. 每轮操作流程

1. 人体在预先统一的位置准备，并保持环境中没有其他人员移动。
2. 输入组号 `1`～`6`，终端显示 `[GROUP_SELECTED]`。
3. 输入 `g`，同时立即开始运动；程序从收到 `g` 时开始记录和计时。
4. 按目标时间匀速到达终点。
5. 完成本轮动作时立即输入 `e`；程序立即停止记录并输出本轮汇总。
6. 看到 `[RECORD_END]` 和 `[READY_NEXT]` 后，本轮结束。
7. 重复当前组可直接再次输入 `g`；切换实验则先输入新的组号。

## 6. 串口命令

| 命令 | 功能 |
| --- | --- |
| `h` | 显示帮助 |
| `p` | 输出当前状态和阈值 |
| `c` | 重新进行5秒空场标定 |
| `1`～`6` | 选择六个实验组之一 |
| `g` | 开始一轮记录并立即开始运动计时 |
| `e` | 标记到达终点，立即停止并汇总本轮记录 |

旧版的 `v`、`0`、`f` 和 `x` 不再使用。CSV只在实验记录期间自动输出，空闲时不会持续刷屏。

程序收到 `g` 时会清除空闲期间遗留的检测状态。只有从 `g` 到 `e` 之间的采样会输出为 `DATA,` 数据表行；收到 `e` 后立即停止输出数据表。启动说明和标定结果仍属于串口诊断信息，不是波形数据行。

## 7. 数据结构

每个采样点以 `DATA,` 开头，每50 ms输出一次：

```text
DATA,group,trial,target_direction,target_speed,sample_ms,
raw,voltage,baseline,y,dy,abs_y,abs_dy,energy,amp_on,
amp_off,dy_on,dy_off,motion,strong,candidates,quiet_count,span,
predicted_direction,pair_ms,neg_peak,pos_peak
```

关键字段：

- `group`、`trial`：实验组及该组轮次，可直接用于拆分日志。
- `target_direction`：人工选择的 `APPROACH` 或 `DEPART` 方向标签。
- `target_speed`：人工选择的 `SLOW`、`MEDIUM` 或 `FAST` 速度档位。
- `sample_ms`：从程序收到 `g` 算起的相对采样时间，仅用于还原波形时间轴，不代表预设运动时长。
- `raw`、`voltage`：A2原始ADC值和估算电压。
- `baseline`、`y`：动态基线及相对基线的有符号波形。
- `dy`：相邻采样点变化量。
- `motion`：检测器是否认为存在运动。
- `predicted_direction`：算法判断的 `APPROACH`、`DEPART`或`UNKNOWN`。

每轮还会输出三个边界标记：

```text
[RECORD_BEGIN]
[MOVE_END]
[RECORD_END]
```

`[RECORD_END]`包含采样数、算法方向、方向是否匹配、运动事件数及本轮ADC统计值。后续处理时，以 `DATA,` 开头的行作为逐点数据，以三个边界标记核对每轮完整性。

## 8. 异常处理

- 若选错组或动作失败，输入 `e` 结束本轮，并在后续分析时剔除该轮。
- 输入 `g` 后即可用 `e` 标记到达终点并停止记录。
- 正在记录时不能切换组或重新标定。
- 如果串口监视器被关闭、USB断开或UNO复位，本轮日志可能不完整，应重新采集。
- 每次正式实验后保留整个 `logs` 文件夹，后续可由脚本自动拆分、绘图和统计。
