# RE200B热释电传感器开发工程

Arduino UNO + Arduino framework + PlatformIO工程。当前默认固件是阶段A动态基线双向运动检测器，只读取A2，不控制超声波、电机、LED、蜂鸣器或OLED。

热释电传感器不能直接测量距离。本实验研究手掌距离变化引起的红外响应变化；A2 ADC 原始值不能解释为实际距离，也不能据其大小判断手掌远近。

## 阶段A快速开始

```powershell
pio run -e stage_a_uno
pio run -e stage_a_uno --target upload
pio device monitor --baud 115200
```

串口命令：`h`帮助，`p`单次状态，`c`重新标定，`1`～`6`选择实验组，`g`开始运动并记录，`e`到达终点并立即停止记录。

`src/main.cpp` 当前只调用阶段A程序。阶段A操作见[阶段A检测程序使用说明.md](阶段A检测程序使用说明.md)；旧距离变化实验程序保存在 `src/test.cpp`，但目前不参与构建和执行。
