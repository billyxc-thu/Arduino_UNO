#include <Arduino.h>
#include "programs.h"

namespace
{
// 本程序只读取 A2。不要在这里配置 A0、A1、A3、A4、A5 或任何电机接口。
const uint8_t PIR_PIN = A2;

// 实测静止基线约为525～540；关闭阈值需高于基线并低于开启阈值。
const uint16_t PIR_ON_THRESHOLD = 600;
const uint16_t PIR_OFF_THRESHOLD = 560;
const uint8_t CONFIRM_SAMPLE_COUNT = 3;

const uint32_t SAMPLE_PERIOD_MS = 100UL;
const uint32_t REPORT_PERIOD_MS = 500UL;

enum class Experiment : uint8_t
{
  NONE,
  STATIC_CONTROL,
  APPROACH,
  DEPART,
  SPEED_SLOW,
  SPEED_MEDIUM,
  SPEED_FAST,
  DELTA_10,
  DELTA_20,
  DELTA_40
};

enum class PendingMenu : uint8_t
{
  NONE,
  DIRECTION,
  SPEED,
  DISTANCE_CHANGE
};

enum class Direction : uint8_t
{
  STILL,
  APPROACH,
  DEPART
};

// 固定长度记录：当前每个实验每轮只使用第 0 段。
struct SegmentRecord
{
  bool started;
  bool ended;
  bool manualStableConfirmed;
  bool triggered;
  bool firstTriggerKnown;
  bool triggerOpen;
  bool recoveryKnown;
  bool waitingForRecovery;
  uint32_t startMs;
  uint32_t endMs;
  uint32_t firstTriggerDelayMs;
  uint32_t triggerOpenStartMs;
  uint32_t accumulatedTriggerMs;
  uint32_t recoveryMs;
  uint32_t sampleCount;
  uint32_t adcSum;
  uint16_t triggerCount;
  uint16_t adcMin;
  uint16_t adcMax;
};

Experiment experiment = Experiment::NONE;
PendingMenu pendingMenu = PendingMenu::NONE;
SegmentRecord records[1];
uint8_t guideStep = 0;
int8_t recordingSegment = -1;
bool roundAborted = false;

uint16_t pirAdc = 0;
bool pirDetected = false;
uint8_t highCount = 0;
uint8_t lowCount = 0;
uint32_t detectionStartMs = 0;
uint32_t lastSampleMs = 0;
uint32_t lastReportMs = 0;
bool verboseRealtime = false;       // 默认关闭长行实时流，避免操作提示被刷屏。
bool staticCountdownComplete = false;
int8_t lastStaticCountdownSecond = -1;

void clearRecord(SegmentRecord &record)
{
  record.started = false;
  record.ended = false;
  record.manualStableConfirmed = false;
  record.triggered = false;
  record.firstTriggerKnown = false;
  record.triggerOpen = false;
  record.recoveryKnown = false;
  record.waitingForRecovery = false;
  record.startMs = 0;
  record.endMs = 0;
  record.firstTriggerDelayMs = 0;
  record.triggerOpenStartMs = 0;
  record.accumulatedTriggerMs = 0;
  record.recoveryMs = 0;
  record.sampleCount = 0;
  record.adcSum = 0;
  record.triggerCount = 0;
  record.adcMin = 1023;
  record.adcMax = 0;
}

void resetRound()
{
  clearRecord(records[0]);
  recordingSegment = -1;
  roundAborted = false;
  guideStep = 0;
  staticCountdownComplete = false;
  lastStaticCountdownSecond = -1;
}

uint8_t segmentCountForExperiment()
{
  return 1;
}

uint8_t startDistance(uint8_t segment)
{
  switch (experiment)
  {
  case Experiment::STATIC_CONTROL: return 30;
  case Experiment::APPROACH:
  case Experiment::SPEED_SLOW:
  case Experiment::SPEED_MEDIUM:
  case Experiment::SPEED_FAST:
  case Experiment::DELTA_40: return 50;
  case Experiment::DEPART: return 10;
  case Experiment::DELTA_10: return 35;
  case Experiment::DELTA_20: return 40;
  default: return 0;
  }
}

uint8_t endDistance(uint8_t segment)
{
  switch (experiment)
  {
  case Experiment::STATIC_CONTROL: return 30;
  case Experiment::APPROACH:
  case Experiment::SPEED_SLOW:
  case Experiment::SPEED_MEDIUM:
  case Experiment::SPEED_FAST:
  case Experiment::DELTA_40: return 10;
  case Experiment::DEPART: return 50;
  case Experiment::DELTA_10: return 25;
  case Experiment::DELTA_20: return 20;
  default: return 0;
  }
}

uint8_t deltaDistance(uint8_t segment)
{
  const uint8_t start = startDistance(segment);
  const uint8_t end = endDistance(segment);
  return start > end ? start - end : end - start;
}

uint32_t targetTimeMs(uint8_t segment)
{
  (void)segment;
  switch (experiment)
  {
  case Experiment::STATIC_CONTROL: return 10000UL;
  case Experiment::APPROACH:
  case Experiment::DEPART:
  case Experiment::SPEED_MEDIUM:
  case Experiment::DELTA_40: return 4000UL;
  case Experiment::SPEED_SLOW: return 6000UL;
  case Experiment::SPEED_FAST:
  case Experiment::DELTA_20: return 2000UL;
  case Experiment::DELTA_10: return 1000UL;
  default: return 0;
  }
}

Direction configuredDirection()
{
  if (experiment == Experiment::STATIC_CONTROL)
    return Direction::STILL;
  if (experiment == Experiment::DEPART)
    return Direction::DEPART;
  return Direction::APPROACH;
}

void printExperimentName()
{
  switch (experiment)
  {
  case Experiment::STATIC_CONTROL: Serial.print(F("静止对照")); break;
  case Experiment::APPROACH: Serial.print(F("手掌靠近")); break;
  case Experiment::DEPART: Serial.print(F("手掌远离")); break;
  case Experiment::SPEED_SLOW: Serial.print(F("慢速靠近")); break;
  case Experiment::SPEED_MEDIUM: Serial.print(F("中速靠近")); break;
  case Experiment::SPEED_FAST: Serial.print(F("快速靠近")); break;
  case Experiment::DELTA_10: Serial.print(F("距离变化量10cm")); break;
  case Experiment::DELTA_20: Serial.print(F("距离变化量20cm")); break;
  case Experiment::DELTA_40: Serial.print(F("距离变化量40cm")); break;
  default: Serial.print(F("未选择")); break;
  }
}

void printDirection()
{
  if (experiment == Experiment::NONE)
  {
    Serial.print(F("N/A"));
    return;
  }
  switch (configuredDirection())
  {
  case Direction::STILL: Serial.print(F("STILL")); break;
  case Direction::APPROACH: Serial.print(F("APPROACH")); break;
  case Direction::DEPART: Serial.print(F("DEPART")); break;
  }
}

uint8_t displaySegment()
{
  return 0;
}

void printAction()
{
  if (roundAborted)
    Serial.print(F("ABORTED"));
  else if (recordingSegment >= 0)
    Serial.print(experiment == Experiment::STATIC_CONTROL ? F("STILL") : F("MOVING"));
  else if (records[displaySegment()].ended)
    Serial.print(F("STOPPED"));
  else if (experiment == Experiment::NONE)
    Serial.print(F("NONE"));
  else
    Serial.print(F("READY"));
}

void printSetupChecklist()
{
  Serial.println(F("\n========== 实验布置 =========="));
  Serial.println(F("1. 将小车牢固固定在桌面上，使热释电传感器垂直朝上。"));
  Serial.println(F("2. 在传感器旁竖直放置直尺，标出10、20、30、40、50 cm。"));
  Serial.println(F("3. 手掌掌心朝下，与传感器表面大致平行，并始终位于正上方。"));
  Serial.println(F("4. 只移动手掌和前臂；身体尽量不要靠近传感器。"));
  Serial.println(F("5. 不要挥动手指，不要左右摆动手掌。"));
  Serial.println(F("6. 每次输入g前，用示波器肉眼确认A2波形已经稳定。"));
  Serial.println(F("7. 手掌不要接触传感器，建议最低位置为10 cm。"));
  Serial.println(F("重要：A2是红外响应信号，不是距离；ADC大小不能解释为远近。"));
}

void printPendingMenu()
{
  switch (pendingMenu)
  {
  case PendingMenu::DIRECTION:
    Serial.println(F("子菜单：输入 a=50→10 cm靠近，d=10→50 cm远离。"));
    break;
  case PendingMenu::SPEED:
    Serial.println(F("子菜单：输入 l=慢速6秒，m=中速4秒，f=快速2秒。"));
    break;
  case PendingMenu::DISTANCE_CHANGE:
    Serial.println(F("子菜单：输入 a=35→25 cm，b=40→20 cm，c=50→10 cm。"));
    break;
  default: break;
  }
}

void printHelp()
{
  Serial.println(F("\n========== 串口命令 =========="));
  Serial.println(F("h=帮助  0=静止对照  1=靠近/远离  2=不同速度"));
  Serial.println(F("3=不同距离变化量"));
  Serial.println(F("n=下一步  g=开始记录/移动  e=停止记录/移动"));
  Serial.println(F("r=重置本轮  s=本轮统计  x=中止本轮"));
  Serial.println(F("p=单次状态  v=详细实时流开/关（默认关闭）"));
  Serial.println(F("命令不区分大小写；回车、换行和空格会被忽略。"));
  printPendingMenu();
}

void printGuideStep()
{
  if (experiment == Experiment::NONE)
  {
    printPendingMenu();
    return;
  }

  Serial.print(F("\n[操作提示] "));
  switch (guideStep)
  {
  case 0:
    Serial.print(F("将手掌水平放在正上方"));
    Serial.print(startDistance(0));
    Serial.println(F(" cm处；完成后输入n。"));
    break;
  case 1:
    Serial.println(F("保持静止，用示波器确认A2波形稳定；确认后输入n。"));
    break;
  case 2:
    Serial.println(F("输入g开始本轮记录。"));
    break;
  case 3:
    if (experiment == Experiment::STATIC_CONTROL)
      Serial.println(F("手掌完全静止，观察10秒倒计时；显示“可以继续步骤”后输入e。"));
    else
    {
      Serial.print(F("保持水平并沿竖直方向移动到"));
      Serial.print(endDistance(0));
      Serial.print(F(" cm，目标用时约"));
      Serial.print(targetTimeMs(0) / 1000UL);
      Serial.println(F("秒；到达后立即输入e。"));
    }
    break;
  case 4:
    if (experiment == Experiment::STATIC_CONTROL)
      Serial.println(F("输入s查看结果。本实验共重复3轮，下一轮先输入r。"));
    else
      Serial.println(F("在终点完全静止5秒，观察是否恢复IDLE；完成后输入n。"));
    break;
  case 5:
    Serial.println(F("输入s查看结果。本子实验共重复3轮，下一轮先输入r。"));
    break;
  default:
    Serial.println(F("本轮提示已结束。输入s查看结果，或输入r开始下一轮。"));
    break;
  }
}

void selectExperiment(Experiment selected)
{
  experiment = selected;
  pendingMenu = PendingMenu::NONE;
  resetRound();
  Serial.print(F("\n========== 已选择："));
  printExperimentName();
  Serial.println(F(" =========="));
  Serial.print(F("预设标签：Direction="));
  printDirection();
  Serial.print(F(" | Start="));
  Serial.print(startDistance(0));
  Serial.print(F(" cm | End="));
  Serial.print(endDistance(0));
  Serial.print(F(" cm | Delta="));
  Serial.print(deltaDistance(0));
  Serial.print(F(" cm | TargetTime="));
  Serial.print(targetTimeMs(0));
  Serial.println(F(" ms"));
  if (selected == Experiment::DELTA_10 || selected == Experiment::DELTA_20 ||
      selected == Experiment::DELTA_40)
    Serial.println(F("三组按约10 cm/s设定目标时间，以便尽量保持移动速度相同。"));
  printGuideStep();
}

void applyManualStableConfirmation(uint32_t nowMs)
{
  // g 表示实验人员已通过示波器确认波形稳定；清除绝对阈值留下的旧状态。
  for (uint8_t i = 0; i < 1; ++i)
  {
    SegmentRecord &previous = records[i];
    if (previous.waitingForRecovery && !previous.recoveryKnown)
    {
      previous.recoveryKnown = true;
      previous.waitingForRecovery = false;
      previous.recoveryMs = static_cast<uint32_t>(nowMs - previous.endMs);
    }
  }
  pirDetected = false;
  highCount = 0;
  lowCount = 0;
  detectionStartMs = nowMs;
}

void beginSegment(uint8_t segment, uint32_t nowMs)
{
  applyManualStableConfirmation(nowMs);
  SegmentRecord &record = records[segment];
  clearRecord(record);
  record.started = true;
  record.startMs = nowMs;
  record.manualStableConfirmed = true;
  recordingSegment = static_cast<int8_t>(segment);

  if (experiment == Experiment::STATIC_CONTROL && segment == 0)
  {
    staticCountdownComplete = false;
    lastStaticCountdownSecond = -1;
  }

  Serial.print(F("[MARK] g | 段="));
  Serial.print(segment + 1);
  Serial.print(F(" | Time="));
  Serial.print(nowMs);
  Serial.println(F(" ms"));
  Serial.println(F("[确认] 已按示波器人工稳定确认开始本段，并清除旧触发状态。"));
}

void endCurrentSegment(uint32_t nowMs)
{
  if (recordingSegment < 0)
  {
    Serial.println(F("当前没有正在记录的段，请先输入g。"));
    return;
  }

  SegmentRecord &record = records[recordingSegment];
  record.ended = true;
  record.endMs = nowMs;
  if (record.triggerOpen)
  {
    record.accumulatedTriggerMs += static_cast<uint32_t>(nowMs - record.triggerOpenStartMs);
    record.triggerOpen = false;
  }
  if (pirDetected)
    record.waitingForRecovery = true;
  else
  {
    record.recoveryKnown = true;
    record.recoveryMs = 0;
  }

  Serial.print(F("[MARK] e | 段="));
  Serial.print(recordingSegment + 1);
  Serial.print(F(" | Time="));
  Serial.print(nowMs);
  Serial.print(F(" ms | ActualMoveTime="));
  Serial.print(static_cast<uint32_t>(record.endMs - record.startMs));
  Serial.println(F(" ms"));
  recordingSegment = -1;
}

void handleDetectedTransition(uint32_t nowMs)
{
  if (recordingSegment < 0)
    return;

  SegmentRecord &record = records[recordingSegment];
  if (!record.triggered)
  {
    record.triggered = true;
    record.firstTriggerKnown = true;
    record.firstTriggerDelayMs = static_cast<uint32_t>(nowMs - record.startMs);
  }
  ++record.triggerCount;
  record.triggerOpen = true;
  record.triggerOpenStartMs = nowMs;
}

void handleIdleTransition(uint32_t nowMs)
{
  if (recordingSegment >= 0)
  {
    SegmentRecord &record = records[recordingSegment];
    if (record.triggerOpen)
    {
      record.accumulatedTriggerMs += static_cast<uint32_t>(nowMs - record.triggerOpenStartMs);
      record.triggerOpen = false;
    }
  }

  // e 之后继续观察，记录第一次恢复 IDLE 的时间。
  for (uint8_t i = 0; i < 1; ++i)
  {
    SegmentRecord &record = records[i];
    if (record.waitingForRecovery && !record.recoveryKnown)
    {
      record.recoveryKnown = true;
      record.waitingForRecovery = false;
      record.recoveryMs = static_cast<uint32_t>(nowMs - record.endMs);
    }
  }
}

void updatePirState(uint32_t nowMs)
{
  if (!pirDetected)
  {
    lowCount = 0;
    if (pirAdc > PIR_ON_THRESHOLD)
    {
      if (highCount < CONFIRM_SAMPLE_COUNT)
        ++highCount;
    }
    else
      highCount = 0;

    if (highCount >= CONFIRM_SAMPLE_COUNT)
    {
      pirDetected = true;
      highCount = 0;
      detectionStartMs = nowMs;
      handleDetectedTransition(nowMs);
      Serial.print(F("[EVENT] DETECTED | Time="));
      Serial.print(nowMs);
      Serial.println(F(" ms"));
    }
  }
  else
  {
    highCount = 0;
    if (pirAdc < PIR_OFF_THRESHOLD)
    {
      if (lowCount < CONFIRM_SAMPLE_COUNT)
        ++lowCount;
    }
    else
      lowCount = 0;

    if (lowCount >= CONFIRM_SAMPLE_COUNT)
    {
      const uint32_t duration = static_cast<uint32_t>(nowMs - detectionStartMs);
      pirDetected = false;
      lowCount = 0;
      handleIdleTransition(nowMs);
      Serial.print(F("[EVENT] IDLE | Time="));
      Serial.print(nowMs);
      Serial.print(F(" ms | LastTriggerDuration="));
      Serial.print(duration);
      Serial.println(F(" ms"));
    }
  }
}

void samplePir(uint32_t nowMs)
{
  // 唯一的传感器/外设读取操作。
  pirAdc = static_cast<uint16_t>(analogRead(A2));
  if (recordingSegment >= 0)
  {
    SegmentRecord &record = records[recordingSegment];
    ++record.sampleCount;
    record.adcSum += static_cast<uint16_t>(pirAdc);
    if (pirAdc < record.adcMin) record.adcMin = pirAdc;
    if (pirAdc > record.adcMax) record.adcMax = pirAdc;
  }
  updatePirState(nowMs);
}

uint32_t actualTimeForDisplay(uint8_t segment, uint32_t nowMs)
{
  const SegmentRecord &record = records[segment];
  if (!record.started)
    return 0;
  return record.ended ? static_cast<uint32_t>(record.endMs - record.startMs)
                      : static_cast<uint32_t>(nowMs - record.startMs);
}

void printRealtime(uint32_t nowMs)
{
  const uint8_t segment = displaySegment();
  const uint32_t triggerDuration = pirDetected
      ? static_cast<uint32_t>(nowMs - detectionStartMs) : 0;

  Serial.print(F("Time=")); Serial.print(nowMs); Serial.print(F(" ms | "));
  Serial.print(F("PIR_ADC=")); Serial.print(pirAdc); Serial.print(F(" | "));
  Serial.print(F("Voltage=")); Serial.print(pirAdc * 5.0F / 1023.0F, 2); Serial.print(F(" V | "));
  Serial.print(F("PIR_State=")); Serial.print(pirDetected ? F("DETECTED") : F("IDLE")); Serial.print(F(" | "));
  Serial.print(F("Experiment=")); printExperimentName(); Serial.print(F(" | "));
  Serial.print(F("Action=")); printAction(); Serial.print(F(" | "));
  Serial.print(F("Direction=")); printDirection(); Serial.print(F(" | "));
  Serial.print(F("StartDistance=")); Serial.print(startDistance(segment)); Serial.print(F(" cm | "));
  Serial.print(F("EndDistance=")); Serial.print(endDistance(segment)); Serial.print(F(" cm | "));
  Serial.print(F("DeltaDistance=")); Serial.print(deltaDistance(segment)); Serial.print(F(" cm | "));
  Serial.print(F("TargetMoveTime=")); Serial.print(targetTimeMs(segment)); Serial.print(F(" ms | "));
  Serial.print(F("ActualMoveTime=")); Serial.print(actualTimeForDisplay(segment, nowMs)); Serial.print(F(" ms | "));
  Serial.print(F("TriggerDuration=")); Serial.print(triggerDuration); Serial.println(F(" ms"));
}

// 单次紧凑状态不会输出实验配置长字段，适合实验过程中随时查询。
void printCompactStatus(uint32_t nowMs)
{
  const uint8_t segment = displaySegment();
  const uint32_t triggerDuration = pirDetected
      ? static_cast<uint32_t>(nowMs - detectionStartMs) : 0;
  Serial.print(F("[STATUS] t=")); Serial.print(nowMs);
  Serial.print(F(" ms | ADC=")); Serial.print(pirAdc);
  Serial.print(F(" | V=")); Serial.print(pirAdc * 5.0F / 1023.0F, 2);
  Serial.print(F(" | State=")); Serial.print(pirDetected ? F("DETECTED") : F("IDLE"));
  Serial.print(F(" | Action=")); printAction();
  Serial.print(F(" | Actual=")); Serial.print(actualTimeForDisplay(segment, nowMs));
  Serial.print(F(" ms | Trigger=")); Serial.print(triggerDuration);
  Serial.println(F(" ms"));
}

// 静止对照的10秒记录倒计时，只负责提示，不阻塞ADC采样。
void updateStaticCountdown(uint32_t nowMs)
{
  if (experiment != Experiment::STATIC_CONTROL || recordingSegment != 0 ||
      !records[0].started || records[0].ended)
    return;

  const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - records[0].startMs);
  const uint32_t durationMs = targetTimeMs(0);
  if (elapsedMs >= durationMs)
  {
    if (!staticCountdownComplete)
    {
      staticCountdownComplete = true;
      lastStaticCountdownSecond = 0;
      Serial.println(F("[倒计时] 静止 0 s | 可以继续步骤：输入e"));
    }
    return;
  }

  const int8_t remaining = static_cast<int8_t>(
      (durationMs - elapsedMs + 999UL) / 1000UL);
  if (remaining != lastStaticCountdownSecond)
  {
    lastStaticCountdownSecond = remaining;
    Serial.print(F("[倒计时] 静止 "));
    Serial.print(remaining);
    Serial.println(F(" s"));
  }
}

uint8_t allowedTimingErrorPercent()
{
  // 仅实验3的20 cm变化量（目标2秒）放宽到50%，其他受限项目保持30%。
  return experiment == Experiment::DELTA_20 ? 50 : 30;
}

bool timingLimitEnabled()
{
  // 实验3的10 cm变化量目标仅1秒，不使用时间偏差作为有效性条件。
  return experiment != Experiment::DELTA_10;
}

bool timingIsValid(const SegmentRecord &record, uint8_t segment)
{
  if (!record.ended)
    return false;
  if (!timingLimitEnabled())
    return true;
  const uint32_t target = targetTimeMs(segment);
  const uint32_t actual = static_cast<uint32_t>(record.endMs - record.startMs);
  const uint32_t difference = actual > target ? actual - target : target - actual;
  return difference * 100UL <= target * allowedTimingErrorPercent();
}

bool recordIsValid(const SegmentRecord &record, uint8_t segment)
{
  return record.started && record.ended && record.manualStableConfirmed &&
         timingIsValid(record, segment) &&
         record.sampleCount > 0 && !roundAborted;
}

void printOneRecord(uint8_t segment)
{
  const SegmentRecord &record = records[segment];
  Serial.print(F("\n---------- 记录段 "));
  Serial.print(segment + 1);
  Serial.println(F(" ----------"));
  Serial.print(F("实验名称：")); printExperimentName(); Serial.println();
  Serial.print(F("运动方向：")); printDirection(); Serial.println();
  Serial.print(F("起始/结束位置：")); Serial.print(startDistance(segment));
  Serial.print(F(" cm -> ")); Serial.print(endDistance(segment)); Serial.println(F(" cm"));
  Serial.print(F("距离变化量：")); Serial.print(deltaDistance(segment)); Serial.println(F(" cm"));
  Serial.print(F("目标移动时间：")); Serial.print(targetTimeMs(segment)); Serial.println(F(" ms"));
  Serial.print(F("允许时间误差："));
  if (timingLimitEnabled())
  {
    Serial.print(F("±")); Serial.print(allowedTimingErrorPercent()); Serial.println(F("%"));
  }
  else
    Serial.println(F("不限制（仅记录实际时间）"));
  Serial.print(F("开始前稳定确认："));
  Serial.println(record.manualStableConfirmed ? F("示波器人工确认") : F("未确认"));

  if (!record.started)
  {
    Serial.println(F("实际移动时间：无记录"));
    Serial.println(F("本段数据是否有效：否（尚未输入g）"));
    return;
  }

  Serial.print(F("实际移动时间："));
  if (record.ended)
  {
    Serial.print(static_cast<uint32_t>(record.endMs - record.startMs));
    Serial.println(F(" ms"));
  }
  else
    Serial.println(F("尚未输入e"));
  Serial.print(F("是否成功触发：")); Serial.println(record.triggered ? F("是") : F("否"));
  Serial.print(F("首次触发延迟："));
  if (record.firstTriggerKnown)
  {
    Serial.print(record.firstTriggerDelayMs);
    Serial.println(F(" ms"));
  }
  else
    Serial.println(F("未触发"));
  Serial.print(F("触发次数：")); Serial.println(record.triggerCount);
  Serial.print(F("累计触发时间(g至e)："));
  Serial.print(record.accumulatedTriggerMs);
  Serial.println(F(" ms"));
  Serial.print(F("停止后恢复IDLE时间："));
  if (record.recoveryKnown)
  {
    Serial.print(record.recoveryMs);
    Serial.println(F(" ms"));
  }
  else if (record.waitingForRecovery)
    Serial.println(F("尚未恢复IDLE"));
  else
    Serial.println(F("无结果"));

  Serial.print(F("A2最小值："));
  if (record.sampleCount) Serial.println(record.adcMin); else Serial.println(F("无数据"));
  Serial.print(F("A2最大值："));
  if (record.sampleCount) Serial.println(record.adcMax); else Serial.println(F("无数据"));
  Serial.print(F("A2平均值："));
  if (record.sampleCount)
    Serial.println(static_cast<float>(record.adcSum) / record.sampleCount, 1);
  else
    Serial.println(F("无数据"));
  Serial.print(F("采样数：")); Serial.println(record.sampleCount);
  Serial.print(F("本段数据是否有效："));
  Serial.println(recordIsValid(record, segment) ? F("是") : F("否"));

  if (!record.manualStableConfirmed)
    Serial.println(F("无效原因：开始前未进行示波器人工稳定确认。"));
  if (!record.ended)
    Serial.println(F("无效原因：尚未输入e结束记录。"));
  else if (!timingIsValid(record, segment))
  {
    Serial.print(F("无效原因：实际时间偏离目标时间超过允许的"));
    Serial.print(allowedTimingErrorPercent());
    Serial.println(F("%。"));
  }
  if (record.sampleCount == 0)
    Serial.println(F("无效原因：g至e之间没有采样数据。"));
  if (roundAborted)
    Serial.println(F("无效原因：本轮已被x命令中止。"));
}

void printStatistics()
{
  if (experiment == Experiment::NONE)
  {
    Serial.println(F("尚未选择具体实验。"));
    return;
  }
  if (recordingSegment >= 0)
    Serial.println(F("[提醒] 当前仍在记录；请先输入e，以下为尚未完成的数据。"));

  Serial.println(F("\n========== 当前实验统计 =========="));
  bool allValid = true;
  const uint8_t count = segmentCountForExperiment();
  for (uint8_t i = 0; i < count; ++i)
  {
    printOneRecord(i);
    if (!recordIsValid(records[i], i))
      allValid = false;
  }
  Serial.print(F("\n本轮数据是否有效："));
  Serial.println(allValid ? F("是") : F("否"));
  Serial.println(F("说明：A2 ADC值只表示传感器输出，不代表实际距离或远近。"));
  Serial.println(F("=================================="));
}

void nextGuideStep()
{
  if (experiment == Experiment::NONE)
  {
    Serial.println(F("请先选择实验和子实验。"));
    printPendingMenu();
    return;
  }

  if (guideStep == 0 || guideStep == 1 ||
      (guideStep == 4 && experiment != Experiment::STATIC_CONTROL))
    ++guideStep;
  else
    Serial.println(F("当前步骤应使用提示中的g、e或s命令，不能用n跳过。"));
  printGuideStep();
}

void startByCommand(uint32_t nowMs)
{
  if (experiment == Experiment::NONE)
  {
    Serial.println(F("请先选择具体实验。"));
    return;
  }
  if (recordingSegment >= 0)
  {
    Serial.println(F("已经在记录，请先输入e。"));
    return;
  }

  uint8_t segment = 0;
  if (guideStep != 2 || records[0].started)
  {
    Serial.println(F("当前不是可输入g的步骤，或本轮已有记录；需要重测请先输入r。"));
    return;
  }

  beginSegment(segment, nowMs);
  ++guideStep;
  printGuideStep();
}

void endByCommand(uint32_t nowMs)
{
  if (recordingSegment < 0)
  {
    Serial.println(F("当前没有正在记录的段，请先输入g。"));
    return;
  }
  if (guideStep != 3)
  {
    Serial.println(F("当前步骤不接受e。"));
    return;
  }
  if (experiment == Experiment::STATIC_CONTROL && !staticCountdownComplete)
  {
    Serial.println(F("10秒静止倒计时尚未结束，请继续保持静止。"));
    return;
  }
  endCurrentSegment(nowMs);
  ++guideStep;
  printGuideStep();
}

void abortRound(uint32_t nowMs)
{
  if (experiment == Experiment::NONE)
  {
    Serial.println(F("当前没有实验可中止。"));
    return;
  }
  if (recordingSegment >= 0)
    endCurrentSegment(nowMs);
  roundAborted = true;
  Serial.println(F("本轮已中止并标记为无效；输入s可查看已有数据，输入r可重测。"));
}

void handleSubmenuCommand(char command)
{
  if (pendingMenu == PendingMenu::DIRECTION)
  {
    if (command == 'a') selectExperiment(Experiment::APPROACH);
    else if (command == 'd') selectExperiment(Experiment::DEPART);
    else printPendingMenu();
  }
  else if (pendingMenu == PendingMenu::SPEED)
  {
    if (command == 'l') selectExperiment(Experiment::SPEED_SLOW);
    else if (command == 'm') selectExperiment(Experiment::SPEED_MEDIUM);
    else if (command == 'f') selectExperiment(Experiment::SPEED_FAST);
    else printPendingMenu();
  }
  else if (pendingMenu == PendingMenu::DISTANCE_CHANGE)
  {
    if (command == 'a') selectExperiment(Experiment::DELTA_10);
    else if (command == 'b') selectExperiment(Experiment::DELTA_20);
    else if (command == 'c') selectExperiment(Experiment::DELTA_40);
    else printPendingMenu();
  }
}

void handleCommand(char command, uint32_t nowMs)
{
  if (command >= 'A' && command <= 'Z')
    command = static_cast<char>(command - 'A' + 'a');
  if (command == '\r' || command == '\n' || command == ' ' || command == '\t')
    return;

  // 数字始终返回一级菜单，避免子菜单含义模糊。
  if (command == '0')
    selectExperiment(Experiment::STATIC_CONTROL);
  else if (command == '1')
  {
    experiment = Experiment::NONE;
    pendingMenu = PendingMenu::DIRECTION;
    resetRound();
    printPendingMenu();
  }
  else if (command == '2')
  {
    experiment = Experiment::NONE;
    pendingMenu = PendingMenu::SPEED;
    resetRound();
    printPendingMenu();
  }
  else if (command == '3')
  {
    experiment = Experiment::NONE;
    pendingMenu = PendingMenu::DISTANCE_CHANGE;
    resetRound();
    printPendingMenu();
  }
  else if (command == 'h')
    printHelp();
  else if (command == 'p')
    printCompactStatus(nowMs);
  else if (command == 'v')
  {
    verboseRealtime = !verboseRealtime;
    lastReportMs = nowMs;
    Serial.println(verboseRealtime
        ? F("详细实时流：已开启（每500 ms输出完整字段；再次输入v关闭）。")
        : F("详细实时流：已关闭。步骤、事件和统计仍会正常输出。"));
    if (!verboseRealtime)
      printCompactStatus(nowMs);
  }
  else if (pendingMenu != PendingMenu::NONE)
    handleSubmenuCommand(command);
  else if (command == 'n')
    nextGuideStep();
  else if (command == 'g')
    startByCommand(nowMs);
  else if (command == 'e')
    endByCommand(nowMs);
  else if (command == 'r')
  {
    if (experiment == Experiment::NONE)
      Serial.println(F("请先选择具体实验。"));
    else
    {
      resetRound();
      Serial.println(F("本轮记录和步骤已重置。"));
      printGuideStep();
    }
  }
  else if (command == 's')
    printStatistics();
  else if (command == 'x')
    abortRound(nowMs);
  else
    Serial.println(F("未知命令；输入h查看帮助。"));
}
} // namespace

namespace pir_test_program
{
void setup()
{
  Serial.begin(115200);
  pinMode(PIR_PIN, INPUT);
  const uint32_t nowMs = millis();
  lastSampleMs = nowMs;
  lastReportMs = nowMs;
  clearRecord(records[0]);

  Serial.println(F("\n热释电传感器对距离变化的响应实验（Arduino UNO）"));
  Serial.println(F("本程序只执行analogRead(A2)，不使用其他实验接口。"));
  Serial.println(F("默认采用安静模式；输入p单次查看状态，输入v开启/关闭详细实时流。"));
  printSetupChecklist();
  printHelp();
  Serial.println(F("请选择实验编号0～3。"));
}

void loop()
{
  const uint32_t nowMs = millis();

  while (Serial.available() > 0)
    handleCommand(static_cast<char>(Serial.read()), nowMs);

  // millis()差值写法兼容计时器回绕，全程无阻塞延时。
  if (static_cast<uint32_t>(nowMs - lastSampleMs) >= SAMPLE_PERIOD_MS)
  {
    lastSampleMs = nowMs;
    samplePir(nowMs);
  }

  updateStaticCountdown(nowMs);

  if (verboseRealtime &&
      static_cast<uint32_t>(nowMs - lastReportMs) >= REPORT_PERIOD_MS)
  {
    lastReportMs = nowMs;
    printRealtime(nowMs);
  }
}
} // namespace pir_test_program
