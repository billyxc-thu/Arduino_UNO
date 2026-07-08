#include <Arduino.h>
#include <math.h>
#include "programs.h"

namespace
{
// 阶段A只读取A2；不配置超声波、电机、LED、蜂鸣器或OLED接口。
constexpr uint8_t PIR_PIN = A2;
constexpr uint32_t SERIAL_BAUD = 115200UL;

constexpr uint16_t PIR_SAMPLE_MS = 50;
constexpr uint16_t CALIBRATION_TIME_MS = 5000;
constexpr uint8_t CALIBRATION_MIN_SAMPLES = 80;
constexpr uint16_t CALIBRATION_MAX_SPAN = 80;
constexpr uint16_t BASELINE_QUIET_TIME_MS = 2000;
constexpr int16_t BASELINE_DIVISOR = 256;

constexpr uint8_t RECENT_WINDOW_SIZE = 20; // 20点=1秒
constexpr uint8_t ON_HISTORY_MASK = 0x07;  // 最近3次候选
constexpr uint8_t ON_REQUIRED_COUNT = 2;  // 3次中至少2次
constexpr uint8_t OFF_REQUIRED_COUNT = 8; // 连续8次=约400 ms
constexpr uint16_t DIRECTION_PAIR_WINDOW_MS = 3000;
constexpr uint8_t EXPERIMENT_GROUP_COUNT = 6;
constexpr uint32_t AUTO_STABLE_TIME_MS = 3000UL;
constexpr uint32_t MAX_RECORD_TIME_MS = 20000UL;

enum class RunMode : uint8_t
{
  CALIBRATING,
  RUNNING
};

enum class ExperimentPhase : uint8_t
{
  IDLE,
  MOVING
};

enum class MotionDirection : uint8_t
{
  UNKNOWN,
  APPROACH,
  DEPART
};

enum class RecordEndReason : uint8_t
{
  MANUAL,
  AUTO_STABLE,
  TIMEOUT
};

enum class PeakOrderState : uint8_t
{
  NONE,
  NEGATIVE_FIRST,
  POSITIVE_FIRST
};

struct OnlineStats
{
  uint16_t count;
  float mean;
  float m2;
  int16_t minimum;
  int16_t maximum;

  void reset()
  {
    count = 0;
    mean = 0.0F;
    m2 = 0.0F;
    minimum = 1023;
    maximum = 0;
  }

  void add(int16_t value)
  {
    ++count;
    const float delta = value - mean;
    mean += delta / count;
    const float delta2 = value - mean;
    m2 += delta * delta2;
    if (value < minimum) minimum = value;
    if (value > maximum) maximum = value;
  }

  float standardDeviation() const
  {
    return count > 1 ? sqrt(m2 / (count - 1)) : 0.0F;
  }
};

struct PirFeatures
{
  int16_t raw;
  int16_t baseline;
  int16_t y;
  int16_t dy;
  uint16_t absY;
  uint16_t absDy;
  uint16_t energy;
  uint16_t recentSpan;
  uint8_t candidateCount;
  bool candidate;
  bool strong;
  bool baselineUpdated;
};

struct PirThresholds
{
  uint16_t ampOn;
  uint16_t ampStrong;
  uint16_t ampOff;
  uint16_t dyOn;
  uint16_t dyOff;
  uint16_t energyOn;
  uint16_t stableSpan;
};

RunMode runMode = RunMode::CALIBRATING;
OnlineStats calibrationRaw;
OnlineStats calibrationDy;
PirFeatures features = {};
PirThresholds thresholds = {};

uint16_t recentRaw[RECENT_WINDOW_SIZE] = {};
uint8_t recentIndex = 0;
uint8_t recentCount = 0;

int32_t baselineQ8 = 0;
int16_t rawLast = 0;
bool rawLastKnown = false;

bool motionDetected = false;
uint8_t candidateHistory = 0;
uint8_t quietCount = 0;
uint32_t motionStartMs = 0;
uint32_t lastActivityMs = 0;
uint16_t motionPeakAbsY = 0;
uint16_t motionPeakEnergy = 0;
uint16_t motionEventCount = 0;
MotionDirection detectedDirection = MotionDirection::UNKNOWN;
PeakOrderState peakOrderState = PeakOrderState::NONE;
uint32_t firstPeakMs = 0;
uint16_t directionPairMs = 0;
uint16_t negativePeak = 0;
uint16_t positivePeak = 0;

uint32_t calibrationStartMs = 0;
int8_t lastCalibrationSecond = -1;
uint32_t lastSampleMs = 0;

// 六组人体运动：1~3为慢/中/快速靠近，4~6为慢/中/快速远离。
uint8_t selectedGroup = 0;
uint8_t groupTrialCounts[EXPERIMENT_GROUP_COUNT] = {};
ExperimentPhase experimentPhase = ExperimentPhase::IDLE;
uint32_t recordStartMs = 0;
uint32_t autoStableStartMs = 0;
uint16_t recordedSamples = 0;
uint16_t eventsAtRecordStart = 0;
bool autoStopSawMotion = false;
OnlineStats recordRaw;

uint16_t absolute16(int16_t value)
{
  return static_cast<uint16_t>(value < 0 ? -static_cast<int32_t>(value) : value);
}

uint16_t clampU16(uint16_t value, uint16_t minimum, uint16_t maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

uint8_t countBits3(uint8_t value)
{
  value &= ON_HISTORY_MASK;
  return static_cast<uint8_t>((value & 1U) + ((value >> 1U) & 1U) +
                              ((value >> 2U) & 1U));
}

void clearRecentWindow()
{
  recentIndex = 0;
  recentCount = 0;
  for (uint8_t i = 0; i < RECENT_WINDOW_SIZE; ++i)
    recentRaw[i] = 0;
}

void pushRecentRaw(uint16_t raw)
{
  recentRaw[recentIndex] = raw;
  recentIndex = static_cast<uint8_t>((recentIndex + 1U) % RECENT_WINDOW_SIZE);
  if (recentCount < RECENT_WINDOW_SIZE)
    ++recentCount;
}

uint16_t calculateRecentSpan()
{
  if (recentCount == 0)
    return 0;
  uint16_t minimum = 1023;
  uint16_t maximum = 0;
  for (uint8_t i = 0; i < recentCount; ++i)
  {
    if (recentRaw[i] < minimum) minimum = recentRaw[i];
    if (recentRaw[i] > maximum) maximum = recentRaw[i];
  }
  return static_cast<uint16_t>(maximum - minimum);
}

void resetDetectorState(uint32_t nowMs)
{
  motionDetected = false;
  candidateHistory = 0;
  quietCount = 0;
  motionStartMs = 0;
  lastActivityMs = nowMs;
  motionPeakAbsY = 0;
  motionPeakEnergy = 0;
  detectedDirection = MotionDirection::UNKNOWN;
  peakOrderState = PeakOrderState::NONE;
  firstPeakMs = 0;
  directionPairMs = 0;
  negativePeak = 0;
  positivePeak = 0;
  features = {};
  clearRecentWindow();
}

MotionDirection selectedDirection()
{
  return selectedGroup >= 1 && selectedGroup <= 3
      ? MotionDirection::APPROACH
      : MotionDirection::DEPART;
}

void printSelectedSpeed()
{
  if (selectedGroup == 0)
  {
    Serial.print(F("NONE"));
    return;
  }
  const uint8_t index = static_cast<uint8_t>((selectedGroup - 1U) % 3U);
  if (index == 0) Serial.print(F("SLOW"));
  else if (index == 1) Serial.print(F("MEDIUM"));
  else Serial.print(F("FAST"));
}

void printSelectedGroup()
{
  if (selectedGroup == 0)
  {
    Serial.print(F("NONE"));
    return;
  }
  Serial.print(selectedGroup <= 3 ? F("APPROACH_") : F("DEPART_"));
  printSelectedSpeed();
}

void printExperimentPhase()
{
  switch (experimentPhase)
  {
  case ExperimentPhase::MOVING: Serial.print(F("MOVING")); break;
  default: Serial.print(F("IDLE")); break;
  }
}

void printHelp()
{
  Serial.println(F("\n========== Stage A experiment commands =========="));
  Serial.println(F("h：帮助"));
  Serial.println(F("p：单次输出当前状态和阈值"));
  Serial.println(F("c：重新执行5秒空场标定"));
  Serial.println(F("1：APPROACH SLOW（人体慢速靠近）"));
  Serial.println(F("2：APPROACH MEDIUM（人体中速靠近）"));
  Serial.println(F("3：APPROACH FAST（人体快速靠近）"));
  Serial.println(F("4：DEPART SLOW（人体慢速远离）"));
  Serial.println(F("5：DEPART MEDIUM（人体中速远离）"));
  Serial.println(F("6：DEPART FAST（人体快速远离）"));
  Serial.println(F("g：开始本轮并立即运动"));
  Serial.println(F("e：到达终点时输入，立即结束并保存本轮"));
  Serial.println(F("方向规则：负峰→正峰=APPROACH，正峰→负峰=DEPART。"));
  Serial.println(F("CSV仅在实验记录期间每50 ms输出；无需输入v。"));
  Serial.println(F("AUTO: g starts recording; stop after 3 s stable or 20 s max. e is manual stop."));
  Serial.println(F("================================================="));
}

void startCalibration(uint32_t nowMs)
{
  runMode = RunMode::CALIBRATING;
  calibrationRaw.reset();
  calibrationDy.reset();
  calibrationStartMs = nowMs;
  lastCalibrationSecond = -1;
  rawLastKnown = false;
  motionEventCount = 0;
  experimentPhase = ExperimentPhase::IDLE;
  resetDetectorState(nowMs);
  Serial.println(F("\n[CAL] 开始5秒空场标定：请勿在传感器视场内移动。"));
}

void printCalibrationCountdown(uint32_t nowMs)
{
  const uint32_t elapsed = static_cast<uint32_t>(nowMs - calibrationStartMs);
  const int8_t remaining = elapsed >= CALIBRATION_TIME_MS
      ? 0
      : static_cast<int8_t>((CALIBRATION_TIME_MS - elapsed + 999UL) / 1000UL);
  if (remaining != lastCalibrationSecond)
  {
    lastCalibrationSecond = remaining;
    Serial.print(F("[CAL] 剩余 "));
    Serial.print(remaining);
    Serial.println(F(" s"));
  }
}

void printThresholds()
{
  Serial.print(F("[THRESHOLD] AMP_ON=")); Serial.print(thresholds.ampOn);
  Serial.print(F(" | AMP_STRONG=")); Serial.print(thresholds.ampStrong);
  Serial.print(F(" | AMP_OFF=")); Serial.print(thresholds.ampOff);
  Serial.print(F(" | DY_ON=")); Serial.print(thresholds.dyOn);
  Serial.print(F(" | DY_OFF=")); Serial.print(thresholds.dyOff);
  Serial.print(F(" | ENERGY_ON=")); Serial.print(thresholds.energyOn);
  Serial.print(F(" | STABLE_SPAN=")); Serial.println(thresholds.stableSpan);
}

void finishCalibration(uint32_t nowMs)
{
  const uint16_t span = static_cast<uint16_t>(calibrationRaw.maximum - calibrationRaw.minimum);
  if (calibrationRaw.count < CALIBRATION_MIN_SAMPLES || span > CALIBRATION_MAX_SPAN)
  {
    Serial.print(F("[CAL] 标定无效：samples=")); Serial.print(calibrationRaw.count);
    Serial.print(F(" | span=")); Serial.print(span);
    Serial.println(F("。检测到明显扰动，自动重新标定。"));
    startCalibration(nowMs);
    return;
  }

  const float sigma = calibrationRaw.standardDeviation();
  const float sigmaDy = calibrationDy.standardDeviation();
  baselineQ8 = static_cast<int32_t>(calibrationRaw.mean * 256.0F + 0.5F);

  thresholds.ampOn = clampU16(
      static_cast<uint16_t>(max(45.0F, ceil(4.0F * sigma))), 35, 120);
  thresholds.ampStrong = clampU16(
      static_cast<uint16_t>(max(80.0F, ceil(7.0F * sigma))), 60, 220);
  if (thresholds.ampStrong <= thresholds.ampOn)
  {
    thresholds.ampStrong = static_cast<uint16_t>(thresholds.ampOn + 20U);
    if (thresholds.ampStrong > 220U) thresholds.ampStrong = 220U;
  }

  thresholds.ampOff = clampU16(
      static_cast<uint16_t>(max(18.0F, ceil(2.0F * sigma))), 12,
      static_cast<uint16_t>(thresholds.ampOn - 8U));
  thresholds.dyOn = clampU16(
      static_cast<uint16_t>(max(12.0F, ceil(4.0F * sigmaDy))), 8, 100);
  thresholds.dyOff = clampU16(
      static_cast<uint16_t>(max(6.0F, ceil(2.0F * sigmaDy))), 4,
      static_cast<uint16_t>(thresholds.dyOn - 2U));
  thresholds.energyOn = static_cast<uint16_t>(thresholds.ampOn + thresholds.dyOn);
  thresholds.stableSpan = clampU16(
      static_cast<uint16_t>(max(30.0F, ceil(6.0F * sigma))), 25, 90);

  rawLast = static_cast<int16_t>(calibrationRaw.mean + 0.5F);
  rawLastKnown = true;
  resetDetectorState(nowMs);
  runMode = RunMode::RUNNING;

  Serial.println(F("[CAL] 标定完成。"));
  Serial.print(F("[CAL] samples=")); Serial.print(calibrationRaw.count);
  Serial.print(F(" | baseline=")); Serial.print(calibrationRaw.mean, 2);
  Serial.print(F(" | sigma=")); Serial.print(sigma, 2);
  Serial.print(F(" | sigma_dy=")); Serial.print(sigmaDy, 2);
  Serial.print(F(" | min=")); Serial.print(calibrationRaw.minimum);
  Serial.print(F(" | max=")); Serial.print(calibrationRaw.maximum);
  Serial.print(F(" | span=")); Serial.println(span);
  printThresholds();
  Serial.println(F("[READY] 请选择实验组1~6，然后输入g开始记录。"));
}

void updateCalibration(uint32_t nowMs, int16_t raw)
{
  calibrationRaw.add(raw);
  if (rawLastKnown)
    calibrationDy.add(static_cast<int16_t>(raw - rawLast));
  rawLast = raw;
  rawLastKnown = true;
  printCalibrationCountdown(nowMs);

  if (static_cast<uint32_t>(nowMs - calibrationStartMs) >= CALIBRATION_TIME_MS)
    finishCalibration(nowMs);
}

bool baselineUpdateAllowed(uint32_t nowMs)
{
  return !motionDetected &&
         static_cast<uint32_t>(nowMs - lastActivityMs) >= BASELINE_QUIET_TIME_MS &&
         recentCount == RECENT_WINDOW_SIZE &&
         features.recentSpan <= thresholds.stableSpan;
}

void printDirection(MotionDirection direction)
{
  switch (direction)
  {
  case MotionDirection::APPROACH: Serial.print(F("APPROACH")); break;
  case MotionDirection::DEPART: Serial.print(F("DEPART")); break;
  default: Serial.print(F("UNKNOWN")); break;
  }
}

void printRecordEndReason(RecordEndReason reason)
{
  switch (reason)
  {
  case RecordEndReason::AUTO_STABLE: Serial.print(F("AUTO_STABLE")); break;
  case RecordEndReason::TIMEOUT: Serial.print(F("TIMEOUT_20S")); break;
  default: Serial.print(F("MANUAL")); break;
  }
}

void resetDirectionTracking()
{
  detectedDirection = MotionDirection::UNKNOWN;
  peakOrderState = PeakOrderState::NONE;
  firstPeakMs = 0;
  directionPairMs = 0;
  negativePeak = 0;
  positivePeak = 0;
}

void printDirectionEvent(uint32_t nowMs)
{
  Serial.print(F("[EVENT] DIRECTION | Time=")); Serial.print(nowMs);
  Serial.print(F(" ms | Direction=")); printDirection(detectedDirection);
  Serial.print(F(" | PairGap=")); Serial.print(directionPairMs);
  Serial.print(F(" ms | NegPeak=")); Serial.print(negativePeak);
  Serial.print(F(" | PosPeak=")); Serial.println(positivePeak);
}

void updateDirectionTracking(uint32_t nowMs)
{
  if (detectedDirection != MotionDirection::UNKNOWN)
    return;

  const uint16_t directionThreshold = thresholds.ampOn;
  const bool negativeLobe = features.y <= -static_cast<int16_t>(directionThreshold);
  const bool positiveLobe = features.y >= static_cast<int16_t>(directionThreshold);
  if (!negativeLobe && !positiveLobe)
    return;

  if (features.y < 0 && features.absY > negativePeak) negativePeak = features.absY;
  if (features.y > 0 && features.absY > positivePeak) positivePeak = features.absY;

  if (peakOrderState != PeakOrderState::NONE &&
      static_cast<uint32_t>(nowMs - firstPeakMs) > DIRECTION_PAIR_WINDOW_MS)
  {
    peakOrderState = negativeLobe ? PeakOrderState::NEGATIVE_FIRST
                                  : PeakOrderState::POSITIVE_FIRST;
    firstPeakMs = nowMs;
    return;
  }

  if (peakOrderState == PeakOrderState::NONE)
  {
    peakOrderState = negativeLobe ? PeakOrderState::NEGATIVE_FIRST
                                  : PeakOrderState::POSITIVE_FIRST;
    firstPeakMs = nowMs;
    return;
  }

  if (peakOrderState == PeakOrderState::NEGATIVE_FIRST && positiveLobe)
    detectedDirection = MotionDirection::APPROACH;
  else if (peakOrderState == PeakOrderState::POSITIVE_FIRST && negativeLobe)
    detectedDirection = MotionDirection::DEPART;

  if (detectedDirection != MotionDirection::UNKNOWN)
  {
    directionPairMs = static_cast<uint16_t>(nowMs - firstPeakMs);
    if (experimentPhase == ExperimentPhase::MOVING)
      printDirectionEvent(nowMs);
  }
}

void printMotionStart(uint32_t nowMs)
{
  Serial.print(F("[EVENT] MOTION_START | Time=")); Serial.print(nowMs);
  Serial.print(F(" ms | Raw=")); Serial.print(features.raw);
  Serial.print(F(" | Baseline=")); Serial.print(features.baseline);
  Serial.print(F(" | Y=")); Serial.print(features.y);
  Serial.print(F(" | dY=")); Serial.print(features.dy);
  Serial.print(F(" | Energy=")); Serial.print(features.energy);
  Serial.print(F(" | Strong=")); Serial.println(features.strong ? F("YES") : F("NO"));
}

void printMotionEnd(uint32_t nowMs)
{
  Serial.print(F("[EVENT] MOTION_END | Time=")); Serial.print(nowMs);
  Serial.print(F(" ms | Duration=")); Serial.print(static_cast<uint32_t>(nowMs - motionStartMs));
  Serial.print(F(" ms | PeakAbsY=")); Serial.print(motionPeakAbsY);
  Serial.print(F(" | PeakEnergy=")); Serial.print(motionPeakEnergy);
  Serial.print(F(" | Direction=")); printDirection(detectedDirection);
  Serial.print(F(" | PairGap=")); Serial.print(directionPairMs);
  Serial.print(F(" ms | EventCount=")); Serial.println(motionEventCount);
}

void updateDetector(uint32_t nowMs, int16_t raw)
{
  features.raw = raw;
  features.baseline = static_cast<int16_t>((baselineQ8 + 128L) >> 8);
  features.y = static_cast<int16_t>(raw - features.baseline);
  features.dy = rawLastKnown ? static_cast<int16_t>(raw - rawLast) : 0;
  features.absY = absolute16(features.y);
  features.absDy = absolute16(features.dy);
  features.energy = static_cast<uint16_t>(features.absY +
      (3UL * features.absDy) / 2UL);

  pushRecentRaw(static_cast<uint16_t>(raw));
  features.recentSpan = calculateRecentSpan();
  features.candidate = features.absY > thresholds.ampOn ||
                       features.energy > thresholds.energyOn;
  features.strong = features.absY > thresholds.ampStrong;
  const bool newCandidateSequence = !motionDetected && candidateHistory == 0 &&
                                    features.candidate;
  // 一轮记录期间保留首个完整峰对，避免后续小扰动覆盖本轮方向。
  if (newCandidateSequence && experimentPhase == ExperimentPhase::IDLE)
    resetDirectionTracking();
  candidateHistory = static_cast<uint8_t>(
      ((candidateHistory << 1U) | (features.candidate ? 1U : 0U)) & ON_HISTORY_MASK);
  features.candidateCount = countBits3(candidateHistory);
  features.baselineUpdated = false;

  if (features.candidate || motionDetected)
    lastActivityMs = nowMs;

  if (features.candidate || motionDetected)
    updateDirectionTracking(nowMs);

  if (!motionDetected && features.candidateCount >= ON_REQUIRED_COUNT)
  {
    motionDetected = true;
    quietCount = 0;
    motionStartMs = nowMs;
    motionPeakAbsY = features.absY;
    motionPeakEnergy = features.energy;
    ++motionEventCount;
    if (experimentPhase == ExperimentPhase::MOVING)
      printMotionStart(nowMs);
  }
  else if (motionDetected)
  {
    if (features.absY > motionPeakAbsY) motionPeakAbsY = features.absY;
    if (features.energy > motionPeakEnergy) motionPeakEnergy = features.energy;

    if (features.absY < thresholds.ampOff && features.absDy < thresholds.dyOff)
    {
      if (quietCount < OFF_REQUIRED_COUNT) ++quietCount;
    }
    else
      quietCount = 0;

    if (quietCount >= OFF_REQUIRED_COUNT)
    {
      if (experimentPhase == ExperimentPhase::MOVING)
        printMotionEnd(nowMs);
      motionDetected = false;
      quietCount = 0;
      candidateHistory = 0;
      peakOrderState = PeakOrderState::NONE;
      lastActivityMs = nowMs;
    }
  }

  if (baselineUpdateAllowed(nowMs))
  {
    const int32_t rawQ8 = static_cast<int32_t>(raw) << 8;
    baselineQ8 += (rawQ8 - baselineQ8) / BASELINE_DIVISOR;
    features.baselineUpdated = true;
  }

  rawLast = raw;
  rawLastKnown = true;
}

void printCsvHeader()
{
  Serial.println(F("DATA,group,trial,target_direction,target_speed,sample_ms,raw,voltage,baseline,y,dy,abs_y,abs_dy,energy,amp_on,amp_off,dy_on,dy_off,motion,strong,candidates,quiet_count,span,predicted_direction,pair_ms,neg_peak,pos_peak"));
}

void printCsv(uint32_t nowMs)
{
  ++recordedSamples;
  recordRaw.add(features.raw);

  Serial.print(F("DATA,"));
  printSelectedGroup(); Serial.print(',');
  Serial.print(groupTrialCounts[selectedGroup - 1U]); Serial.print(',');
  printDirection(selectedDirection()); Serial.print(',');
  printSelectedSpeed(); Serial.print(',');
  Serial.print(static_cast<uint32_t>(nowMs - recordStartMs)); Serial.print(',');
  Serial.print(features.raw); Serial.print(',');
  Serial.print(features.raw * (5.0F / 1023.0F), 3); Serial.print(',');
  Serial.print(features.baseline); Serial.print(',');
  Serial.print(features.y); Serial.print(',');
  Serial.print(features.dy); Serial.print(',');
  Serial.print(features.absY); Serial.print(',');
  Serial.print(features.absDy); Serial.print(',');
  Serial.print(features.energy); Serial.print(',');
  Serial.print(thresholds.ampOn); Serial.print(',');
  Serial.print(thresholds.ampOff); Serial.print(',');
  Serial.print(thresholds.dyOn); Serial.print(',');
  Serial.print(thresholds.dyOff); Serial.print(',');
  Serial.print(motionDetected ? 1 : 0); Serial.print(',');
  Serial.print(features.strong ? 1 : 0); Serial.print(',');
  Serial.print(features.candidateCount); Serial.print(',');
  Serial.print(quietCount); Serial.print(',');
  Serial.print(features.recentSpan); Serial.print(',');
  printDirection(detectedDirection); Serial.print(',');
  Serial.print(directionPairMs); Serial.print(',');
  Serial.print(negativePeak); Serial.print(',');
  Serial.println(positivePeak);
}

void startExperiment(uint32_t nowMs)
{
  if (runMode != RunMode::RUNNING)
  {
    Serial.println(F("[ERROR] Wait for calibration to finish."));
    return;
  }
  if (selectedGroup == 0)
  {
    Serial.println(F("[ERROR] Select experiment group 1..6 first."));
    return;
  }
  if (experimentPhase != ExperimentPhase::IDLE)
  {
    Serial.println(F("[ERROR] A record is already active; wait for auto stop or use e."));
    return;
  }

  ++groupTrialCounts[selectedGroup - 1U];
  experimentPhase = ExperimentPhase::MOVING;
  recordStartMs = nowMs;
  autoStableStartMs = 0;
  recordedSamples = 0;
  eventsAtRecordStart = motionEventCount;
  autoStopSawMotion = false;
  recordRaw.reset();
  resetDetectorState(nowMs);

  Serial.print(F("[RECORD_BEGIN] Group=")); printSelectedGroup();
  Serial.print(F(" | Trial=")); Serial.print(groupTrialCounts[selectedGroup - 1U]);
  Serial.print(F(" | TargetDirection=")); printDirection(selectedDirection());
  Serial.print(F(" | TargetSpeed=")); printSelectedSpeed(); Serial.println();
  printCsvHeader();
  Serial.println(F("[MOVE_BEGIN] Start moving immediately; auto stop after 3 s stable or 20 s timeout. Enter e only for manual stop."));
}

void finishExperiment(RecordEndReason reason)
{
  const uint16_t eventCount = static_cast<uint16_t>(motionEventCount - eventsAtRecordStart);
  const bool directionMatch = detectedDirection == selectedDirection();
  Serial.print(F("[RECORD_END] Group=")); printSelectedGroup();
  Serial.print(F(" | Trial=")); Serial.print(groupTrialCounts[selectedGroup - 1U]);
  Serial.print(F(" | Reason=")); printRecordEndReason(reason);
  Serial.print(F(" | DurationMs=")); Serial.print(static_cast<uint32_t>(millis() - recordStartMs));
  Serial.print(F(" | Samples=")); Serial.print(recordedSamples);
  Serial.print(F(" | Predicted=")); printDirection(detectedDirection);
  Serial.print(F(" | Match=")); Serial.print(directionMatch ? F("YES") : F("NO"));
  Serial.print(F(" | Events=")); Serial.print(eventCount);
  Serial.print(F(" | RawMin=")); Serial.print(recordRaw.minimum);
  Serial.print(F(" | RawMax=")); Serial.print(recordRaw.maximum);
  Serial.print(F(" | RawMean=")); Serial.println(recordRaw.mean, 2);
  experimentPhase = ExperimentPhase::IDLE;
  Serial.println(F("[READY_NEXT] Select a group or enter g to repeat the current group."));
}

void markMovementEnd()
{
  if (experimentPhase != ExperimentPhase::MOVING)
  {
    Serial.println(F("[ERROR] e is valid only after starting a record with g."));
    return;
  }
  Serial.println(F("[MOVE_END] Recording stopped."));
  finishExperiment(RecordEndReason::MANUAL);
}

bool waveformStableForAutoStop()
{
  return !motionDetected &&
         !features.candidate &&
         features.absY <= thresholds.ampOff &&
         features.absDy <= thresholds.dyOff &&
         recentCount == RECENT_WINDOW_SIZE &&
         features.recentSpan <= thresholds.stableSpan;
}

void updateAutoStop(uint32_t nowMs)
{
  if (experimentPhase != ExperimentPhase::MOVING)
    return;

  const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - recordStartMs);
  if (motionEventCount != eventsAtRecordStart)
    autoStopSawMotion = true;

  if (autoStopSawMotion && waveformStableForAutoStop())
  {
    if (autoStableStartMs == 0)
      autoStableStartMs = nowMs;
    else if (static_cast<uint32_t>(nowMs - autoStableStartMs) >= AUTO_STABLE_TIME_MS)
    {
      Serial.print(F("[MOVE_END] Waveform stable for "));
      Serial.print(AUTO_STABLE_TIME_MS);
      Serial.println(F(" ms; recording stopped automatically."));
      finishExperiment(RecordEndReason::AUTO_STABLE);
      return;
    }
  }
  else
    autoStableStartMs = 0;

  if (elapsedMs >= MAX_RECORD_TIME_MS)
  {
    Serial.print(F("[MOVE_END] Max record time "));
    Serial.print(MAX_RECORD_TIME_MS);
    Serial.println(F(" ms reached; recording stopped automatically."));
    finishExperiment(RecordEndReason::TIMEOUT);
  }
}

void printStatus(uint32_t nowMs)
{
  if (runMode == RunMode::CALIBRATING)
  {
    Serial.print(F("[STATUS] CALIBRATING | elapsed="));
    Serial.print(static_cast<uint32_t>(nowMs - calibrationStartMs));
    Serial.print(F(" ms | samples=")); Serial.print(calibrationRaw.count);
    Serial.print(F(" | min=")); Serial.print(calibrationRaw.minimum);
    Serial.print(F(" | max=")); Serial.println(calibrationRaw.maximum);
    return;
  }

  Serial.print(F("[STATUS] Time=")); Serial.print(nowMs);
  Serial.print(F(" ms | Raw=")); Serial.print(features.raw);
  Serial.print(F(" | Baseline=")); Serial.print(features.baseline);
  Serial.print(F(" | Y=")); Serial.print(features.y);
  Serial.print(F(" | dY=")); Serial.print(features.dy);
  Serial.print(F(" | Energy=")); Serial.print(features.energy);
  Serial.print(F(" | Span=")); Serial.print(features.recentSpan);
  Serial.print(F(" | Motion=")); Serial.print(motionDetected ? F("DETECTED") : F("IDLE"));
  Serial.print(F(" | Direction=")); printDirection(detectedDirection);
  Serial.print(F(" | Pair=")); Serial.print(directionPairMs); Serial.print(F(" ms"));
  Serial.print(F(" | Events=")); Serial.print(motionEventCount);
  Serial.print(F(" | Group=")); printSelectedGroup();
  Serial.print(F(" | Phase=")); printExperimentPhase(); Serial.println();
  printThresholds();
}

void handleCommand(char command, uint32_t nowMs)
{
  if (command >= 'A' && command <= 'Z')
    command = static_cast<char>(command - 'A' + 'a');
  if (command == '\r' || command == '\n' || command == ' ' || command == '\t')
    return;

  switch (command)
  {
  case 'h':
    printHelp();
    break;
  case 'p':
    printStatus(nowMs);
    break;
  case 'c':
    if (experimentPhase == ExperimentPhase::IDLE)
      startCalibration(nowMs);
    else
      Serial.println(F("[ERROR] Abort or finish the active record first."));
    break;
  case '1': case '2': case '3': case '4': case '5': case '6':
    if (experimentPhase != ExperimentPhase::IDLE)
    {
      Serial.println(F("[ERROR] Cannot change group during recording."));
      break;
    }
    selectedGroup = static_cast<uint8_t>(command - '0');
    Serial.print(F("[GROUP_SELECTED] ")); printSelectedGroup();
    Serial.print(F(" | NextTrial="));
    Serial.println(static_cast<uint8_t>(groupTrialCounts[selectedGroup - 1U] + 1U));
    break;
  case 'g':
    startExperiment(nowMs);
    break;
  case 'e':
    markMovementEnd();
    break;
  default:
    Serial.println(F("未知命令；输入h查看帮助。"));
    break;
  }
}
} // namespace

namespace stage_a_program
{
void setup()
{
  Serial.begin(SERIAL_BAUD);
  pinMode(PIR_PIN, INPUT);
  const uint32_t nowMs = millis();
  lastSampleMs = nowMs;

  Serial.println(F("\nRE200B阶段A：动态基线双向运动检测器"));
  Serial.println(F("仅读取A2；不使用超声波、电机、LED、蜂鸣器或OLED。"));
  Serial.println(F("六组实验采用g/e手动标记，记录期间自动输出50 ms CSV。"));
  printHelp();
  startCalibration(nowMs);
}

void loop()
{
  const uint32_t nowMs = millis();

  while (Serial.available() > 0)
    handleCommand(static_cast<char>(Serial.read()), nowMs);

  if (static_cast<uint32_t>(nowMs - lastSampleMs) >= PIR_SAMPLE_MS)
  {
    lastSampleMs = nowMs;
    const int16_t raw = static_cast<int16_t>(analogRead(A2));
    if (runMode == RunMode::CALIBRATING)
      updateCalibration(nowMs, raw);
    else
    {
      updateDetector(nowMs, raw);
      if (experimentPhase != ExperimentPhase::IDLE)
      {
        printCsv(nowMs);
        updateAutoStop(nowMs);
      }
    }
  }
}
} // namespace stage_a_program
