#include <Arduino.h>
#include <avr/pgmspace.h>
#include <math.h>

#include "programs.h"
#include "pir_templates.inc"

// Add -DENABLE_DEBUG_OUTPUT to platformio.ini build_flags to emit event-change
// CSV rows. The detector still samples every 50 ms internally.

namespace
{
// ------------------------------ 配置区 ------------------------------
// A2 来自最新接口对应表，不得改作其他用途。
constexpr uint8_t PIR_PIN = A2;
constexpr uint16_t SAMPLE_INTERVAL_MS = 50;
constexpr uint8_t MEDIAN_WINDOW_SIZE = 3;
// Q8 系数 90/256 = 0.3516，对应离线分析 FILTER_COEFFICIENT=0.35。
constexpr uint8_t FILTER_COEFFICIENT_Q8 = 90;
// 无事件且稳定时，基线每次只修正误差的 1/256。
constexpr uint16_t BASELINE_UPDATE_RATE = 256;

// 下列下限根据 6 组 a/d/s 采集实验重新收敛：
// 有效第一波瓣通常在 |deviation|≈25 ADC 后稳定出现；
// 宏事件启动稍高于波瓣阈值，避免静态噪声触发，同时不再等到旧版 62 ADC。
// 启动时仍会用现场5秒静态噪声向上修正，绝不低于这些下限。
constexpr uint16_t EVENT_START_THRESHOLD = 45;
constexpr uint16_t EVENT_RELEASE_THRESHOLD = 20;
constexpr uint8_t EVENT_START_COUNT = 2;
constexpr uint8_t EVENT_RELEASE_COUNT = 4;
constexpr uint16_t QUIET_TIME_MS = 2000;
constexpr int16_t SLOPE_THRESHOLD = 19;       // ADC/50 ms
constexpr uint16_t ENVELOPE_RISE_THRESHOLD = 10;

constexpr uint16_t CALIBRATION_TIME_MS = 5000;
// Four-module linkage adds wave/OLED blocking windows, so the 50 ms sampler can
// collect fewer than the standalone 100 nominal samples during startup.
constexpr uint8_t CALIBRATION_MIN_SAMPLES = 40;
constexpr uint16_t CALIBRATION_MAX_SPAN = 120;
constexpr uint8_t ENVELOPE_COEFFICIENT_Q8 = 64; // 0.25
constexpr uint8_t FAST_EVIDENCE_COUNT = 2;
constexpr int16_t FIRST_ACTION_CONFLICT_MARGIN = 1;
// Lobe-sequence classifier: direction is decided by first significant lobe
// plus its complementary lobe, not by any single local rising/falling segment.
constexpr uint16_t FIRST_LOBE_WINDOW_MS = 1200;
constexpr uint16_t FIRST_LOBE_MIN_DEVIATION = 25;
constexpr uint16_t FIRST_LOBE_MIN_ENVELOPE = 20;
constexpr uint8_t FIRST_LOBE_EVIDENCE_COUNT = 2;
constexpr uint16_t FIRST_LOBE_LOCKOUT_MS = 2000;
constexpr uint16_t MIN_COMPLEMENT_LOBE_INTERVAL_MS = 150;
constexpr uint16_t MAX_COMPLEMENT_LOBE_INTERVAL_MS = 6000;
constexpr uint16_t COMPLEMENT_LOBE_MIN_DEVIATION = 25;
constexpr uint16_t COMPLEMENT_LOBE_MIN_ENVELOPE = 20;
constexpr uint8_t COMPLEMENT_LOBE_EVIDENCE_COUNT = 2;
constexpr uint8_t NEW_PHASE_EVIDENCE_COUNT = 3;
constexpr uint16_t MOTOR_TRANSIENT_MS = 300;
constexpr uint8_t EVENT_PREROLL_SAMPLES = 5;
constexpr uint8_t TEMPLATE_DOWNSAMPLE =
    PIR_TEMPLATE_INTERVAL_MS / SAMPLE_INTERVAL_MS;

static_assert(MEDIAN_WINDOW_SIZE == 3, "medianOf3 requires a three-point window");
static_assert(TEMPLATE_DOWNSAMPLE == 4, "templates were generated at 200 ms");

enum class DetectorRunState : uint8_t
{
  CALIBRATING,
  RUNNING
};

enum class FirstActionReason : uint8_t
{
  NONE,
  POSITIVE_FIRST_WAVE,
  NEGATIVE_FIRST_WAVE,
  CONFLICTING_EVIDENCE,
  WINDOW_EXPIRED,
  UNSTABLE_START,
  TEMPLATE_CONFLICT
};

struct OnlineStats
{
  uint16_t count = 0;
  float mean = 0.0F;
  float m2 = 0.0F;
  int16_t minimum = 1023;
  int16_t maximum = 0;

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
    m2 += delta * (value - mean);
    if (value < minimum) minimum = value;
    if (value > maximum) maximum = value;
  }

  float standardDeviation() const
  {
    return count > 1 ? sqrt(m2 / (count - 1)) : 0.0F;
  }
};

DetectorRunState runState = DetectorRunState::CALIBRATING;
PirReading reading = {};
OnlineStats calibrationRaw;
OnlineStats calibrationDifference;

uint32_t calibrationStartMs = 0;
uint32_t lastSampleMs = 0;
uint32_t lastEventEndMs = 0;
uint32_t lastMotorChangeMs = 0;
bool lastMotorWasRetreat = false;
bool stableIdleReady = false;

uint16_t medianWindow[MEDIAN_WINDOW_SIZE] = {};
uint8_t medianIndex = 0;
uint8_t medianCount = 0;
int32_t filteredQ8 = 0;
int32_t baselineQ8 = 0;
int32_t envelopeQ8 = 0;
int16_t previousRaw = 0;
int16_t previousDeviation = 0;
uint16_t previousEnvelope = 0;
bool previousRawKnown = false;

uint16_t startThreshold = EVENT_START_THRESHOLD;
uint16_t releaseThreshold = EVENT_RELEASE_THRESHOLD;
int16_t slopeThreshold = SLOPE_THRESHOLD;
uint16_t envelopeRiseThreshold = ENVELOPE_RISE_THRESHOLD;

uint8_t startCount = 0;
uint8_t releaseCount = 0;
uint8_t fastEvidenceCount = 0;
uint8_t firstActionPositiveCount = 0;
uint8_t firstActionNegativeCount = 0;
uint8_t complementPositiveCount = 0;
uint8_t complementNegativeCount = 0;
uint8_t newPhaseEvidenceCount = 0;
uint32_t recoveryStartMs = 0;
uint32_t firstActionStartMs = 0;
bool firstActionEnabled = false;
bool firstActionPositiveSeen = false;
bool firstActionNegativeSeen = false;
FirstActionReason firstActionReason = FirstActionReason::NONE;

int16_t recentDeviation[EVENT_PREROLL_SAMPLES] = {};
uint8_t recentIndex = 0;
uint8_t recentCount = 0;
int16_t eventSamples[PIR_TEMPLATE_LENGTH] = {};
uint8_t eventSampleCount = 0;
int32_t downsampleSum = 0;
uint8_t downsampleCount = 0;
bool completeClassificationDone = false;

uint16_t absolute16(int16_t value)
{
  return static_cast<uint16_t>(value < 0 ? -static_cast<int32_t>(value) : value);
}

uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c)
{
  if (a > b)
  {
    const uint16_t temporary = a;
    a = b;
    b = temporary;
  }
  if (b > c)
  {
    const uint16_t temporary = b;
    b = c;
    c = temporary;
  }
  return a > b ? a : b;
}

uint16_t pushMedian(uint16_t raw)
{
  medianWindow[medianIndex] = raw;
  medianIndex = static_cast<uint8_t>((medianIndex + 1U) % MEDIAN_WINDOW_SIZE);
  if (medianCount < MEDIAN_WINDOW_SIZE)
    ++medianCount;
  if (medianCount < MEDIAN_WINDOW_SIZE)
    return raw;
  return medianOf3(medianWindow[0], medianWindow[1], medianWindow[2]);
}

void pushRecentDeviation(int16_t deviation)
{
  recentDeviation[recentIndex] = deviation;
  recentIndex = static_cast<uint8_t>((recentIndex + 1U) % EVENT_PREROLL_SAMPLES);
  if (recentCount < EVENT_PREROLL_SAMPLES)
    ++recentCount;
}

int16_t correlationPermille(const int16_t *samples,
                            uint8_t count,
                            const int8_t *templateAddress)
{
  if (count < 4)
    return 0;

  int32_t sumX = 0;
  int32_t sumT = 0;
  int32_t sumXX = 0;
  int32_t sumTT = 0;
  int32_t sumXT = 0;
  for (uint8_t i = 0; i < count; ++i)
  {
    const int16_t x = samples[i];
    const int16_t t = static_cast<int8_t>(pgm_read_byte(templateAddress + i));
    sumX += x;
    sumT += t;
    sumXX += static_cast<int32_t>(x) * x;
    sumTT += static_cast<int32_t>(t) * t;
    sumXT += static_cast<int32_t>(x) * t;
  }

  const int32_t covariance = static_cast<int32_t>(count) * sumXT - sumX * sumT;
  const int32_t varianceX = static_cast<int32_t>(count) * sumXX - sumX * sumX;
  const int32_t varianceT = static_cast<int32_t>(count) * sumTT - sumT * sumT;
  if (varianceX <= 0 || varianceT <= 0)
    return 0;
  const float denominator = sqrt(static_cast<float>(varianceX) *
                                 static_cast<float>(varianceT));
  long score = lround(1000.0F * covariance / denominator);
  if (score < -1000) score = -1000;
  if (score > 1000) score = 1000;
  return static_cast<int16_t>(score);
}

bool firstActionIsApproach(PirFirstAction value)
{
  return value == PirFirstAction::POSSIBLE_APPROACH ||
         value == PirFirstAction::APPROACH;
}

bool firstActionIsDepart(PirFirstAction value)
{
  return value == PirFirstAction::POSSIBLE_DEPART ||
         value == PirFirstAction::DEPART;
}

uint8_t evidenceConfidence(uint8_t count)
{
  const uint16_t confidence =
      static_cast<uint16_t>(count) * 100U / FIRST_LOBE_EVIDENCE_COUNT;
  return static_cast<uint8_t>(min(confidence, static_cast<uint16_t>(100)));
}

void lockFirstAction(PirFirstAction action,
                     uint8_t confidence,
                     uint32_t nowMs,
                     FirstActionReason reason)
{
  if (reading.firstActionLocked)
    return;

  reading.firstAction = action;
  reading.firstActionConfidence = confidence;
  reading.firstActionTimeMs = nowMs;
  reading.firstActionLocked = true;
  firstActionReason = reason;

  if (action == PirFirstAction::POSSIBLE_APPROACH)
    reading.pirClass = PirClass::POSSIBLE_APPROACH;
  else if (action == PirFirstAction::POSSIBLE_DEPART)
    reading.pirClass = PirClass::POSSIBLE_DEPART;
}

void lockFirstLobe(int8_t sign,
                   uint8_t confidence,
                   uint32_t nowMs,
                   FirstActionReason reason)
{
  if (reading.firstLobeLocked)
    return;

  reading.firstLobeSign = sign;
  reading.firstLobeLocked = true;
  reading.firstLobeTimeMs = nowMs;
  reading.firstLobePeak = reading.deviation;
  reading.secondLobePeak = 0;
  reading.secondLobeConfirmed = false;
  reading.sequenceConflict = false;
  complementPositiveCount = 0;
  complementNegativeCount = 0;

  if (sign < 0)
  {
    reading.lobeSequenceState = PirLobeSequenceState::APPROACH_WAIT_POSITIVE;
    lockFirstAction(PirFirstAction::POSSIBLE_APPROACH,
                    confidence,
                    nowMs,
                    reason);
  }
  else if (sign > 0)
  {
    reading.lobeSequenceState = PirLobeSequenceState::DEPART_WAIT_NEGATIVE;
    lockFirstAction(PirFirstAction::POSSIBLE_DEPART,
                    confidence,
                    nowMs,
                    reason);
  }
}

void markSequenceUnknown(uint32_t nowMs, FirstActionReason reason)
{
  reading.lobeSequenceState = PirLobeSequenceState::SEQUENCE_UNKNOWN;
  reading.sequenceConflict =
      reason == FirstActionReason::CONFLICTING_EVIDENCE ||
      reason == FirstActionReason::TEMPLATE_CONFLICT;
  reading.firstActionConflict = reading.sequenceConflict;
  lockFirstAction(PirFirstAction::UNKNOWN,
                  max(evidenceConfidence(firstActionPositiveCount),
                      evidenceConfidence(firstActionNegativeCount)),
                  nowMs,
                  reason);
}

int8_t strongStartLobeSign()
{
  const uint16_t strongDeviationThreshold =
      max(startThreshold,
          static_cast<uint16_t>(FIRST_LOBE_MIN_DEVIATION * 2U));
  const uint16_t strongEnvelopeThreshold =
      max(startThreshold,
          static_cast<uint16_t>(FIRST_LOBE_MIN_ENVELOPE * 2U));
  const int16_t strongSlopeThreshold =
      max(slopeThreshold, static_cast<int16_t>(SLOPE_THRESHOLD));

  const bool strongPositive =
      reading.deviation >= static_cast<int16_t>(strongDeviationThreshold) &&
      reading.envelope >= strongEnvelopeThreshold &&
      reading.slope >= strongSlopeThreshold;
  const bool strongNegative =
      reading.deviation <= -static_cast<int16_t>(strongDeviationThreshold) &&
      reading.envelope >= strongEnvelopeThreshold &&
      reading.slope <= -strongSlopeThreshold;

  if (strongPositive) return +1;
  if (strongNegative) return -1;
  return 0;
}

PirClass resolveTemplateClassWithFirstAction(PirClass templateClass)
{
  if (reading.secondLobeConfirmed)
  {
    if (reading.lobeSequenceState ==
        PirLobeSequenceState::APPROACH_CONFIRMED)
    {
      if (templateClass == PirClass::DEPART)
      {
        reading.sequenceConflict = true;
        reading.firstActionConflict = true;
        firstActionReason = FirstActionReason::TEMPLATE_CONFLICT;
        return PirClass::POSSIBLE_APPROACH;
      }
      return templateClass == PirClass::UNKNOWN
                 ? PirClass::APPROACH
                 : templateClass;
    }
    if (reading.lobeSequenceState ==
        PirLobeSequenceState::DEPART_CONFIRMED)
    {
      if (templateClass == PirClass::APPROACH)
      {
        reading.sequenceConflict = true;
        reading.firstActionConflict = true;
        firstActionReason = FirstActionReason::TEMPLATE_CONFLICT;
        return PirClass::APPROACH;
      }
      return templateClass == PirClass::UNKNOWN
                 ? PirClass::DEPART
                 : templateClass;
    }
  }

  if (!reading.firstActionLocked)
    return templateClass;

  if (firstActionIsApproach(reading.firstAction))
  {
    if (templateClass == PirClass::DEPART)
    {
      reading.firstActionConflict = true;
      firstActionReason = FirstActionReason::TEMPLATE_CONFLICT;
      return PirClass::POSSIBLE_APPROACH;
    }
    if (templateClass == PirClass::UNKNOWN)
      return PirClass::POSSIBLE_APPROACH;
  }
  else if (firstActionIsDepart(reading.firstAction))
  {
    if (templateClass == PirClass::APPROACH)
    {
      reading.firstActionConflict = true;
      firstActionReason = FirstActionReason::TEMPLATE_CONFLICT;
      return PirClass::APPROACH;
    }
    if (templateClass == PirClass::UNKNOWN)
      return PirClass::POSSIBLE_DEPART;
  }

  return templateClass;
}

void classifyCapturedWaveform()
{
  if (completeClassificationDone || eventSampleCount < 20)
    return;
  if (eventSampleCount < PIR_TEMPLATE_LENGTH &&
      reading.eventState != PirEventState::IDLE)
    return;

  reading.approachScore = correlationPermille(
      eventSamples, eventSampleCount, PIR_APPROACH_TEMPLATE);
  reading.departScore = correlationPermille(
      eventSamples, eventSampleCount, PIR_DEPART_TEMPLATE);
  const int16_t best = max(reading.approachScore, reading.departScore);
  const int16_t margin = absolute16(
      static_cast<int16_t>(reading.approachScore - reading.departScore));

  PirClass templateClass = PirClass::UNKNOWN;
  if (best < PIR_MIN_CORRELATION_PERMILLE ||
      margin < PIR_MIN_SCORE_MARGIN_PERMILLE)
  {
    templateClass = PirClass::UNKNOWN;
  }
  else
  {
    templateClass = reading.approachScore > reading.departScore
                        ? PirClass::APPROACH
                        : PirClass::DEPART;
  }
  reading.pirClass = resolveTemplateClassWithFirstAction(templateClass);
  completeClassificationDone = true;
}

void appendEventValue(int16_t deviation)
{
  if (eventSampleCount >= PIR_TEMPLATE_LENGTH)
    return;
  downsampleSum += deviation;
  ++downsampleCount;
  if (downsampleCount < TEMPLATE_DOWNSAMPLE)
    return;
  eventSamples[eventSampleCount++] =
      static_cast<int16_t>(downsampleSum / TEMPLATE_DOWNSAMPLE);
  downsampleSum = 0;
  downsampleCount = 0;
  if (eventSampleCount == PIR_TEMPLATE_LENGTH)
    classifyCapturedWaveform();
}

void beginEvent(uint32_t nowMs, bool fromStableIdle)
{
  reading.eventState = PirEventState::EVENT_ACTIVE;
  ++reading.eventId;
  reading.pirClass = PirClass::UNKNOWN;
  reading.newPhaseType = PirNewPhaseType::NONE;
  reading.firstAction = PirFirstAction::NONE;
  reading.firstActionConfidence = 0;
  reading.firstActionTimeMs = 0;
  reading.firstActionLocked = false;
  reading.firstActionConflict = false;
  reading.lobeSequenceState = PirLobeSequenceState::WAIT_FIRST_LOBE;
  reading.firstLobeSign = 0;
  reading.firstLobeLocked = false;
  reading.secondLobeConfirmed = false;
  reading.sequenceConflict = false;
  reading.firstLobeTimeMs = 0;
  reading.firstLobePeak = 0;
  reading.secondLobePeak = 0;
  reading.approachScore = 0;
  reading.departScore = 0;
  reading.motionDetected = true;
  firstActionStartMs = nowMs;
  firstActionEnabled = fromStableIdle;
  firstActionReason = FirstActionReason::NONE;
  firstActionPositiveCount = 0;
  firstActionNegativeCount = 0;
  complementPositiveCount = 0;
  complementNegativeCount = 0;
  firstActionPositiveSeen = false;
  firstActionNegativeSeen = false;
  eventSampleCount = 0;
  downsampleSum = 0;
  downsampleCount = 0;
  completeClassificationDone = false;
  releaseCount = 0;
  fastEvidenceCount = 0;
  newPhaseEvidenceCount = 0;

  if (!firstActionEnabled)
  {
    const int8_t strongStartSign = strongStartLobeSign();
    if (strongStartSign != 0)
    {
      firstActionEnabled = true;
      lockFirstLobe(strongStartSign,
                    100,
                    nowMs,
                    strongStartSign > 0
                        ? FirstActionReason::POSITIVE_FIRST_WAVE
                        : FirstActionReason::NEGATIVE_FIRST_WAVE);
    }
    else
    {
      reading.firstAction = PirFirstAction::UNKNOWN;
      reading.firstActionLocked = true;
      reading.firstActionTimeMs = nowMs;
      reading.lobeSequenceState = PirLobeSequenceState::SEQUENCE_UNKNOWN;
      firstActionReason = FirstActionReason::UNSTABLE_START;
    }
  }

  const uint8_t oldest = recentCount == EVENT_PREROLL_SAMPLES ? recentIndex : 0;
  for (uint8_t i = 0; i < recentCount; ++i)
  {
    const uint8_t index = static_cast<uint8_t>(
        (oldest + i) % EVENT_PREROLL_SAMPLES);
    appendEventValue(recentDeviation[index]);
  }
}

void finishEvent(uint32_t nowMs)
{
  reading.eventState = PirEventState::IDLE;
  reading.motionDetected = false;
  lastEventEndMs = nowMs;
  if (downsampleCount > 0 && eventSampleCount < PIR_TEMPLATE_LENGTH)
  {
    eventSamples[eventSampleCount++] =
        static_cast<int16_t>(downsampleSum / downsampleCount);
    downsampleCount = 0;
    downsampleSum = 0;
  }
  classifyCapturedWaveform();
  startCount = 0;
  releaseCount = 0;
  fastEvidenceCount = 0;
  firstActionPositiveCount = 0;
  firstActionNegativeCount = 0;
  complementPositiveCount = 0;
  complementNegativeCount = 0;
  firstActionPositiveSeen = false;
  firstActionNegativeSeen = false;
  firstActionEnabled = false;
  newPhaseEvidenceCount = 0;
}

bool isStableIdleBeforeEvent(uint32_t nowMs)
{
  return runState == DetectorRunState::RUNNING &&
         reading.ready &&
         reading.eventState == PirEventState::IDLE &&
         reading.envelope < releaseThreshold &&
         absolute16(reading.deviation) < releaseThreshold &&
         absolute16(reading.slope) < static_cast<uint16_t>(slopeThreshold) &&
         static_cast<uint32_t>(nowMs - lastEventEndMs) >= QUIET_TIME_MS &&
         static_cast<uint32_t>(nowMs - lastMotorChangeMs) > MOTOR_TRANSIENT_MS;
}

void updateFirstActionChannel(uint32_t nowMs)
{
  if (!firstActionEnabled ||
      reading.eventState == PirEventState::IDLE)
    return;

  const uint16_t elapsed = static_cast<uint16_t>(nowMs - firstActionStartMs);
  const uint16_t firstLobeDeviationThreshold =
      max(static_cast<uint16_t>(FIRST_LOBE_MIN_DEVIATION), releaseThreshold);
  const uint16_t firstLobeEnvelopeThreshold =
      max(static_cast<uint16_t>(FIRST_LOBE_MIN_ENVELOPE), releaseThreshold);
  const uint16_t complementDeviationThreshold =
      max(static_cast<uint16_t>(COMPLEMENT_LOBE_MIN_DEVIATION), releaseThreshold);
  const uint16_t complementEnvelopeThreshold =
      max(static_cast<uint16_t>(COMPLEMENT_LOBE_MIN_ENVELOPE), releaseThreshold);

  const bool firstLobeEnvelopeReady =
      reading.envelope >= firstLobeEnvelopeThreshold;
  const bool positiveDeviation =
      reading.deviation >= static_cast<int16_t>(firstLobeDeviationThreshold);
  const bool negativeDeviation =
      reading.deviation <= -static_cast<int16_t>(firstLobeDeviationThreshold);
  // First-lobe polarity is primarily a sign-and-amplitude decision. Requiring
  // same-sign slope here is too strict because the macro event often starts
  // after the first lobe has already reached its shoulder or peak.
  const bool positiveEvidence =
      firstLobeEnvelopeReady && positiveDeviation;
  const bool negativeEvidence =
      firstLobeEnvelopeReady && negativeDeviation;
  const bool complementEnvelopeReady =
      reading.envelope >= complementEnvelopeThreshold;
  const bool complementPositiveEvidence =
      complementEnvelopeReady &&
      reading.deviation >= static_cast<int16_t>(complementDeviationThreshold);
  const bool complementNegativeEvidence =
      complementEnvelopeReady &&
      reading.deviation <= -static_cast<int16_t>(complementDeviationThreshold);

  if (!reading.firstLobeLocked)
  {
    if (elapsed > FIRST_LOBE_WINDOW_MS)
    {
      markSequenceUnknown(nowMs, FirstActionReason::WINDOW_EXPIRED);
      return;
    }

    if (positiveEvidence)
    {
      firstActionPositiveSeen = true;
      if (firstActionPositiveCount < 255) ++firstActionPositiveCount;
    }
    else
      firstActionPositiveCount = 0;

    if (negativeEvidence)
    {
      firstActionNegativeSeen = true;
      if (firstActionNegativeCount < 255) ++firstActionNegativeCount;
    }
    else
      firstActionNegativeCount = 0;

    if (firstActionPositiveSeen && firstActionNegativeSeen &&
        absolute16(static_cast<int16_t>(firstActionPositiveCount) -
                   static_cast<int16_t>(firstActionNegativeCount)) <=
            FIRST_ACTION_CONFLICT_MARGIN)
    {
      markSequenceUnknown(nowMs, FirstActionReason::CONFLICTING_EVIDENCE);
      return;
    }

    if (firstActionNegativeCount >= FIRST_LOBE_EVIDENCE_COUNT)
      lockFirstLobe(-1,
                    evidenceConfidence(firstActionNegativeCount),
                    nowMs,
                    FirstActionReason::NEGATIVE_FIRST_WAVE);
    else if (firstActionPositiveCount >= FIRST_LOBE_EVIDENCE_COUNT)
      lockFirstLobe(+1,
                    evidenceConfidence(firstActionPositiveCount),
                    nowMs,
                    FirstActionReason::POSITIVE_FIRST_WAVE);
    return;
  }

  if (reading.firstLobeSign < 0 && reading.deviation < reading.firstLobePeak)
    reading.firstLobePeak = reading.deviation;
  else if (reading.firstLobeSign > 0 &&
           reading.deviation > reading.firstLobePeak)
    reading.firstLobePeak = reading.deviation;

  if (reading.secondLobeConfirmed)
    return;

  const uint32_t sinceFirstLobe = nowMs - reading.firstLobeTimeMs;
  if (sinceFirstLobe < MIN_COMPLEMENT_LOBE_INTERVAL_MS)
    return;
  if (sinceFirstLobe > MAX_COMPLEMENT_LOBE_INTERVAL_MS)
  {
    if (reading.lobeSequenceState != PirLobeSequenceState::SEQUENCE_UNKNOWN)
      reading.lobeSequenceState = PirLobeSequenceState::SEQUENCE_UNKNOWN;
    return;
  }

  if (reading.lobeSequenceState ==
      PirLobeSequenceState::APPROACH_WAIT_POSITIVE)
  {
    if (complementPositiveEvidence)
    {
      if (complementPositiveCount < 255) ++complementPositiveCount;
      if (reading.deviation > reading.secondLobePeak)
        reading.secondLobePeak = reading.deviation;
    }
    else if (complementPositiveCount > 0)
      --complementPositiveCount;

    if (complementPositiveCount >= COMPLEMENT_LOBE_EVIDENCE_COUNT)
    {
      reading.secondLobeConfirmed = true;
      reading.lobeSequenceState = PirLobeSequenceState::APPROACH_CONFIRMED;
      reading.firstAction = PirFirstAction::APPROACH;
      reading.pirClass = PirClass::APPROACH;
    }
  }
  else if (reading.lobeSequenceState ==
           PirLobeSequenceState::DEPART_WAIT_NEGATIVE)
  {
    if (complementNegativeEvidence)
    {
      if (complementNegativeCount < 255) ++complementNegativeCount;
      if (reading.deviation < reading.secondLobePeak)
        reading.secondLobePeak = reading.deviation;
    }
    else if (complementNegativeCount > 0)
      --complementNegativeCount;

    if (complementNegativeCount >= COMPLEMENT_LOBE_EVIDENCE_COUNT)
    {
      reading.secondLobeConfirmed = true;
      reading.lobeSequenceState = PirLobeSequenceState::DEPART_CONFIRMED;
      reading.firstAction = PirFirstAction::DEPART;
      reading.pirClass = PirClass::DEPART;
    }
  }
}

void updateFastSafetyChannel(int16_t envelopeRise)
{
  if (reading.eventState == PirEventState::IDLE ||
      reading.pirClass == PirClass::APPROACH ||
      reading.pirClass == PirClass::DEPART)
    return;

  // Direction inside a macro event is owned by the lobe-sequence state
  // machine. While it is waiting for or has confirmed the complementary lobe,
  // do not reinterpret that second lobe as the opposite direction.
  if (reading.lobeSequenceState ==
          PirLobeSequenceState::APPROACH_WAIT_POSITIVE ||
      reading.lobeSequenceState ==
          PirLobeSequenceState::DEPART_WAIT_NEGATIVE ||
      reading.lobeSequenceState ==
          PirLobeSequenceState::APPROACH_CONFIRMED ||
      reading.lobeSequenceState ==
          PirLobeSequenceState::DEPART_CONFIRMED ||
      (firstActionEnabled &&
       reading.lobeSequenceState ==
           PirLobeSequenceState::WAIT_FIRST_LOBE))
    return;

  int16_t approachPrefixScore = 0;
  if (eventSampleCount >= 4)
  {
    const uint8_t prefixLength = min(eventSampleCount, static_cast<uint8_t>(10));
    approachPrefixScore = correlationPermille(
        eventSamples, prefixLength, PIR_APPROACH_TEMPLATE);
  }

  const bool negativeFront = reading.deviation <=
                             -static_cast<int16_t>(releaseThreshold);
  const bool strongNegative = reading.deviation <=
                              -static_cast<int16_t>(startThreshold);
  const bool sustainedNegative =
      negativeFront && reading.envelope >= releaseThreshold;
  const bool approachDynamicChange =
      strongNegative ||
      sustainedNegative ||
      (reading.slope <= -slopeThreshold &&
       envelopeRise >= static_cast<int16_t>(envelopeRiseThreshold)) ||
      approachPrefixScore >= 400;

  // Fast channel is now safety-only. It may raise an approach threat when no
  // lobe sequence has already explained this segment, but it must not classify
  // any local positive rebound as POSSIBLE_DEPART. Depart is owned by the
  // first-positive-lobe sequence path.
  if (firstActionIsDepart(reading.firstAction))
    return;

  if (negativeFront && reading.envelope >= releaseThreshold &&
      approachDynamicChange)
  {
    if (fastEvidenceCount < FAST_EVIDENCE_COUNT)
      ++fastEvidenceCount;
  }
  else if (fastEvidenceCount > 0)
  {
    --fastEvidenceCount;
  }

  if (completeClassificationDone)
    return;

  if (fastEvidenceCount >= FAST_EVIDENCE_COUNT &&
      !firstActionIsDepart(reading.firstAction))
    reading.pirClass = PirClass::POSSIBLE_APPROACH;
}

void updateNewPhaseChannel(uint32_t nowMs, int16_t envelopeRise)
{
  if (reading.eventState != PirEventState::EVENT_RECOVERY)
  {
    newPhaseEvidenceCount = 0;
    return;
  }

  if ((reading.lobeSequenceState ==
           PirLobeSequenceState::APPROACH_WAIT_POSITIVE ||
       reading.lobeSequenceState ==
           PirLobeSequenceState::DEPART_WAIT_NEGATIVE) &&
      static_cast<uint32_t>(nowMs - reading.firstLobeTimeMs) <=
          MAX_COMPLEMENT_LOBE_INTERVAL_MS)
  {
    newPhaseEvidenceCount = 0;
    return;
  }

  const bool renewed = reading.envelope >= releaseThreshold &&
                       absolute16(reading.slope) >=
                           static_cast<uint16_t>(slopeThreshold) &&
                       envelopeRise >= static_cast<int16_t>(envelopeRiseThreshold);
  if (renewed)
  {
    if (newPhaseEvidenceCount < NEW_PHASE_EVIDENCE_COUNT)
      ++newPhaseEvidenceCount;
  }
  else if (newPhaseEvidenceCount > 0)
  {
    --newPhaseEvidenceCount;
  }
  if (newPhaseEvidenceCount < NEW_PHASE_EVIDENCE_COUNT)
    return;

  if (static_cast<uint32_t>(nowMs - lastMotorChangeMs) <= MOTOR_TRANSIENT_MS)
    reading.newPhaseType = PirNewPhaseType::UNKNOWN_CHANGE;
  else if (reading.deviation < 0)
    reading.newPhaseType = PirNewPhaseType::NEW_APPROACH_EVIDENCE;
  else if (lastMotorWasRetreat)
    reading.newPhaseType = PirNewPhaseType::SEPARATION_EVIDENCE;
  else
    reading.newPhaseType = PirNewPhaseType::UNKNOWN_CHANGE;
  reading.eventState = PirEventState::EVENT_ACTIVE;
  releaseCount = 0;
  newPhaseEvidenceCount = 0;
}

#if defined(ENABLE_DEBUG_OUTPUT)
uint16_t lastDebugEventId = 0;
PirEventState lastDebugEventState = PirEventState::IDLE;
PirClass lastDebugPirClass = PirClass::UNKNOWN;
PirNewPhaseType lastDebugNewPhaseType = PirNewPhaseType::NONE;
PirFirstAction lastDebugFirstAction = PirFirstAction::NONE;
uint8_t lastDebugFirstActionConfidence = 0;
bool lastDebugFirstActionLocked = false;
bool lastDebugFirstActionConflict = false;
FirstActionReason lastDebugFirstActionReason = FirstActionReason::NONE;
PirLobeSequenceState lastDebugLobeSequenceState =
    PirLobeSequenceState::WAIT_FIRST_LOBE;
int8_t lastDebugFirstLobeSign = 0;
bool lastDebugFirstLobeLocked = false;
bool lastDebugSecondLobeConfirmed = false;
bool lastDebugSequenceConflict = false;

const __FlashStringHelper *eventStateText(PirEventState state)
{
  switch (state)
  {
  case PirEventState::EVENT_ACTIVE: return F("EVENT_ACTIVE");
  case PirEventState::EVENT_RECOVERY: return F("EVENT_RECOVERY");
  default: return F("IDLE");
  }
}

const __FlashStringHelper *classText(PirClass value)
{
  switch (value)
  {
  case PirClass::POSSIBLE_APPROACH: return F("POSSIBLE_APPROACH");
  case PirClass::POSSIBLE_DEPART: return F("POSSIBLE_DEPART");
  case PirClass::APPROACH: return F("APPROACH");
  case PirClass::DEPART: return F("DEPART");
  default: return F("UNKNOWN");
  }
}

const __FlashStringHelper *phaseText(PirNewPhaseType value)
{
  switch (value)
  {
  case PirNewPhaseType::SEPARATION_EVIDENCE: return F("SEPARATION_EVIDENCE");
  case PirNewPhaseType::NEW_APPROACH_EVIDENCE: return F("NEW_APPROACH_EVIDENCE");
  case PirNewPhaseType::UNKNOWN_CHANGE: return F("UNKNOWN_CHANGE");
  default: return F("NONE");
  }
}

const __FlashStringHelper *firstActionText(PirFirstAction value)
{
  switch (value)
  {
  case PirFirstAction::POSSIBLE_APPROACH: return F("POSSIBLE_APPROACH");
  case PirFirstAction::POSSIBLE_DEPART: return F("POSSIBLE_DEPART");
  case PirFirstAction::APPROACH: return F("APPROACH");
  case PirFirstAction::DEPART: return F("DEPART");
  case PirFirstAction::UNKNOWN: return F("UNKNOWN");
  default: return F("NONE");
  }
}

const __FlashStringHelper *firstActionReasonText(FirstActionReason value)
{
  switch (value)
  {
  case FirstActionReason::POSITIVE_FIRST_WAVE: return F("POSITIVE_FIRST_WAVE");
  case FirstActionReason::NEGATIVE_FIRST_WAVE: return F("NEGATIVE_FIRST_WAVE");
  case FirstActionReason::CONFLICTING_EVIDENCE: return F("CONFLICTING_EVIDENCE");
  case FirstActionReason::WINDOW_EXPIRED: return F("WINDOW_EXPIRED");
  case FirstActionReason::UNSTABLE_START: return F("UNSTABLE_START");
  case FirstActionReason::TEMPLATE_CONFLICT: return F("TEMPLATE_CONFLICT");
  default: return F("NONE");
  }
}

const __FlashStringHelper *lobeSequenceText(PirLobeSequenceState value)
{
  switch (value)
  {
  case PirLobeSequenceState::APPROACH_WAIT_POSITIVE:
    return F("APPROACH_WAIT_POSITIVE");
  case PirLobeSequenceState::DEPART_WAIT_NEGATIVE:
    return F("DEPART_WAIT_NEGATIVE");
  case PirLobeSequenceState::APPROACH_CONFIRMED:
    return F("APPROACH_CONFIRMED");
  case PirLobeSequenceState::DEPART_CONFIRMED:
    return F("DEPART_CONFIRMED");
  case PirLobeSequenceState::SEQUENCE_UNKNOWN:
    return F("SEQUENCE_UNKNOWN");
  default:
    return F("WAIT_FIRST_LOBE");
  }
}

void __attribute__((unused)) printDebugHeader()
{
  Serial.println(F("time_ms,raw_adc,filtered_adc,baseline,deviation,slope,envelope,event_id,event_state,approach_score,leave_score,pir_class,new_phase_type,ultrasonic_raw,ultrasonic_median,ultrasonic_valid_count,ultrasonic_confidence,vehicle_state,motor_command"));
}

void __attribute__((unused)) printDebugRow(uint32_t nowMs)
{
  Serial.print(nowMs); Serial.print(',');
  Serial.print(reading.rawAdc); Serial.print(',');
  Serial.print(reading.filteredAdc); Serial.print(',');
  Serial.print(reading.baseline); Serial.print(',');
  Serial.print(reading.deviation); Serial.print(',');
  Serial.print(reading.slope); Serial.print(',');
  Serial.print(reading.envelope); Serial.print(',');
  Serial.print(reading.eventId); Serial.print(',');
  Serial.print(eventStateText(reading.eventState)); Serial.print(',');
  Serial.print(reading.approachScore); Serial.print(',');
  Serial.print(reading.departScore); Serial.print(',');
  Serial.print(classText(reading.pirClass)); Serial.print(',');
  Serial.print(phaseText(reading.newPhaseType));
  // pir.cpp不拥有测距滤波与整车状态，明确输出NA而不虚构数值。
  Serial.println(F(",NA,NA,0,0,UNAVAILABLE,UNAVAILABLE"));
}
#endif

#if defined(ENABLE_DEBUG_OUTPUT)
void printDebugEventHeader()
{
  Serial.println(F("time_ms,event_id,change_type,event_state,pir_class,new_phase_type,first_action,first_action_confidence,first_action_locked,first_action_conflict,first_action_reason,lobe_sequence_state,first_lobe_sign,first_lobe_locked,second_lobe_confirmed,sequence_conflict,first_lobe_time_ms,first_lobe_peak,second_lobe_peak,deviation,slope,envelope,approach_score,depart_score,raw_adc,filtered_adc,baseline"));
}

void resetDebugChangeTracker()
{
  lastDebugEventId = reading.eventId;
  lastDebugEventState = reading.eventState;
  lastDebugPirClass = reading.pirClass;
  lastDebugNewPhaseType = reading.newPhaseType;
  lastDebugFirstAction = reading.firstAction;
  lastDebugFirstActionConfidence = reading.firstActionConfidence;
  lastDebugFirstActionLocked = reading.firstActionLocked;
  lastDebugFirstActionConflict = reading.firstActionConflict;
  lastDebugFirstActionReason = firstActionReason;
  lastDebugLobeSequenceState = reading.lobeSequenceState;
  lastDebugFirstLobeSign = reading.firstLobeSign;
  lastDebugFirstLobeLocked = reading.firstLobeLocked;
  lastDebugSecondLobeConfirmed = reading.secondLobeConfirmed;
  lastDebugSequenceConflict = reading.sequenceConflict;
}

void printChangeType(bool eventIdChanged,
                     bool eventStateChanged,
                     bool classChanged,
                     bool phaseChanged,
                     bool firstActionChanged,
                     bool lobeSequenceChanged)
{
  bool printed = false;
  if (eventIdChanged)
  {
    Serial.print(F("EVENT_START"));
    printed = true;
  }
  if (eventStateChanged)
  {
    if (printed) Serial.print('+');
    if (reading.eventState == PirEventState::EVENT_RECOVERY)
      Serial.print(F("EVENT_RECOVERY"));
    else if (reading.eventState == PirEventState::IDLE)
      Serial.print(F("EVENT_FINISH"));
    else
      Serial.print(F("EVENT_ACTIVE"));
    printed = true;
  }
  if (classChanged)
  {
    if (printed) Serial.print('+');
    Serial.print(F("CLASS_CHANGE"));
    printed = true;
  }
  if (phaseChanged)
  {
    if (printed) Serial.print('+');
    Serial.print(F("PHASE_CHANGE"));
    printed = true;
  }
  if (firstActionChanged)
  {
    if (printed) Serial.print('+');
    Serial.print(F("FIRST_ACTION"));
    printed = true;
  }
  if (lobeSequenceChanged)
  {
    if (printed) Serial.print('+');
    Serial.print(F("LOBE_SEQUENCE"));
  }
}

void printDebugRowIfChanged(uint32_t nowMs)
{
  const bool eventIdChanged = reading.eventId != lastDebugEventId;
  const bool eventStateChanged = reading.eventState != lastDebugEventState;
  const bool classChanged = reading.pirClass != lastDebugPirClass;
  const bool phaseChanged = reading.newPhaseType != lastDebugNewPhaseType;
  const bool firstActionChanged =
      reading.firstAction != lastDebugFirstAction ||
      reading.firstActionConfidence != lastDebugFirstActionConfidence ||
      reading.firstActionLocked != lastDebugFirstActionLocked ||
      reading.firstActionConflict != lastDebugFirstActionConflict ||
      firstActionReason != lastDebugFirstActionReason;
  const bool lobeSequenceChanged =
      reading.lobeSequenceState != lastDebugLobeSequenceState ||
      reading.firstLobeSign != lastDebugFirstLobeSign ||
      reading.firstLobeLocked != lastDebugFirstLobeLocked ||
      reading.secondLobeConfirmed != lastDebugSecondLobeConfirmed ||
      reading.sequenceConflict != lastDebugSequenceConflict;
  if (!eventIdChanged && !eventStateChanged && !classChanged &&
      !phaseChanged && !firstActionChanged && !lobeSequenceChanged)
    return;

  Serial.print(nowMs); Serial.print(',');
  Serial.print(reading.eventId); Serial.print(',');
  printChangeType(eventIdChanged, eventStateChanged, classChanged,
                  phaseChanged, firstActionChanged, lobeSequenceChanged);
  Serial.print(',');
  Serial.print(eventStateText(reading.eventState)); Serial.print(',');
  Serial.print(classText(reading.pirClass)); Serial.print(',');
  Serial.print(phaseText(reading.newPhaseType)); Serial.print(',');
  Serial.print(firstActionText(reading.firstAction)); Serial.print(',');
  Serial.print(reading.firstActionConfidence); Serial.print(',');
  Serial.print(reading.firstActionLocked ? 1 : 0); Serial.print(',');
  Serial.print(reading.firstActionConflict ? 1 : 0); Serial.print(',');
  Serial.print(firstActionReasonText(firstActionReason)); Serial.print(',');
  Serial.print(lobeSequenceText(reading.lobeSequenceState)); Serial.print(',');
  Serial.print(reading.firstLobeSign); Serial.print(',');
  Serial.print(reading.firstLobeLocked ? 1 : 0); Serial.print(',');
  Serial.print(reading.secondLobeConfirmed ? 1 : 0); Serial.print(',');
  Serial.print(reading.sequenceConflict ? 1 : 0); Serial.print(',');
  Serial.print(reading.firstLobeTimeMs); Serial.print(',');
  Serial.print(reading.firstLobePeak); Serial.print(',');
  Serial.print(reading.secondLobePeak); Serial.print(',');
  Serial.print(reading.deviation); Serial.print(',');
  Serial.print(reading.slope); Serial.print(',');
  Serial.print(reading.envelope); Serial.print(',');
  Serial.print(reading.approachScore); Serial.print(',');
  Serial.print(reading.departScore); Serial.print(',');
  Serial.print(reading.rawAdc); Serial.print(',');
  Serial.print(reading.filteredAdc); Serial.print(',');
  Serial.println(reading.baseline);

  resetDebugChangeTracker();
}
#endif

void startCalibration(uint32_t nowMs)
{
  runState = DetectorRunState::CALIBRATING;
  calibrationStartMs = nowMs;
  calibrationRaw.reset();
  calibrationDifference.reset();
  previousRawKnown = false;
  medianCount = 0;
  medianIndex = 0;
  reading.ready = false;
  stableIdleReady = false;
}

void finishCalibration(uint32_t nowMs)
{
  const uint16_t span = static_cast<uint16_t>(
      calibrationRaw.maximum - calibrationRaw.minimum);
  if (calibrationRaw.count < CALIBRATION_MIN_SAMPLES ||
      span > CALIBRATION_MAX_SPAN)
  {
    Serial.print(F("PIR calibration disturbed (samples="));
    Serial.print(calibrationRaw.count);
    Serial.print(F("/"));
    Serial.print(CALIBRATION_MIN_SAMPLES);
    Serial.print(F(", span="));
    Serial.print(span);
    Serial.print(F("/"));
    Serial.print(CALIBRATION_MAX_SPAN);
    Serial.println(F("); restarting. Keep the sensing area still."));
    startCalibration(nowMs);
    return;
  }

  const float sigma = calibrationRaw.standardDeviation();
  const float sigmaDifference = calibrationDifference.standardDeviation();
  startThreshold = max(
      EVENT_START_THRESHOLD,
      static_cast<uint16_t>(ceil(4.0F * sigma)));
  releaseThreshold = max(
      EVENT_RELEASE_THRESHOLD,
      static_cast<uint16_t>(ceil(2.0F * sigma)));
  if (releaseThreshold >= startThreshold)
    releaseThreshold = static_cast<uint16_t>(startThreshold - 1U);
  slopeThreshold = max(
      SLOPE_THRESHOLD,
      static_cast<int16_t>(ceil(4.0F * sigmaDifference)));
  envelopeRiseThreshold = max(
      ENVELOPE_RISE_THRESHOLD,
      static_cast<uint16_t>(ceil(2.0F * sigmaDifference)));

  const int16_t initial = static_cast<int16_t>(calibrationRaw.mean + 0.5F);
  baselineQ8 = static_cast<int32_t>(initial) << 8;
  filteredQ8 = baselineQ8;
  envelopeQ8 = 0;
  previousDeviation = 0;
  previousEnvelope = 0;
  for (uint8_t i = 0; i < MEDIAN_WINDOW_SIZE; ++i)
    medianWindow[i] = static_cast<uint16_t>(initial);
  medianCount = MEDIAN_WINDOW_SIZE;
  medianIndex = 0;
  recentCount = 0;
  recentIndex = 0;
  reading.eventState = PirEventState::IDLE;
  reading.pirClass = PirClass::UNKNOWN;
  reading.newPhaseType = PirNewPhaseType::NONE;
  reading.firstAction = PirFirstAction::NONE;
  reading.firstActionConfidence = 0;
  reading.firstActionTimeMs = 0;
  reading.firstActionLocked = false;
  reading.firstActionConflict = false;
  reading.lobeSequenceState = PirLobeSequenceState::WAIT_FIRST_LOBE;
  reading.firstLobeSign = 0;
  reading.firstLobeLocked = false;
  reading.secondLobeConfirmed = false;
  reading.sequenceConflict = false;
  reading.firstLobeTimeMs = 0;
  reading.firstLobePeak = 0;
  reading.secondLobePeak = 0;
  reading.motionDetected = false;
  reading.ready = true;
  lastEventEndMs = nowMs - QUIET_TIME_MS;
  stableIdleReady = true;
  runState = DetectorRunState::RUNNING;
  Serial.print(F("PIR ready: baseline="));
  Serial.print(initial);
  Serial.print(F(", start="));
  Serial.print(startThreshold);
  Serial.print(F(", release="));
  Serial.println(releaseThreshold);
#if defined(ENABLE_DEBUG_OUTPUT)
  resetDebugChangeTracker();
  printDebugEventHeader();
#endif
}

void processSample(uint32_t nowMs, int16_t raw)
{
  const int16_t median = static_cast<int16_t>(pushMedian(raw));
  filteredQ8 += ((static_cast<int32_t>(median) << 8) - filteredQ8) *
                FILTER_COEFFICIENT_Q8 / 256L;
  reading.rawAdc = raw;
  reading.filteredAdc = static_cast<int16_t>((filteredQ8 + 128L) >> 8);
  reading.baseline = static_cast<int16_t>((baselineQ8 + 128L) >> 8);
  reading.deviation = static_cast<int16_t>(
      reading.filteredAdc - reading.baseline);
  reading.slope = static_cast<int16_t>(
      reading.deviation - previousDeviation);
  envelopeQ8 += ((static_cast<int32_t>(absolute16(reading.deviation)) << 8) -
                 envelopeQ8) * ENVELOPE_COEFFICIENT_Q8 / 256L;
  reading.envelope = static_cast<uint16_t>((envelopeQ8 + 128L) >> 8);
  const int16_t envelopeRise = static_cast<int16_t>(
      reading.envelope - previousEnvelope);
  pushRecentDeviation(reading.deviation);

  bool eventStartedNow = false;
  const bool stableBeforeEvent = stableIdleReady;
  if (reading.eventState == PirEventState::IDLE)
  {
    if (reading.envelope >= startThreshold)
    {
      if (startCount < EVENT_START_COUNT) ++startCount;
    }
    else
      startCount = 0;
    if (startCount >= EVENT_START_COUNT)
    {
      beginEvent(nowMs, stableBeforeEvent);
      eventStartedNow = true;
    }
  }
  else
  {
    appendEventValue(reading.deviation);
    if (reading.envelope < releaseThreshold)
    {
      if (releaseCount < 255) ++releaseCount;
    }
    else
      releaseCount = 0;

    if (reading.eventState == PirEventState::EVENT_ACTIVE &&
        releaseCount >= EVENT_RELEASE_COUNT)
    {
      reading.eventState = PirEventState::EVENT_RECOVERY;
      recoveryStartMs = nowMs;
    }
    else if (reading.eventState == PirEventState::EVENT_RECOVERY &&
             reading.envelope >= startThreshold)
    {
      reading.eventState = PirEventState::EVENT_ACTIVE;
      releaseCount = 0;
    }

    if (reading.eventState == PirEventState::EVENT_RECOVERY &&
        static_cast<uint32_t>(nowMs - recoveryStartMs) >= QUIET_TIME_MS)
      finishEvent(nowMs);
  }

  if (eventStartedNow || reading.eventState != PirEventState::IDLE)
  {
    updateFirstActionChannel(nowMs);
    updateFastSafetyChannel(envelopeRise);
    updateNewPhaseChannel(nowMs, envelopeRise);
  }

  if (reading.eventState == PirEventState::IDLE &&
      reading.envelope < releaseThreshold &&
      static_cast<uint32_t>(nowMs - lastEventEndMs) >= QUIET_TIME_MS)
  {
    baselineQ8 += (filteredQ8 - baselineQ8) / BASELINE_UPDATE_RATE;
  }

  stableIdleReady = isStableIdleBeforeEvent(nowMs);

  previousDeviation = reading.deviation;
  previousEnvelope = reading.envelope;
#if defined(ENABLE_DEBUG_OUTPUT)
  printDebugRowIfChanged(nowMs);
#endif
}
} // namespace

void pirBegin()
{
  pinMode(PIR_PIN, INPUT);
  reading = {};
  reading.eventState = PirEventState::IDLE;
  reading.pirClass = PirClass::UNKNOWN;
  reading.newPhaseType = PirNewPhaseType::NONE;
  reading.firstAction = PirFirstAction::NONE;
  reading.firstActionConfidence = 0;
  reading.firstActionTimeMs = 0;
  reading.firstActionLocked = false;
  reading.firstActionConflict = false;
  reading.lobeSequenceState = PirLobeSequenceState::WAIT_FIRST_LOBE;
  reading.firstLobeSign = 0;
  reading.firstLobeLocked = false;
  reading.secondLobeConfirmed = false;
  reading.sequenceConflict = false;
  reading.firstLobeTimeMs = 0;
  reading.firstLobePeak = 0;
  reading.secondLobePeak = 0;
  const uint32_t nowMs = millis();
  lastSampleMs = nowMs;
  startCalibration(nowMs);
  Serial.println(F("PIR calibration: keep the sensing area still for 5 seconds."));
}

void pirUpdate()
{
  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastSampleMs) < SAMPLE_INTERVAL_MS)
    return;
  // 不伪造补采样；循环被阻塞时只记录真实取得的一点。
  lastSampleMs = nowMs;
  const int16_t raw = static_cast<int16_t>(analogRead(PIR_PIN));

  if (runState == DetectorRunState::CALIBRATING)
  {
    calibrationRaw.add(raw);
    if (previousRawKnown)
      calibrationDifference.add(static_cast<int16_t>(raw - previousRaw));
    previousRaw = raw;
    previousRawKnown = true;
    reading.rawAdc = raw;
    if (static_cast<uint32_t>(nowMs - calibrationStartMs) >=
        CALIBRATION_TIME_MS)
      finishCalibration(nowMs);
    return;
  }

  processSample(nowMs, raw);
}

bool pirReady()
{
  return reading.ready;
}

const PirReading &pirGetReading()
{
  return reading;
}

uint16_t pirGetStartThreshold()
{
  return startThreshold;
}

bool pirHasApproachThreat()
{
  return reading.pirClass == PirClass::POSSIBLE_APPROACH ||
         reading.pirClass == PirClass::APPROACH ||
         reading.firstAction == PirFirstAction::POSSIBLE_APPROACH ||
         reading.firstAction == PirFirstAction::APPROACH ||
         reading.lobeSequenceState ==
             PirLobeSequenceState::APPROACH_WAIT_POSITIVE ||
         reading.lobeSequenceState ==
             PirLobeSequenceState::APPROACH_CONFIRMED ||
         reading.firstActionConflict ||
         reading.sequenceConflict ||
         reading.newPhaseType == PirNewPhaseType::NEW_APPROACH_EVIDENCE;
}

void pirNotifyMotorChange(bool retreating)
{
  lastMotorChangeMs = millis();
  lastMotorWasRetreat = retreating;
}
