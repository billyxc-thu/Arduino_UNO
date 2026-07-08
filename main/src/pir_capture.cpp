#include <Arduino.h>

#include "programs.h"

namespace
{
constexpr uint8_t PIR_CAPTURE_PIN = A2;
constexpr uint16_t CAPTURE_SAMPLE_INTERVAL_MS = 50;
constexpr uint8_t MEDIAN_WINDOW_SIZE = 3;
constexpr uint8_t FILTER_COEFFICIENT_Q8 = 90;  // 90/256 ~= 0.35
constexpr uint16_t BASELINE_UPDATE_RATE = 256;
constexpr uint8_t ENVELOPE_COEFFICIENT_Q8 = 64; // 64/256 = 0.25

// These thresholds are intentionally only for online annotation of the capture.
// The raw waveform columns are the source of truth for later offline analysis.
constexpr int16_t LOBE_DEVIATION_THRESHOLD = 25;
constexpr uint16_t LOBE_ENVELOPE_THRESHOLD = 20;
constexpr uint8_t LOBE_EVIDENCE_COUNT = 2;
constexpr uint16_t MIN_COMPLEMENT_INTERVAL_MS = 150;
constexpr uint16_t MAX_COMPLEMENT_INTERVAL_MS = 8000;

enum class ExpectedAction : uint8_t
{
  NONE,
  APPROACH,
  DEPART
};

enum class CaptureState : uint8_t
{
  IDLE,
  RECORDING
};

enum class SequenceState : uint8_t
{
  WAIT_FIRST_LOBE,
  APPROACH_WAIT_POSITIVE,
  DEPART_WAIT_NEGATIVE,
  APPROACH_CONFIRMED,
  DEPART_CONFIRMED,
  UNKNOWN
};

CaptureState captureState = CaptureState::IDLE;
ExpectedAction expectedAction = ExpectedAction::NONE;
SequenceState sequenceState = SequenceState::WAIT_FIRST_LOBE;

uint32_t lastSampleMs = 0;
uint32_t captureStartMs = 0;
uint32_t firstLobeTimeMs = 0;
uint16_t sampleCount = 0;
uint8_t approachTrialCount = 0;
uint8_t departTrialCount = 0;
uint8_t currentTrial = 0;

uint16_t medianWindow[MEDIAN_WINDOW_SIZE] = {};
uint8_t medianIndex = 0;
uint8_t medianCount = 0;
int32_t filteredQ8 = 0;
int32_t baselineQ8 = 0;
int32_t envelopeQ8 = 0;
int16_t previousDeviation = 0;
bool initialized = false;

uint8_t positiveCount = 0;
uint8_t negativeCount = 0;
uint8_t complementPositiveCount = 0;
uint8_t complementNegativeCount = 0;
int8_t firstLobeSign = 0;
int16_t firstLobePeak = 0;
int16_t secondLobePeak = 0;

char commandBuffer[48] = {};
uint8_t commandLength = 0;

uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c)
{
  if (a > b)
  {
    const uint16_t t = a;
    a = b;
    b = t;
  }
  if (b > c)
  {
    const uint16_t t = b;
    b = c;
    c = t;
  }
  return a > b ? a : b;
}

uint16_t pushMedian(uint16_t raw)
{
  medianWindow[medianIndex] = raw;
  medianIndex = static_cast<uint8_t>((medianIndex + 1U) % MEDIAN_WINDOW_SIZE);
  if (medianCount < MEDIAN_WINDOW_SIZE) ++medianCount;
  if (medianCount < MEDIAN_WINDOW_SIZE) return raw;
  return medianOf3(medianWindow[0], medianWindow[1], medianWindow[2]);
}

uint16_t absolute16(int16_t value)
{
  return static_cast<uint16_t>(value < 0 ? -static_cast<int32_t>(value) : value);
}

const __FlashStringHelper *expectedText(ExpectedAction value)
{
  switch (value)
  {
  case ExpectedAction::APPROACH: return F("APPROACH");
  case ExpectedAction::DEPART: return F("DEPART");
  default: return F("NONE");
  }
}

const __FlashStringHelper *sequenceText(SequenceState value)
{
  switch (value)
  {
  case SequenceState::APPROACH_WAIT_POSITIVE: return F("APPROACH_WAIT_POSITIVE");
  case SequenceState::DEPART_WAIT_NEGATIVE: return F("DEPART_WAIT_NEGATIVE");
  case SequenceState::APPROACH_CONFIRMED: return F("APPROACH");
  case SequenceState::DEPART_CONFIRMED: return F("DEPART");
  case SequenceState::UNKNOWN: return F("UNKNOWN");
  default: return F("WAIT_FIRST_LOBE");
  }
}

const __FlashStringHelper *detectedText()
{
  switch (sequenceState)
  {
  case SequenceState::APPROACH_WAIT_POSITIVE: return F("POSSIBLE_APPROACH");
  case SequenceState::DEPART_WAIT_NEGATIVE: return F("POSSIBLE_DEPART");
  case SequenceState::APPROACH_CONFIRMED: return F("APPROACH");
  case SequenceState::DEPART_CONFIRMED: return F("DEPART");
  case SequenceState::UNKNOWN: return F("UNKNOWN");
  default: return F("UNKNOWN");
  }
}

void uppercaseInPlace(char *text)
{
  for (char *p = text; *p != '\0'; ++p)
  {
    if (*p >= 'a' && *p <= 'z')
      *p = static_cast<char>(*p - 'a' + 'A');
    else if (*p == ',')
      *p = ' ';
  }
}

char *skipSpaces(char *text)
{
  while (*text == ' ' || *text == '\t') ++text;
  return text;
}

bool startsWith(const char *text, const char *prefix)
{
  while (*prefix != '\0')
  {
    if (*text++ != *prefix++) return false;
  }
  return true;
}

void resetSequence()
{
  sequenceState = SequenceState::WAIT_FIRST_LOBE;
  positiveCount = 0;
  negativeCount = 0;
  complementPositiveCount = 0;
  complementNegativeCount = 0;
  firstLobeSign = 0;
  firstLobeTimeMs = 0;
  firstLobePeak = 0;
  secondLobePeak = 0;
}

void updateAnnotation(uint32_t nowMs,
                      int16_t deviation,
                      uint16_t envelope)
{
  const bool activeEnough = envelope >= LOBE_ENVELOPE_THRESHOLD;
  const bool positive = activeEnough && deviation >= LOBE_DEVIATION_THRESHOLD;
  const bool negative = activeEnough && deviation <= -LOBE_DEVIATION_THRESHOLD;

  if (sequenceState == SequenceState::WAIT_FIRST_LOBE)
  {
    if (positive)
    {
      if (positiveCount < 255) ++positiveCount;
    }
    else
      positiveCount = 0;

    if (negative)
    {
      if (negativeCount < 255) ++negativeCount;
    }
    else
      negativeCount = 0;

    if (positiveCount >= LOBE_EVIDENCE_COUNT)
    {
      firstLobeSign = +1;
      firstLobeTimeMs = nowMs;
      firstLobePeak = deviation;
      sequenceState = SequenceState::DEPART_WAIT_NEGATIVE;
    }
    else if (negativeCount >= LOBE_EVIDENCE_COUNT)
    {
      firstLobeSign = -1;
      firstLobeTimeMs = nowMs;
      firstLobePeak = deviation;
      sequenceState = SequenceState::APPROACH_WAIT_POSITIVE;
    }
    return;
  }

  if (firstLobeSign > 0 && deviation > firstLobePeak)
    firstLobePeak = deviation;
  else if (firstLobeSign < 0 && deviation < firstLobePeak)
    firstLobePeak = deviation;

  if (sequenceState == SequenceState::APPROACH_CONFIRMED ||
      sequenceState == SequenceState::DEPART_CONFIRMED ||
      sequenceState == SequenceState::UNKNOWN)
    return;

  const uint32_t sinceFirst = nowMs - firstLobeTimeMs;
  if (sinceFirst < MIN_COMPLEMENT_INTERVAL_MS) return;
  if (sinceFirst > MAX_COMPLEMENT_INTERVAL_MS)
  {
    sequenceState = SequenceState::UNKNOWN;
    return;
  }

  if (sequenceState == SequenceState::APPROACH_WAIT_POSITIVE)
  {
    if (positive)
    {
      if (complementPositiveCount < 255) ++complementPositiveCount;
      if (deviation > secondLobePeak) secondLobePeak = deviation;
    }
    else if (complementPositiveCount > 0)
      --complementPositiveCount;

    if (complementPositiveCount >= LOBE_EVIDENCE_COUNT)
      sequenceState = SequenceState::APPROACH_CONFIRMED;
  }
  else if (sequenceState == SequenceState::DEPART_WAIT_NEGATIVE)
  {
    if (negative)
    {
      if (complementNegativeCount < 255) ++complementNegativeCount;
      if (deviation < secondLobePeak) secondLobePeak = deviation;
    }
    else if (complementNegativeCount > 0)
      --complementNegativeCount;

    if (complementNegativeCount >= LOBE_EVIDENCE_COUNT)
      sequenceState = SequenceState::DEPART_CONFIRMED;
  }
}

void printCsvHeader()
{
  Serial.println(F("sample_ms,elapsed_ms,trial,expected_action,raw_adc,filtered_adc,baseline,deviation,slope,envelope,first_lobe_sign,sequence_state,detected_state,first_lobe_peak,second_lobe_peak"));
}

void printSample(uint32_t nowMs,
                 int16_t raw,
                 int16_t filtered,
                 int16_t baseline,
                 int16_t deviation,
                 int16_t slope,
                 uint16_t envelope)
{
  Serial.print(nowMs); Serial.print(',');
  Serial.print(static_cast<uint32_t>(nowMs - captureStartMs)); Serial.print(',');
  Serial.print(currentTrial); Serial.print(',');
  Serial.print(expectedText(expectedAction)); Serial.print(',');
  Serial.print(raw); Serial.print(',');
  Serial.print(filtered); Serial.print(',');
  Serial.print(baseline); Serial.print(',');
  Serial.print(deviation); Serial.print(',');
  Serial.print(slope); Serial.print(',');
  Serial.print(envelope); Serial.print(',');
  Serial.print(firstLobeSign); Serial.print(',');
  Serial.print(sequenceText(sequenceState)); Serial.print(',');
  Serial.print(detectedText()); Serial.print(',');
  Serial.print(firstLobePeak); Serial.print(',');
  Serial.println(secondLobePeak);
}

void startCapture(ExpectedAction action)
{
  if (captureState == CaptureState::RECORDING)
  {
    Serial.println(F("# ERROR,already_recording"));
    return;
  }

  expectedAction = action;
  currentTrial = action == ExpectedAction::APPROACH
                     ? static_cast<uint8_t>(++approachTrialCount)
                     : static_cast<uint8_t>(++departTrialCount);
  sampleCount = 0;
  captureStartMs = millis();
  previousDeviation = 0;
  envelopeQ8 = 0;
  resetSequence();
  captureState = CaptureState::RECORDING;

  Serial.print(F("# BEGIN,trial="));
  Serial.print(currentTrial);
  Serial.print(F(",expected_action="));
  Serial.print(expectedText(expectedAction));
  Serial.print(F(",start_ms="));
  Serial.println(captureStartMs);
  printCsvHeader();
}

void stopCapture()
{
  if (captureState != CaptureState::RECORDING)
  {
    Serial.println(F("# ERROR,not_recording"));
    return;
  }

  const uint32_t nowMs = millis();
  Serial.print(F("# END,trial="));
  Serial.print(currentTrial);
  Serial.print(F(",expected_action="));
  Serial.print(expectedText(expectedAction));
  Serial.print(F(",duration_ms="));
  Serial.print(static_cast<uint32_t>(nowMs - captureStartMs));
  Serial.print(F(",samples="));
  Serial.print(sampleCount);
  Serial.print(F(",detected_state="));
  Serial.print(detectedText());
  Serial.print(F(",first_lobe_sign="));
  Serial.print(firstLobeSign);
  Serial.print(F(",first_lobe_peak="));
  Serial.print(firstLobePeak);
  Serial.print(F(",second_lobe_peak="));
  Serial.println(secondLobePeak);

  captureState = CaptureState::IDLE;
  expectedAction = ExpectedAction::NONE;
}

void printHelp()
{
  Serial.println(F("# PIR_CAPTURE_READY"));
  Serial.println(F("# Commands: a=START_APPROACH | d=START_DEPART | s=STOP | STATUS | HELP"));
  Serial.println(F("# Waveform CSV is printed only between START and STOP."));
}

void printStatus()
{
  Serial.print(F("# STATUS,recording="));
  Serial.print(captureState == CaptureState::RECORDING ? 1 : 0);
  Serial.print(F(",approach_trials="));
  Serial.print(approachTrialCount);
  Serial.print(F(",depart_trials="));
  Serial.print(departTrialCount);
  Serial.print(F(",baseline="));
  Serial.println(static_cast<int16_t>((baselineQ8 + 128L) >> 8));
}

void processCommand(char *command)
{
  uppercaseInPlace(command);
  char *text = skipSpaces(command);

  if (startsWith(text, "A") && text[1] == '\0')
    startCapture(ExpectedAction::APPROACH);
  else if (startsWith(text, "D") && text[1] == '\0')
    startCapture(ExpectedAction::DEPART);
  else if (startsWith(text, "S") && text[1] == '\0')
    stopCapture();
  else if (startsWith(text, "START"))
  {
    text = skipSpaces(text + 5);
    if (startsWith(text, "APPROACH") || startsWith(text, "A"))
      startCapture(ExpectedAction::APPROACH);
    else if (startsWith(text, "DEPART") || startsWith(text, "D"))
      startCapture(ExpectedAction::DEPART);
    else
      Serial.println(F("# ERROR,use_START_APPROACH_or_START_DEPART"));
  }
  else if (startsWith(text, "STOP"))
    stopCapture();
  else if (startsWith(text, "STATUS"))
    printStatus();
  else if (startsWith(text, "HELP"))
    printHelp();
  else if (*text != '\0')
    Serial.println(F("# ERROR,unknown_command"));
}

void readCommands()
{
  while (Serial.available() > 0)
  {
    const char ch = static_cast<char>(Serial.read());
    if (commandLength == 0 &&
        (ch == 'a' || ch == 'A' ||
         ch == 'd' || ch == 'D' ||
         ch == 's' || ch == 'S'))
    {
      commandBuffer[0] = ch;
      commandBuffer[1] = '\0';
      processCommand(commandBuffer);
      continue;
    }

    if (ch == '\r' || ch == '\n')
    {
      if (commandLength > 0)
      {
        commandBuffer[commandLength] = '\0';
        processCommand(commandBuffer);
        commandLength = 0;
      }
    }
    else if (commandLength + 1U < sizeof(commandBuffer))
    {
      commandBuffer[commandLength++] = ch;
    }
  }
}

void updateSample()
{
  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastSampleMs) < CAPTURE_SAMPLE_INTERVAL_MS)
    return;
  lastSampleMs = nowMs;

  const int16_t raw = static_cast<int16_t>(analogRead(PIR_CAPTURE_PIN));
  if (!initialized)
  {
    filteredQ8 = static_cast<int32_t>(raw) << 8;
    baselineQ8 = filteredQ8;
    previousDeviation = 0;
    for (uint8_t i = 0; i < MEDIAN_WINDOW_SIZE; ++i)
      medianWindow[i] = static_cast<uint16_t>(raw);
    medianCount = MEDIAN_WINDOW_SIZE;
    initialized = true;
  }

  const int16_t median = static_cast<int16_t>(pushMedian(raw));
  filteredQ8 += ((static_cast<int32_t>(median) << 8) - filteredQ8) *
                FILTER_COEFFICIENT_Q8 / 256L;

  const int16_t filtered = static_cast<int16_t>((filteredQ8 + 128L) >> 8);
  const int16_t baseline = static_cast<int16_t>((baselineQ8 + 128L) >> 8);
  const int16_t deviation = static_cast<int16_t>(filtered - baseline);
  const int16_t slope = static_cast<int16_t>(deviation - previousDeviation);
  envelopeQ8 += ((static_cast<int32_t>(absolute16(deviation)) << 8) -
                 envelopeQ8) * ENVELOPE_COEFFICIENT_Q8 / 256L;
  const uint16_t envelope = static_cast<uint16_t>((envelopeQ8 + 128L) >> 8);

  if (captureState == CaptureState::RECORDING)
  {
    updateAnnotation(nowMs, deviation, envelope);
    printSample(nowMs, raw, filtered, baseline, deviation, slope, envelope);
    if (sampleCount < 65535U) ++sampleCount;
  }
  else if (envelope < LOBE_ENVELOPE_THRESHOLD)
  {
    baselineQ8 += (filteredQ8 - baselineQ8) / BASELINE_UPDATE_RATE;
    envelopeQ8 += (0 - envelopeQ8) / 16L;
  }

  previousDeviation = deviation;
}
} // namespace

void pirCaptureBegin()
{
  pinMode(PIR_CAPTURE_PIN, INPUT);
  lastSampleMs = millis();
  printHelp();
}

void pirCaptureUpdate()
{
  readCommands();
  updateSample();
}
