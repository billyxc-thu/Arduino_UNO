#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

#include "programs.h"

namespace
{
struct WheelPins
{
  uint8_t in1;
  uint8_t in2;
  uint8_t pwm;
  bool inverted;
};

// Same hardware map as the real motor controller, but kept in this standalone
// test module so motorUpdate() and the final control state machine are unused.
constexpr WheelPins LF_WHEEL = {2, 4, 3, true};
constexpr WheelPins LR_WHEEL = {7, 8, 5, false};
constexpr WheelPins RF_WHEEL = {12, 13, 11, true};
constexpr WheelPins RR_WHEEL = {10, 9, 6, false};

// Wheel speed debug values. Positive values mean forward, negative values mean
// backward, and the absolute value is the Arduino PWM command from 0 to 255.
constexpr int16_t LF_FORWARD_PWM = 0;
constexpr int16_t LR_FORWARD_PWM = 0;
constexpr int16_t RF_FORWARD_PWM = 0;
constexpr int16_t RR_FORWARD_PWM = 0;

constexpr int16_t LF_BACKWARD_PWM = -0;
constexpr int16_t LR_BACKWARD_PWM = -0;
constexpr int16_t RF_BACKWARD_PWM = -0;
constexpr int16_t RR_BACKWARD_PWM = -0;

constexpr uint32_t FORWARD_TIME_MS = 5000UL;
constexpr uint32_t BACKWARD_TIME_MS = 5000UL;
constexpr uint32_t SERIAL_REPORT_INTERVAL_MS = 1000UL;
constexpr uint8_t SERIAL_LINE_CAPACITY = 48;

enum class MotorTestStage : uint8_t
{
  STOPPED,
  MANUAL,
  FORWARD,
  BACKWARD,
  DONE
};

MotorTestStage stage = MotorTestStage::STOPPED;
uint32_t stageStartedMs = 0;
uint32_t lastPrintMs = 0;
char serialLine[SERIAL_LINE_CAPACITY] = {};
uint8_t serialLineLength = 0;
int16_t currentLfPwm = 0;
int16_t currentLrPwm = 0;
int16_t currentRfPwm = 0;
int16_t currentRrPwm = 0;

void setupWheelPins(const WheelPins &wheel)
{
  pinMode(wheel.in1, OUTPUT);
  pinMode(wheel.in2, OUTPUT);
  pinMode(wheel.pwm, OUTPUT);
}

void setWheel(const WheelPins &wheel, int16_t signedPwm)
{
  int16_t command = signedPwm;
  if (command > 255) command = 255;
  if (command < -255) command = -255;

  if (command == 0)
  {
    analogWrite(wheel.pwm, 0);
    digitalWrite(wheel.in1, LOW);
    digitalWrite(wheel.in2, LOW);
    return;
  }

  bool forward = command > 0;
  if (wheel.inverted) forward = !forward;

  digitalWrite(wheel.in1, forward ? HIGH : LOW);
  digitalWrite(wheel.in2, forward ? LOW : HIGH);
  analogWrite(wheel.pwm, command > 0 ? command : -command);
}

int16_t clampPwm(int16_t pwm)
{
  if (pwm > 255) return 255;
  if (pwm < -255) return -255;
  return pwm;
}

void applyWheelCommandsRaw(int16_t lf, int16_t lr, int16_t rf, int16_t rr)
{
  setWheel(LF_WHEEL, lf);
  setWheel(LR_WHEEL, lr);
  setWheel(RF_WHEEL, rf);
  setWheel(RR_WHEEL, rr);
}

void applyWheelCommands(int16_t lf, int16_t lr, int16_t rf, int16_t rr)
{
  currentLfPwm = clampPwm(lf);
  currentLrPwm = clampPwm(lr);
  currentRfPwm = clampPwm(rf);
  currentRrPwm = clampPwm(rr);
  applyWheelCommandsRaw(currentLfPwm,
                        currentLrPwm,
                        currentRfPwm,
                        currentRrPwm);
}

void stopAllMotors()
{
  applyWheelCommands(0, 0, 0, 0);
}

const __FlashStringHelper *stageText()
{
  switch (stage)
  {
  case MotorTestStage::STOPPED: return F("STOPPED");
  case MotorTestStage::MANUAL: return F("MANUAL");
  case MotorTestStage::FORWARD: return F("AUTO_FORWARD");
  case MotorTestStage::BACKWARD: return F("AUTO_BACKWARD");
  case MotorTestStage::DONE: return F("AUTO_DONE");
  default: return F("UNKNOWN");
  }
}

void printWheelSpeeds(const __FlashStringHelper *label)
{
  Serial.print(label);
  Serial.print(F(",stage="));
  Serial.print(stageText());
  Serial.print(F(",lf="));
  Serial.print(currentLfPwm);
  Serial.print(F(",lr="));
  Serial.print(currentLrPwm);
  Serial.print(F(",rf="));
  Serial.print(currentRfPwm);
  Serial.print(F(",rr="));
  Serial.println(currentRrPwm);
}

void printHex8(uint8_t value)
{
  Serial.print(F("0x"));
  if (value < 16)
    Serial.print('0');
  Serial.print(value, HEX);
}

void printTimerRegisters()
{
  uint8_t tccr0a = 0;
  uint8_t tccr0b = 0;
  uint8_t tcnt0 = 0;
  uint8_t ocr0a = 0;
  uint8_t ocr0b = 0;
  uint8_t timsk0 = 0;
  uint8_t tifr0 = 0;
  uint8_t tccr2a = 0;
  uint8_t tccr2b = 0;
  uint8_t tcnt2 = 0;
  uint8_t ocr2a = 0;
  uint8_t ocr2b = 0;
  uint8_t timsk2 = 0;
  uint8_t tifr2 = 0;
  uint8_t assr = 0;

  noInterrupts();
  tccr0a = TCCR0A;
  tccr0b = TCCR0B;
  tcnt0 = TCNT0;
  ocr0a = OCR0A;
  ocr0b = OCR0B;
  timsk0 = TIMSK0;
  tifr0 = TIFR0;
  tccr2a = TCCR2A;
  tccr2b = TCCR2B;
  tcnt2 = TCNT2;
  ocr2a = OCR2A;
  ocr2b = OCR2B;
  timsk2 = TIMSK2;
  tifr2 = TIFR2;
  assr = ASSR;
  interrupts();

  Serial.println(F("TIMER_PWM_MAP,LF=D3/Timer2B/OCR2B,LR=D5/Timer0B/OCR0B,RF=D11/Timer2A/OCR2A,RR=D6/Timer0A/OCR0A"));
  Serial.println(F("TIMER_CLOCK,cpu_hz=16000000,timer0_prescaler=64,timer0_pwm_hz_about=976,timer2_prescaler=64,timer2_pwm_hz_about=490"));

  Serial.print(F("TIMER0,TCCR0A=")); printHex8(tccr0a);
  Serial.print(F(",TCCR0B=")); printHex8(tccr0b);
  Serial.print(F(",TCNT0=")); Serial.print(tcnt0);
  Serial.print(F(",OCR0A=")); Serial.print(ocr0a);
  Serial.print(F(",OCR0B=")); Serial.print(ocr0b);
  Serial.print(F(",TIMSK0=")); printHex8(timsk0);
  Serial.print(F(",TIFR0=")); printHex8(tifr0);
  Serial.println();

  Serial.print(F("TIMER2,TCCR2A=")); printHex8(tccr2a);
  Serial.print(F(",TCCR2B=")); printHex8(tccr2b);
  Serial.print(F(",TCNT2=")); Serial.print(tcnt2);
  Serial.print(F(",OCR2A=")); Serial.print(ocr2a);
  Serial.print(F(",OCR2B=")); Serial.print(ocr2b);
  Serial.print(F(",TIMSK2=")); printHex8(timsk2);
  Serial.print(F(",TIFR2=")); printHex8(tifr2);
  Serial.print(F(",ASSR=")); printHex8(assr);
  Serial.println();

  printWheelSpeeds(F("Motor PWM"));
}

void printHelp()
{
  Serial.println(F("Motor serial commands, signed PWM range -255..255:"));
  Serial.println(F("  HELP                show commands"));
  Serial.println(F("  STATUS or READ      print current motor PWM"));
  Serial.println(F("  TIMER               print Timer0/Timer2 register data"));
  Serial.println(F("  STOP or S           stop all wheels"));
  Serial.println(F("  FWD [pwm]           forward; no pwm uses stored trim"));
  Serial.println(F("  BACK [pwm]          backward; no pwm uses stored trim"));
  Serial.println(F("  PWM lf lr rf rr     set all four signed PWM values"));
  Serial.println(F("  LF pwm              set left-front only"));
  Serial.println(F("  LR pwm              set left-rear only"));
  Serial.println(F("  RF pwm              set right-front only"));
  Serial.println(F("  RR pwm              set right-rear only"));
  Serial.println(F("  WHEEL LF pwm        run one wheel, others stopped"));
  Serial.println(F("  ALL pwm             set all four wheels to one signed PWM"));
  Serial.println(F("  TEST                run the timed forward/back loop"));
}

bool parsePwmToken(const char *token, int16_t &value)
{
  if (token == nullptr || *token == '\0')
    return false;

  char *end = nullptr;
  const long parsed = strtol(token, &end, 10);
  if (*end != '\0')
    return false;
  if (parsed > 255L || parsed < -255L)
    return false;

  value = static_cast<int16_t>(parsed);
  return true;
}

void uppercaseLine(char *line)
{
  for (char *cursor = line; *cursor != '\0'; ++cursor)
  {
    if (*cursor >= 'a' && *cursor <= 'z')
      *cursor = static_cast<char>(*cursor - 'a' + 'A');
  }
}

void enterManualCommands(int16_t lf,
                         int16_t lr,
                         int16_t rf,
                         int16_t rr,
                         const __FlashStringHelper *label)
{
  stage = MotorTestStage::MANUAL;
  stageStartedMs = millis();
  lastPrintMs = 0;
  applyWheelCommands(lf, lr, rf, rr);
  printWheelSpeeds(label);
}

void enterStage(MotorTestStage nextStage, uint32_t nowMs)
{
  stage = nextStage;
  stageStartedMs = nowMs;
  lastPrintMs = 0;

  switch (stage)
  {
  case MotorTestStage::STOPPED:
    stopAllMotors();
    Serial.println(F("Motor test stopped; all motors stopped."));
    printWheelSpeeds(F("Motor PWM"));
    break;

  case MotorTestStage::MANUAL:
    applyWheelCommands(currentLfPwm,
                       currentLrPwm,
                       currentRfPwm,
                       currentRrPwm);
    printWheelSpeeds(F("Manual wheel PWM"));
    break;

  case MotorTestStage::FORWARD:
    applyWheelCommands(LF_FORWARD_PWM,
                       LR_FORWARD_PWM,
                       RF_FORWARD_PWM,
                       RR_FORWARD_PWM);
    Serial.println(F("Motor test stage: forward"));
    printWheelSpeeds(F("Forward wheel PWM"));
    break;

  case MotorTestStage::BACKWARD:
    applyWheelCommands(LF_BACKWARD_PWM,
                       LR_BACKWARD_PWM,
                       RF_BACKWARD_PWM,
                       RR_BACKWARD_PWM);
    Serial.println(F("Motor test stage: backward"));
    printWheelSpeeds(F("Backward wheel PWM"));
    break;

  case MotorTestStage::DONE:
    stopAllMotors();
    Serial.println(F("Motor test done; all motors stopped."));
    printWheelSpeeds(F("Motor PWM"));
    break;
  }
}

void printProgressIfDue(uint32_t nowMs)
{
  if (stage == MotorTestStage::STOPPED || stage == MotorTestStage::DONE)
    return;
  if (lastPrintMs != 0 &&
      static_cast<uint32_t>(nowMs - lastPrintMs) < SERIAL_REPORT_INTERVAL_MS)
    return;

  lastPrintMs = nowMs;

  const uint32_t elapsedMs = nowMs - stageStartedMs;
  Serial.print(F("MOTOR_TEST,elapsed_ms="));
  Serial.print(elapsedMs);
  Serial.print(F(", stage="));
  Serial.print(stageText());
  Serial.print(F(",lf="));
  Serial.print(currentLfPwm);
  Serial.print(F(",lr="));
  Serial.print(currentLrPwm);
  Serial.print(F(",rf="));
  Serial.print(currentRfPwm);
  Serial.print(F(",rr="));
  Serial.println(currentRrPwm);
}

bool setSingleWheelCommand(const char *wheel, int16_t pwm)
{
  if (strcmp(wheel, "LF") == 0)
  {
    enterManualCommands(pwm, currentLrPwm, currentRfPwm, currentRrPwm,
                        F("Manual wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "LR") == 0)
  {
    enterManualCommands(currentLfPwm, pwm, currentRfPwm, currentRrPwm,
                        F("Manual wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "RF") == 0)
  {
    enterManualCommands(currentLfPwm, currentLrPwm, pwm, currentRrPwm,
                        F("Manual wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "RR") == 0)
  {
    enterManualCommands(currentLfPwm, currentLrPwm, currentRfPwm, pwm,
                        F("Manual wheel PWM"));
    return true;
  }
  return false;
}

bool runOnlyOneWheel(const char *wheel, int16_t pwm)
{
  if (strcmp(wheel, "LF") == 0)
  {
    enterManualCommands(pwm, 0, 0, 0, F("Single wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "LR") == 0)
  {
    enterManualCommands(0, pwm, 0, 0, F("Single wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "RF") == 0)
  {
    enterManualCommands(0, 0, pwm, 0, F("Single wheel PWM"));
    return true;
  }
  if (strcmp(wheel, "RR") == 0)
  {
    enterManualCommands(0, 0, 0, pwm, F("Single wheel PWM"));
    return true;
  }
  return false;
}

void printCommandError()
{
  Serial.println(F("ERR: unknown or invalid motor command. Send HELP."));
}

void processSerialLine(char *line)
{
  uppercaseLine(line);

  Serial.print(F("RX: "));
  Serial.println(line);

  char *command = strtok(line, " ,\t");
  if (command == nullptr)
    return;

  if (strcmp(command, "HELP") == 0 || strcmp(command, "?") == 0)
  {
    printHelp();
    return;
  }

  if (strcmp(command, "STATUS") == 0 || strcmp(command, "READ") == 0)
  {
    printWheelSpeeds(F("Motor PWM"));
    return;
  }

  if (strcmp(command, "TIMER") == 0 || strcmp(command, "TIMERS") == 0)
  {
    printTimerRegisters();
    return;
  }

  if (strcmp(command, "STOP") == 0 || strcmp(command, "S") == 0)
  {
    enterStage(MotorTestStage::STOPPED, millis());
    return;
  }

  if (strcmp(command, "TEST") == 0)
  {
    enterStage(MotorTestStage::FORWARD, millis());
    return;
  }

  if (strcmp(command, "FWD") == 0 || strcmp(command, "FORWARD") == 0)
  {
    int16_t pwm = 0;
    char *pwmToken = strtok(nullptr, " ,\t");
    if (pwmToken == nullptr)
    {
      enterManualCommands(LF_FORWARD_PWM,
                          LR_FORWARD_PWM,
                          RF_FORWARD_PWM,
                          RR_FORWARD_PWM,
                          F("Forward wheel PWM"));
      return;
    }
    if (!parsePwmToken(pwmToken, pwm))
    {
      printCommandError();
      return;
    }
    if (pwm < 0) pwm = static_cast<int16_t>(-pwm);
    enterManualCommands(pwm, pwm, pwm, pwm, F("Forward wheel PWM"));
    return;
  }

  if (strcmp(command, "BACK") == 0 ||
      strcmp(command, "BACKWARD") == 0 ||
      strcmp(command, "REV") == 0 ||
      strcmp(command, "REVERSE") == 0)
  {
    int16_t pwm = 0;
    char *pwmToken = strtok(nullptr, " ,\t");
    if (pwmToken == nullptr)
    {
      enterManualCommands(LF_BACKWARD_PWM,
                          LR_BACKWARD_PWM,
                          RF_BACKWARD_PWM,
                          RR_BACKWARD_PWM,
                          F("Backward wheel PWM"));
      return;
    }
    if (!parsePwmToken(pwmToken, pwm))
    {
      printCommandError();
      return;
    }
    if (pwm > 0) pwm = static_cast<int16_t>(-pwm);
    enterManualCommands(pwm, pwm, pwm, pwm, F("Backward wheel PWM"));
    return;
  }

  if (strcmp(command, "ALL") == 0)
  {
    int16_t pwm = 0;
    if (!parsePwmToken(strtok(nullptr, " ,\t"), pwm))
    {
      printCommandError();
      return;
    }
    enterManualCommands(pwm, pwm, pwm, pwm, F("Manual wheel PWM"));
    return;
  }

  if (strcmp(command, "PWM") == 0 || strcmp(command, "SET") == 0)
  {
    int16_t lf = 0;
    int16_t lr = 0;
    int16_t rf = 0;
    int16_t rr = 0;
    if (!parsePwmToken(strtok(nullptr, " ,\t"), lf) ||
        !parsePwmToken(strtok(nullptr, " ,\t"), lr) ||
        !parsePwmToken(strtok(nullptr, " ,\t"), rf) ||
        !parsePwmToken(strtok(nullptr, " ,\t"), rr))
    {
      printCommandError();
      return;
    }
    enterManualCommands(lf, lr, rf, rr, F("Manual wheel PWM"));
    return;
  }

  if (strcmp(command, "WHEEL") == 0)
  {
    char *wheel = strtok(nullptr, " ,\t");
    int16_t pwm = 0;
    if (wheel == nullptr || !parsePwmToken(strtok(nullptr, " ,\t"), pwm) ||
        !runOnlyOneWheel(wheel, pwm))
    {
      printCommandError();
    }
    return;
  }

  if (strcmp(command, "LF") == 0 ||
      strcmp(command, "LR") == 0 ||
      strcmp(command, "RF") == 0 ||
      strcmp(command, "RR") == 0)
  {
    int16_t pwm = 0;
    if (!parsePwmToken(strtok(nullptr, " ,\t"), pwm) ||
        !setSingleWheelCommand(command, pwm))
    {
      printCommandError();
    }
    return;
  }

  printCommandError();
}

void handleSerialInput()
{
  while (Serial.available() > 0)
  {
    const char incoming = static_cast<char>(Serial.read());

    if (incoming == '\r' || incoming == '\n')
    {
      if (serialLineLength == 0)
        continue;

      serialLine[serialLineLength] = '\0';
      processSerialLine(serialLine);
      serialLineLength = 0;
      serialLine[0] = '\0';
      continue;
    }

    if (serialLineLength + 1U >= SERIAL_LINE_CAPACITY)
    {
      serialLineLength = 0;
      serialLine[0] = '\0';
      Serial.println(F("ERR: command too long. Send HELP."));
      continue;
    }

    serialLine[serialLineLength] = incoming;
    ++serialLineLength;
  }
}
} // namespace

void motorTestBegin()
{
  setupWheelPins(LF_WHEEL);
  setupWheelPins(LR_WHEEL);
  setupWheelPins(RF_WHEEL);
  setupWheelPins(RR_WHEEL);

  stopAllMotors();
  stage = MotorTestStage::STOPPED;
  stageStartedMs = 0;
  lastPrintMs = 0;
  serialLineLength = 0;
  Serial.println(F("Standalone motor test ready."));
  Serial.println(F("Speed unit: signed PWM command, range -255..255."));
  printHelp();
  Serial.println(F("Auto-start timed motor test."));
  enterStage(MotorTestStage::FORWARD, millis());
}

void motorTestUpdate()
{
  const uint32_t nowMs = millis();
  handleSerialInput();

  switch (stage)
  {
  case MotorTestStage::STOPPED:
  case MotorTestStage::MANUAL:
    break;

  case MotorTestStage::FORWARD:
    applyWheelCommandsRaw(currentLfPwm,
                          currentLrPwm,
                          currentRfPwm,
                          currentRrPwm);
    if (static_cast<uint32_t>(nowMs - stageStartedMs) >= FORWARD_TIME_MS)
      enterStage(MotorTestStage::BACKWARD, nowMs);
    break;

  case MotorTestStage::BACKWARD:
    applyWheelCommandsRaw(currentLfPwm,
                          currentLrPwm,
                          currentRfPwm,
                          currentRrPwm);
    if (static_cast<uint32_t>(nowMs - stageStartedMs) >= BACKWARD_TIME_MS)
      enterStage(MotorTestStage::FORWARD, nowMs);
    break;

  case MotorTestStage::DONE:
    stopAllMotors();
    break;
  }

  printProgressIfDue(nowMs);
}

bool motorTestIsRunning()
{
  return stage != MotorTestStage::STOPPED && stage != MotorTestStage::DONE;
}
