#include <Arduino.h>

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
constexpr int16_t LF_FORWARD_PWM = 77;
constexpr int16_t LR_FORWARD_PWM = 77;
constexpr int16_t RF_FORWARD_PWM = 75;
constexpr int16_t RR_FORWARD_PWM = 75;

constexpr int16_t LF_BACKWARD_PWM = -77;
constexpr int16_t LR_BACKWARD_PWM = -77;
constexpr int16_t RF_BACKWARD_PWM = -75;
constexpr int16_t RR_BACKWARD_PWM = -75;

constexpr uint32_t FORWARD_TIME_MS = 10000UL;
constexpr uint32_t BACKWARD_TIME_MS = 10000UL;

enum class MotorTestStage : uint8_t
{
  FORWARD,
  BACKWARD,
  DONE
};

MotorTestStage stage = MotorTestStage::DONE;
uint32_t stageStartedMs = 0;
uint32_t lastPrintMs = 0;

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

void applyWheelCommands(int16_t lf, int16_t lr, int16_t rf, int16_t rr)
{
  setWheel(LF_WHEEL, lf);
  setWheel(LR_WHEEL, lr);
  setWheel(RF_WHEEL, rf);
  setWheel(RR_WHEEL, rr);
}

void stopAllMotors()
{
  applyWheelCommands(0, 0, 0, 0);
}

void printWheelSpeeds(const __FlashStringHelper *label,
                      int16_t lf,
                      int16_t lr,
                      int16_t rf,
                      int16_t rr)
{
  Serial.print(label);
  Serial.print(F(": LF="));
  Serial.print(lf);
  Serial.print(F(", LR="));
  Serial.print(lr);
  Serial.print(F(", RF="));
  Serial.print(rf);
  Serial.print(F(", RR="));
  Serial.println(rr);
}

void enterStage(MotorTestStage nextStage, uint32_t nowMs)
{
  stage = nextStage;
  stageStartedMs = nowMs;
  lastPrintMs = 0;

  switch (stage)
  {
  case MotorTestStage::FORWARD:
    applyWheelCommands(LF_FORWARD_PWM,
                       LR_FORWARD_PWM,
                       RF_FORWARD_PWM,
                       RR_FORWARD_PWM);
    Serial.println(F("Motor test stage: forward 10 s"));
    printWheelSpeeds(F("Forward wheel PWM"),
                     LF_FORWARD_PWM,
                     LR_FORWARD_PWM,
                     RF_FORWARD_PWM,
                     RR_FORWARD_PWM);
    break;

  case MotorTestStage::BACKWARD:
    applyWheelCommands(LF_BACKWARD_PWM,
                       LR_BACKWARD_PWM,
                       RF_BACKWARD_PWM,
                       RR_BACKWARD_PWM);
    Serial.println(F("Motor test stage: backward 5 s"));
    printWheelSpeeds(F("Backward wheel PWM"),
                     LF_BACKWARD_PWM,
                     LR_BACKWARD_PWM,
                     RF_BACKWARD_PWM,
                     RR_BACKWARD_PWM);
    break;

  case MotorTestStage::DONE:
    stopAllMotors();
    Serial.println(F("Motor test done; all motors stopped."));
    break;
  }
}

void printProgressIfDue(uint32_t nowMs)
{
  if (stage == MotorTestStage::DONE)
    return;
  if (lastPrintMs != 0 && static_cast<uint32_t>(nowMs - lastPrintMs) < 1000UL)
    return;

  lastPrintMs = nowMs;

  const uint32_t elapsedMs = nowMs - stageStartedMs;
  Serial.print(F("Motor test elapsed_ms="));
  Serial.print(elapsedMs);
  Serial.print(F(", stage="));
  Serial.println(stage == MotorTestStage::FORWARD ? F("FORWARD")
                                                  : F("BACKWARD"));
}
} // namespace

void motorTestBegin()
{
  setupWheelPins(LF_WHEEL);
  setupWheelPins(LR_WHEEL);
  setupWheelPins(RF_WHEEL);
  setupWheelPins(RR_WHEEL);

  stopAllMotors();
  Serial.println(F("Standalone motor test ready."));
  Serial.println(F("Speed unit: signed PWM command, range -255..255."));
  enterStage(MotorTestStage::FORWARD, millis());
}

void motorTestUpdate()
{
  const uint32_t nowMs = millis();

  switch (stage)
  {
  case MotorTestStage::FORWARD:
    applyWheelCommands(LF_FORWARD_PWM,
                       LR_FORWARD_PWM,
                       RF_FORWARD_PWM,
                       RR_FORWARD_PWM);
    if (static_cast<uint32_t>(nowMs - stageStartedMs) >= FORWARD_TIME_MS)
      enterStage(MotorTestStage::BACKWARD, nowMs);
    break;

  case MotorTestStage::BACKWARD:
    applyWheelCommands(LF_BACKWARD_PWM,
                       LR_BACKWARD_PWM,
                       RF_BACKWARD_PWM,
                       RR_BACKWARD_PWM);
    if (static_cast<uint32_t>(nowMs - stageStartedMs) >= BACKWARD_TIME_MS)
      enterStage(MotorTestStage::DONE, nowMs);
    break;

  case MotorTestStage::DONE:
    stopAllMotors();
    break;
  }

  printProgressIfDue(nowMs);
}
