#include <Arduino.h>

#include "programs.h"

namespace
{
constexpr uint8_t ALARM_PIN = A3;

// Alarm cadence tuning point:
// POSSIBLE_APPROACH: 1 Hz blink/beep = 1000 ms period, 500 ms half-period.
// APPROACH:          2 Hz blink/beep = 500 ms period, 250 ms half-period.
constexpr uint16_t POSSIBLE_APPROACH_HALF_PERIOD_MS = 500;
constexpr uint16_t APPROACH_HALF_PERIOD_MS = 250;

bool alarmOutputOn = false;
uint16_t activeHalfPeriodMs = 0;
uint32_t lastToggleMs = 0;

uint16_t halfPeriodFor(PirClass pirClass)
{
  switch (pirClass)
  {
  case PirClass::POSSIBLE_APPROACH:
    return POSSIBLE_APPROACH_HALF_PERIOD_MS;
  case PirClass::APPROACH:
    return APPROACH_HALF_PERIOD_MS;
  default:
    return 0;
  }
}

void setAlarmOutput(bool on)
{
  alarmOutputOn = on;
  digitalWrite(ALARM_PIN, on ? HIGH : LOW);
}
} // namespace

void alarmBegin()
{
  pinMode(ALARM_PIN, OUTPUT);
  activeHalfPeriodMs = 0;
  lastToggleMs = millis();
  setAlarmOutput(false);
}

void alarmUpdate(PirClass pirClass)
{
  const uint16_t halfPeriodMs = halfPeriodFor(pirClass);
  const uint32_t nowMs = millis();

  if (halfPeriodMs == 0)
  {
    activeHalfPeriodMs = 0;
    lastToggleMs = nowMs;
    setAlarmOutput(false);
    return;
  }

  if (halfPeriodMs != activeHalfPeriodMs)
  {
    activeHalfPeriodMs = halfPeriodMs;
    lastToggleMs = nowMs;
    setAlarmOutput(true);
    return;
  }

  if (static_cast<uint32_t>(nowMs - lastToggleMs) >= halfPeriodMs)
  {
    lastToggleMs = nowMs;
    setAlarmOutput(!alarmOutputOn);
  }
}

bool alarmIsOutputOn()
{
  return alarmOutputOn;
}
