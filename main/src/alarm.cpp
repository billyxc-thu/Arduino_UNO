#include <Arduino.h>

#include "programs.h"

namespace
{
constexpr uint8_t ALARM_PIN = A3;

// Alarm cadence tuning point:
// STOP:    1 Hz blink/beep = 1000 ms period, 500 ms half-period.
// RETREAT: 2 Hz blink/beep = 500 ms period, 250 ms half-period.
constexpr uint16_t STOP_HALF_PERIOD_MS = 500;
constexpr uint16_t RETREAT_HALF_PERIOD_MS = 100;
constexpr uint32_t STOP_ALARM_DURATION_MS = 3000UL;

bool alarmOutputOn = false;
uint16_t activeHalfPeriodMs = 0;
uint32_t lastToggleMs = 0;
uint32_t alarmStateEnteredMs = 0;
VehicleState lastAlarmState = VehicleState::STARTUP_WAIT;
bool alarmStateKnown = false;

uint16_t halfPeriodFor(VehicleState vehicleState, uint32_t nowMs)
{
  switch (vehicleState)
  {
  case VehicleState::PEDESTRIAN_STOP:
    return static_cast<uint32_t>(nowMs - alarmStateEnteredMs) <
                   STOP_ALARM_DURATION_MS
               ? STOP_HALF_PERIOD_MS
               : 0;
  case VehicleState::PEDESTRIAN_RETREAT:
    return RETREAT_HALF_PERIOD_MS;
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
  alarmStateEnteredMs = lastToggleMs;
  lastAlarmState = VehicleState::STARTUP_WAIT;
  alarmStateKnown = false;
  setAlarmOutput(false);
}

void alarmUpdate(VehicleState vehicleState)
{
  const uint32_t nowMs = millis();

  if (!alarmStateKnown || vehicleState != lastAlarmState)
  {
    alarmStateKnown = true;
    lastAlarmState = vehicleState;
    alarmStateEnteredMs = nowMs;
    activeHalfPeriodMs = 0;
    lastToggleMs = nowMs;
    setAlarmOutput(false);
  }

  const uint16_t halfPeriodMs = halfPeriodFor(vehicleState, nowMs);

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
