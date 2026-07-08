#include <Arduino.h>

#include "programs.h"

namespace
{
constexpr uint16_t SERIAL_PIR_REPORT_INTERVAL_MS = 100;

uint32_t lastPirReportMs = 0;

const __FlashStringHelper *pirClassText(PirClass value)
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

const __FlashStringHelper *pirEventStateText(PirEventState value)
{
  switch (value)
  {
  case PirEventState::EVENT_ACTIVE: return F("EVENT_ACTIVE");
  case PirEventState::EVENT_RECOVERY: return F("EVENT_RECOVERY");
  default: return F("IDLE");
  }
}

PirClass alarmClassFor(const PirReading &pir)
{
  if (!pirReady() || pir.eventState == PirEventState::IDLE)
  {
    return PirClass::UNKNOWN;
  }
  return pir.pirClass;
}

void printPirReportIfDue(const PirReading &pir)
{
  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastPirReportMs) <
      SERIAL_PIR_REPORT_INTERVAL_MS)
  {
    return;
  }
  lastPirReportMs = nowMs;

  Serial.print(nowMs);
  Serial.print(F(","));
  Serial.print(pirReady() ? 1 : 0);
  Serial.print(F(","));
  Serial.print(pir.motionDetected ? 1 : 0);
  Serial.print(F(","));
  Serial.print(pirClassText(pir.pirClass));
  Serial.print(F(","));
  Serial.print(pirEventStateText(pir.eventState));
  Serial.print(F(","));
  Serial.print(pir.rawAdc);
  Serial.print(F(","));
  Serial.print(pir.deviation);
  Serial.print(F(","));
  Serial.print(pir.envelope);
  Serial.print(F(","));
  Serial.print(pirGetStartThreshold());
  Serial.print(F(","));
  Serial.println(alarmIsOutputOn() ? 1 : 0);
}

WaveMeasurement displayMeasurementFromMotor(const MotorDebugInfo &motor)
{
  return {
      motor.distanceValid ? WaveStatus::VALID : motor.waveStatus,
      0,
      motor.distanceValid ? motor.filteredDistanceCm : 0.0F};
}
}

void setup()
{
  Serial.begin(115200);
  Serial.println(F("Full vehicle linkage test booting."));

  Serial.println(F("Starting alarm..."));
  alarmBegin();

  Serial.println(F("Starting OLED..."));
  oledBegin();

  Serial.println(F("Starting PIR..."));
  pirBegin();

  Serial.println(F("Starting motor controller..."));
  motorBegin();

  Serial.println(F("Full vehicle linkage test ready."));
  Serial.println(F("time_ms,pir_ready,motion,pir_class,event_state,raw_adc,deviation,envelope,start_threshold,alarm_on"));
}

void loop()
{
  motorUpdate();

  const PirReading &pir = pirGetReading();
  alarmUpdate(alarmClassFor(pir));
  const MotorDebugInfo &motor = motorGetDebugInfo();
  const WaveMeasurement measurement = displayMeasurementFromMotor(motor);

  oledShowStatus(measurement,
                 motorGetState(),
                 pir.rawAdc,
                 pir.motionDetected,
                 alarmIsOutputOn());

  printPirReportIfDue(pir);
}
