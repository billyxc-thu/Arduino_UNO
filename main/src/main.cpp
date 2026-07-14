#include <Arduino.h>

#include "programs.h"

namespace
{
constexpr uint16_t PIR_REPORT_INTERVAL_MS = 50;

uint32_t lastPirReportMs = 0;

WaveMeasurement displayMeasurementFromMotor(const MotorDebugInfo &motor)
{
  return {
      motor.distanceValid ? WaveStatus::VALID : motor.waveStatus,
      0,
      motor.distanceValid ? motor.filteredDistanceCm : 0.0F};
}

void printPirReading(const PirReading &pir,
                     const MotorDebugInfo &motor,
                     uint32_t nowMs)
{
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(pir.ready ? 1 : 0);
  Serial.print(',');
  Serial.print(pir.rawAdc);
  Serial.print(',');
  Serial.print(pir.filteredAdc);
  Serial.print(',');
  Serial.print(pir.baseline);
  Serial.print(',');
  Serial.print(pir.deviation);
  Serial.print(',');
  Serial.print(pir.slope);
  Serial.print(',');
  Serial.print(pir.envelope);
  Serial.print(',');
  Serial.print(pirGetStartThreshold());
  Serial.print(',');
  Serial.print(static_cast<uint8_t>(pir.eventState));
  Serial.print(',');
  Serial.print(static_cast<uint8_t>(pir.pirClass));
  Serial.print(',');
  Serial.print(pir.motionDetected ? 1 : 0);
  Serial.print(',');
  Serial.print(static_cast<uint8_t>(motor.state));
  Serial.print(',');
  Serial.print(motor.lfCommandPwm);
  Serial.print(',');
  Serial.print(motor.lrCommandPwm);
  Serial.print(',');
  Serial.print(motor.rfCommandPwm);
  Serial.print(',');
  Serial.println(motor.rrCommandPwm);
}
} // namespace

void setup()
{
  Serial.begin(115200);

  // Keep every output inactive while the display and sensors start.
  alarmBegin();
  oledBegin();
  pirBegin();
  motorBegin();

  Serial.println(F("time_ms,pir_ready,raw_adc,filtered_adc,baseline,deviation,slope,envelope,start_threshold,event_state,pir_class,motion,vehicle_state,lf_pwm,lr_pwm,rf_pwm,rr_pwm"));
}

void loop()
{
  // This services the motor state machine, PIR and ultrasonic ranging.
  motorUpdate();

  const VehicleState vehicleState = motorGetState();
  alarmUpdate(vehicleState);

  const PirReading &pir = pirGetReading();
  const MotorDebugInfo &motor = motorGetDebugInfo();
  const WaveMeasurement measurement = displayMeasurementFromMotor(motor);

  oledShowStatus(measurement,
                 vehicleState,
                 pir.rawAdc,
                 pir.motionDetected,
                 alarmIsOutputOn());

  const uint32_t nowMs = millis();
  if (vehicleState == VehicleState::STARTUP_WAIT &&
      static_cast<uint32_t>(nowMs - lastPirReportMs) >=
      PIR_REPORT_INTERVAL_MS)
  {
    lastPirReportMs = nowMs;
    printPirReading(pir, motor, nowMs);
  }
}
