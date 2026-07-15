#include <Arduino.h>

#include "gyro.h"
#include "programs.h"

namespace
{
constexpr uint16_t PIR_REPORT_INTERVAL_MS = 500;

uint32_t lastPirReportMs = 0;

WaveMeasurement displayMeasurementFromMotor(const MotorDebugInfo &motor)
{
  return {
      motor.distanceValid ? WaveStatus::VALID : motor.waveStatus,
      0,
      motor.distanceValid ? motor.filteredDistanceCm : 0.0F};
}

void printPirReading(const PirReading &pir,
                     const PirCalibrationInfo &calibration,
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
  Serial.print(motor.rrCommandPwm);
  Serial.print(',');
  Serial.print(calibration.active ? 1 : 0);
  Serial.print(',');
  Serial.print(calibration.sampleCount);
  Serial.print(',');
  Serial.print(calibration.minimum);
  Serial.print(',');
  Serial.print(calibration.maximum);
  Serial.print(',');
  Serial.print(calibration.span);
  Serial.print(',');
  Serial.print(calibration.elapsedMs);
  Serial.print(',');
  Serial.print(gyroReady() ? 1 : 0);
  Serial.print(',');
  Serial.print(gyroDataValid() ? 1 : 0);
  Serial.print(',');
  Serial.print(gyroHeadingHoldActive() ? 1 : 0);
  Serial.print(',');
  Serial.print(gyroGetYawDeg(), 2);
  Serial.print(',');
  Serial.print(gyroGetTargetYawDeg(), 2);
  Serial.print(',');
  Serial.print(gyroGetHeadingErrorDeg(), 2);
  Serial.print(',');
  Serial.print(gyroGetCorrectionPwm());
  Serial.print(',');
  Serial.print(gyroGetFilteredZRateDps(), 2);
  Serial.print(',');
  Serial.println(gyroGetCorrectedZRateDps(), 2);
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

  Serial.println(F("time_ms,pir_ready,raw_adc,filtered_adc,baseline,deviation,slope,envelope,start_threshold,event_state,pir_class,motion,vehicle_state,lf_pwm,lr_pwm,rf_pwm,rr_pwm,pir_calibrating,pir_samples,pir_min,pir_max,pir_span,pir_calibration_elapsed_ms,gyro_ready,gyro_data_valid,gyro_hold,gyro_yaw_deg,gyro_target_yaw_deg,gyro_error_deg,gyro_correction_pwm,gyro_filtered_z_dps,gyro_corrected_z_dps"));
}

void loop()
{
  // This services the motor state machine, PIR and ultrasonic ranging.
  motorUpdate();

  const VehicleState vehicleState = motorGetState();
  alarmUpdate(vehicleState);

  const PirReading &pir = pirGetReading();
  const PirCalibrationInfo calibration = pirGetCalibrationInfo();
  const MotorDebugInfo &motor = motorGetDebugInfo();
  const WaveMeasurement measurement = displayMeasurementFromMotor(motor);

  // oledBegin() already leaves a startup screen on the display. During PIR
  // calibration, skip full OLED refreshes so the 50 ms PIR sampler is not
  // delayed by I2C display writes.
  if (pir.ready)
  {
    oledShowStatus(measurement,
                   vehicleState,
                   pir.rawAdc,
                   pir.motionDetected,
                   alarmIsOutputOn());
  }

  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastPirReportMs) >=
      PIR_REPORT_INTERVAL_MS)
  {
    lastPirReportMs = nowMs;
    printPirReading(pir, calibration, motor, nowMs);
  }
}
