#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "gyro.h"

namespace
{
constexpr uint8_t MPU_ADDRESS_PRIMARY = 0x68;
constexpr uint8_t MPU_ADDRESS_FALLBACK = 0x69;

constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_GYRO_XOUT_H = 0x43;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2 = 0x6C;
constexpr uint8_t REG_WHO_AM_I = 0x75;

constexpr uint8_t PWR_MGMT_1_VALUE = 0x01;
constexpr uint8_t PWR_MGMT_2_VALUE = 0x38;
constexpr uint8_t CONFIG_VALUE = 0x03;
constexpr uint8_t SMPLRT_DIV_VALUE = 0x09;
constexpr uint8_t GYRO_CONFIG_VALUE = 0x00;

constexpr uint32_t GYRO_I2C_CLOCK_HZ = 50000UL;
constexpr uint32_t GYRO_I2C_TIMEOUT_US = 25000UL;
constexpr float GYRO_SCALE_LSB_PER_DPS = 131.0F;

constexpr uint16_t GYRO_SENSOR_STARTUP_MS = 100;
constexpr uint16_t GYRO_CALIBRATION_SETTLE_MS = 500;
constexpr uint16_t GYRO_CALIBRATION_SAMPLES = 300;
constexpr uint16_t GYRO_CALIBRATION_MAX_ATTEMPTS = 600;
constexpr uint32_t GYRO_SAMPLE_INTERVAL_US = 10000UL;
constexpr uint32_t GYRO_MAX_INTEGRATION_DT_US = 200000UL;
constexpr float GYRO_MAX_REASONABLE_RATE_DPS = 500.0F;

// Heading-only bang-bang correction. The motor module applies this signed
// value as a left/right differential around each wheel's own base PWM.
constexpr float GYRO_RATE_FILTER_ALPHA = 0.25F;
constexpr float GYRO_RATE_DEADBAND_DPS = 0.35F;
constexpr float GYRO_HEADING_ENTER_DEADBAND_DEG = 1.5F;
constexpr float GYRO_HEADING_EXIT_DEADBAND_DEG = 0.75F;
constexpr int16_t GYRO_CORRECTION_STEP_PWM = 7;
constexpr uint16_t GYRO_UPDATE_TIMEOUT_MS = 250;
constexpr int8_t GYRO_Z_AXIS_SIGN = 1;

enum class GyroRunState : uint8_t
{
  UNAVAILABLE,
  STARTUP_SETTLE,
  CALIBRATING,
  READY
};

GyroRunState runState = GyroRunState::UNAVAILABLE;
uint8_t mpuAddress = MPU_ADDRESS_PRIMARY;
uint8_t whoAmIValue = 0;

bool ready = false;
bool dataValid = false;
bool connected = false;
bool headingHoldActive = false;
bool filterInitialized = false;
bool calibrationStationary = true;

float gyroBiasX = 0.0F;
float gyroBiasY = 0.0F;
float gyroBiasZ = 0.0F;
float rawXRateDps = 0.0F;
float rawYRateDps = 0.0F;
float rawZRateDps = 0.0F;
float correctedZRateDps = 0.0F;
float filteredZRateDps = 0.0F;
float yawDeg = 0.0F;
float targetYawDeg = 0.0F;
float headingErrorDeg = 0.0F;
int16_t correctionPwm = 0;

int32_t calibrationSumX = 0;
int32_t calibrationSumY = 0;
int32_t calibrationSumZ = 0;
uint16_t calibrationSamples = 0;
uint16_t calibrationAttempts = 0;

uint32_t sensorWakeMs = 0;
uint32_t calibrationStartedMs = 0;
uint32_t lastCalibrationSampleUs = 0;
uint32_t lastReadAttemptUs = 0;
uint32_t lastIntegrationUs = 0;
uint32_t lastValidReadMs = 0;

bool finiteFloat(float value)
{
  return value == value && fabs(value) < 1000000.0F;
}

bool validRate(float value)
{
  return finiteFloat(value) && fabs(value) <= GYRO_MAX_REASONABLE_RATE_DPS;
}

float normalizeAngleDeg(float angleDeg)
{
  if (!finiteFloat(angleDeg))
    return 0.0F;
  while (angleDeg > 180.0F)
    angleDeg -= 360.0F;
  while (angleDeg < -180.0F)
    angleDeg += 360.0F;
  return angleDeg;
}

void clearControlOutput()
{
  correctionPwm = 0;
}

void resetRuntimeValues()
{
  ready = false;
  dataValid = false;
  connected = false;
  headingHoldActive = false;
  filterInitialized = false;
  calibrationStationary = true;
  gyroBiasX = 0.0F;
  gyroBiasY = 0.0F;
  gyroBiasZ = 0.0F;
  rawXRateDps = 0.0F;
  rawYRateDps = 0.0F;
  rawZRateDps = 0.0F;
  correctedZRateDps = 0.0F;
  filteredZRateDps = 0.0F;
  yawDeg = 0.0F;
  targetYawDeg = 0.0F;
  headingErrorDeg = 0.0F;
  clearControlOutput();

  calibrationSumX = 0;
  calibrationSumY = 0;
  calibrationSumZ = 0;
  calibrationSamples = 0;
  calibrationAttempts = 0;
  sensorWakeMs = 0;
  calibrationStartedMs = 0;
  lastCalibrationSampleUs = 0;
  lastReadAttemptUs = 0;
  lastIntegrationUs = 0;
  lastValidReadMs = 0;
}

void markUnavailable()
{
  runState = GyroRunState::UNAVAILABLE;
  ready = false;
  dataValid = false;
  connected = false;
  headingHoldActive = false;
  headingErrorDeg = 0.0F;
  clearControlOutput();
}

bool probeDevice(uint8_t address)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(address);
  const uint8_t result = Wire.endTransmission(true);
  return result == 0 && !Wire.getWireTimeoutFlag();
}

bool writeRegister(uint8_t reg, uint8_t value)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  const uint8_t result = Wire.endTransmission(true);
  return result == 0 && !Wire.getWireTimeoutFlag();
}

bool readRegister(uint8_t reg, uint8_t &value)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.getWireTimeoutFlag())
    return false;

  const uint8_t received =
      Wire.requestFrom(mpuAddress, uint8_t(1), uint8_t(true));
  if (received != 1 || Wire.available() < 1 || Wire.getWireTimeoutFlag())
    return false;

  value = static_cast<uint8_t>(Wire.read());
  return true;
}

bool readGyroscopeRaw(int16_t &gx, int16_t &gy, int16_t &gz)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(mpuAddress);
  Wire.write(REG_GYRO_XOUT_H);
  if (Wire.endTransmission(false) != 0 || Wire.getWireTimeoutFlag())
    return false;

  const uint8_t received =
      Wire.requestFrom(mpuAddress, uint8_t(6), uint8_t(true));
  if (received != 6 || Wire.available() < 6 || Wire.getWireTimeoutFlag())
    return false;

  const uint8_t gxHigh = static_cast<uint8_t>(Wire.read());
  const uint8_t gxLow = static_cast<uint8_t>(Wire.read());
  const uint8_t gyHigh = static_cast<uint8_t>(Wire.read());
  const uint8_t gyLow = static_cast<uint8_t>(Wire.read());
  const uint8_t gzHigh = static_cast<uint8_t>(Wire.read());
  const uint8_t gzLow = static_cast<uint8_t>(Wire.read());

  gx = static_cast<int16_t>((static_cast<uint16_t>(gxHigh) << 8) | gxLow);
  gy = static_cast<int16_t>((static_cast<uint16_t>(gyHigh) << 8) | gyLow);
  gz = static_cast<int16_t>((static_cast<uint16_t>(gzHigh) << 8) | gzLow);
  return true;
}

void startCalibration(uint32_t nowMs, uint32_t nowUs)
{
  runState = GyroRunState::CALIBRATING;
  ready = false;
  dataValid = false;
  filterInitialized = false;
  rawXRateDps = 0.0F;
  rawYRateDps = 0.0F;
  rawZRateDps = 0.0F;
  correctedZRateDps = 0.0F;
  filteredZRateDps = 0.0F;
  yawDeg = 0.0F;
  targetYawDeg = 0.0F;
  headingErrorDeg = 0.0F;
  clearControlOutput();
  calibrationSumX = 0;
  calibrationSumY = 0;
  calibrationSumZ = 0;
  calibrationSamples = 0;
  calibrationAttempts = 0;
  calibrationStartedMs = nowMs;
  lastCalibrationSampleUs = nowUs;
}

void finishCalibration(uint32_t nowMs, uint32_t nowUs)
{
  if (calibrationSamples == 0)
  {
    markUnavailable();
    return;
  }

  gyroBiasX = static_cast<float>(calibrationSumX) /
              calibrationSamples / GYRO_SCALE_LSB_PER_DPS;
  gyroBiasY = static_cast<float>(calibrationSumY) /
              calibrationSamples / GYRO_SCALE_LSB_PER_DPS;
  gyroBiasZ = static_cast<float>(calibrationSumZ) /
              calibrationSamples / GYRO_SCALE_LSB_PER_DPS;

  runState = GyroRunState::READY;
  ready = true;
  dataValid = false;
  filterInitialized = false;
  rawXRateDps = 0.0F;
  rawYRateDps = 0.0F;
  rawZRateDps = 0.0F;
  correctedZRateDps = 0.0F;
  filteredZRateDps = 0.0F;
  yawDeg = 0.0F;
  targetYawDeg = 0.0F;
  headingErrorDeg = 0.0F;
  clearControlOutput();
  lastReadAttemptUs = nowUs;
  lastIntegrationUs = nowUs;
  lastValidReadMs = nowMs;
}

void serviceStartupSettle(uint32_t nowMs, uint32_t nowUs)
{
  if (static_cast<uint32_t>(nowMs - sensorWakeMs) < GYRO_SENSOR_STARTUP_MS)
    return;

  if (!writeRegister(REG_PWR_MGMT_2, PWR_MGMT_2_VALUE) ||
      !writeRegister(REG_CONFIG, CONFIG_VALUE) ||
      !writeRegister(REG_SMPLRT_DIV, SMPLRT_DIV_VALUE) ||
      !writeRegister(REG_GYRO_CONFIG, GYRO_CONFIG_VALUE))
  {
    markUnavailable();
    return;
  }

  startCalibration(nowMs, nowUs);
}

void serviceCalibration(uint32_t nowMs, uint32_t nowUs)
{
  clearControlOutput();
  if (!calibrationStationary)
  {
    calibrationSumX = 0;
    calibrationSumY = 0;
    calibrationSumZ = 0;
    calibrationSamples = 0;
    calibrationAttempts = 0;
    calibrationStartedMs = nowMs;
    lastCalibrationSampleUs = nowUs;
    return;
  }

  if (static_cast<uint32_t>(nowMs - calibrationStartedMs) <
      GYRO_CALIBRATION_SETTLE_MS)
    return;
  if (static_cast<uint32_t>(nowUs - lastCalibrationSampleUs) <
      GYRO_SAMPLE_INTERVAL_US)
    return;
  lastCalibrationSampleUs = nowUs;

  if (calibrationAttempts < UINT16_MAX)
    ++calibrationAttempts;

  int16_t gx = 0;
  int16_t gy = 0;
  int16_t gz = 0;
  if (readGyroscopeRaw(gx, gy, gz))
  {
    calibrationSumX += gx;
    calibrationSumY += gy;
    calibrationSumZ += gz;
    if (calibrationSamples < UINT16_MAX)
      ++calibrationSamples;
  }

  if (calibrationSamples >= GYRO_CALIBRATION_SAMPLES)
  {
    finishCalibration(nowMs, micros());
    return;
  }
  if (calibrationAttempts >= GYRO_CALIBRATION_MAX_ATTEMPTS)
    markUnavailable();
}

void updateHeadingControl()
{
  if (!headingHoldActive || !ready || !dataValid)
  {
    if (!headingHoldActive)
      headingErrorDeg = 0.0F;
    clearControlOutput();
    return;
  }

  headingErrorDeg = normalizeAngleDeg(targetYawDeg - yawDeg);

  // Positive heading error means the car is to the right of its target;
  // negative error means it is to the left. The motor module maps a positive
  // correction to left - / right + and a negative correction to left + /
  // right -, so the correction always points back toward targetYaw.
  if (correctionPwm == 0)
  {
    if (headingErrorDeg >= GYRO_HEADING_ENTER_DEADBAND_DEG)
      correctionPwm = GYRO_CORRECTION_STEP_PWM;
    else if (headingErrorDeg <= -GYRO_HEADING_ENTER_DEADBAND_DEG)
      correctionPwm = -GYRO_CORRECTION_STEP_PWM;
  }
  else if (correctionPwm > 0)
  {
    if (headingErrorDeg <= -GYRO_HEADING_ENTER_DEADBAND_DEG)
      correctionPwm = -GYRO_CORRECTION_STEP_PWM;
    else if (headingErrorDeg <= GYRO_HEADING_EXIT_DEADBAND_DEG)
      correctionPwm = 0;
  }
  else
  {
    if (headingErrorDeg >= GYRO_HEADING_ENTER_DEADBAND_DEG)
      correctionPwm = GYRO_CORRECTION_STEP_PWM;
    else if (headingErrorDeg >= -GYRO_HEADING_EXIT_DEADBAND_DEG)
      correctionPwm = 0;
  }
}

void reportInvalidSample()
{
  dataValid = false;
  clearControlOutput();
}
} // namespace

void gyroBegin()
{
  runState = GyroRunState::UNAVAILABLE;
  resetRuntimeValues();

  Wire.begin();
  Wire.setClock(GYRO_I2C_CLOCK_HZ);
  Wire.setWireTimeout(GYRO_I2C_TIMEOUT_US, true);

  if (probeDevice(MPU_ADDRESS_PRIMARY))
    mpuAddress = MPU_ADDRESS_PRIMARY;
  else if (probeDevice(MPU_ADDRESS_FALLBACK))
    mpuAddress = MPU_ADDRESS_FALLBACK;
  else
  {
    markUnavailable();
    Serial.println(F("GYRO unavailable: no I2C device at 0x68 or 0x69."));
    return;
  }

  if (!readRegister(REG_WHO_AM_I, whoAmIValue) ||
      (whoAmIValue & 0x7EU) != 0x68U ||
      !writeRegister(REG_PWR_MGMT_1, PWR_MGMT_1_VALUE))
  {
    markUnavailable();
    Serial.println(F("GYRO unavailable: WHO_AM_I or setup failed."));
    return;
  }

  connected = true;
  sensorWakeMs = millis();
  runState = GyroRunState::STARTUP_SETTLE;
  Serial.print(F("GYRO connected at 0x"));
  Serial.println(mpuAddress, HEX);
}

void gyroUpdate()
{
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();

  if (runState == GyroRunState::STARTUP_SETTLE)
  {
    serviceStartupSettle(nowMs, nowUs);
    return;
  }
  if (runState == GyroRunState::CALIBRATING)
  {
    serviceCalibration(nowMs, nowUs);
    return;
  }
  if (runState != GyroRunState::READY)
  {
    dataValid = false;
    clearControlOutput();
    return;
  }

  if (dataValid &&
      static_cast<uint32_t>(nowMs - lastValidReadMs) >
          GYRO_UPDATE_TIMEOUT_MS)
  {
    dataValid = false;
    clearControlOutput();
  }

  if (static_cast<uint32_t>(nowUs - lastReadAttemptUs) <
      GYRO_SAMPLE_INTERVAL_US)
  {
    updateHeadingControl();
    return;
  }
  lastReadAttemptUs = nowUs;

  int16_t rawGyroX = 0;
  int16_t rawGyroY = 0;
  int16_t rawGyroZ = 0;
  if (!readGyroscopeRaw(rawGyroX, rawGyroY, rawGyroZ))
  {
    lastIntegrationUs = micros();
    reportInvalidSample();
    return;
  }

  const uint32_t sampleUs = micros();
  const uint32_t dtUs = static_cast<uint32_t>(sampleUs - lastIntegrationUs);
  lastIntegrationUs = sampleUs;

  rawXRateDps = rawGyroX / GYRO_SCALE_LSB_PER_DPS - gyroBiasX;
  rawYRateDps = rawGyroY / GYRO_SCALE_LSB_PER_DPS - gyroBiasY;
  rawZRateDps = rawGyroZ / GYRO_SCALE_LSB_PER_DPS - gyroBiasZ;
  correctedZRateDps = rawZRateDps * GYRO_Z_AXIS_SIGN;

  if (!validRate(rawXRateDps) || !validRate(rawYRateDps) ||
      !validRate(rawZRateDps) || !validRate(correctedZRateDps) ||
      dtUs == 0 || dtUs > GYRO_MAX_INTEGRATION_DT_US)
  {
    reportInvalidSample();
    return;
  }

  float rateForFilter = correctedZRateDps;
  if (fabs(rateForFilter) < GYRO_RATE_DEADBAND_DPS)
    rateForFilter = 0.0F;

  if (!filterInitialized)
  {
    filteredZRateDps = rateForFilter;
    filterInitialized = true;
  }
  else
  {
    filteredZRateDps +=
        (rateForFilter - filteredZRateDps) * GYRO_RATE_FILTER_ALPHA;
  }

  if (fabs(filteredZRateDps) < GYRO_RATE_DEADBAND_DPS)
    filteredZRateDps = 0.0F;
  if (!validRate(filteredZRateDps))
  {
    reportInvalidSample();
    return;
  }

  yawDeg = normalizeAngleDeg(
      yawDeg + filteredZRateDps * (dtUs * 0.000001F));
  dataValid = true;
  lastValidReadMs = nowMs;
  updateHeadingControl();
}

void gyroSetCalibrationStationary(bool stationary)
{
  calibrationStationary = stationary;
}

bool gyroReady()
{
  return ready;
}

bool gyroConnected()
{
  return connected;
}

bool gyroDataValid()
{
  return dataValid &&
         static_cast<uint32_t>(millis() - lastValidReadMs) <=
             GYRO_UPDATE_TIMEOUT_MS;
}

void gyroStartHeadingHold()
{
  targetYawDeg = normalizeAngleDeg(yawDeg);
  headingErrorDeg = 0.0F;
  clearControlOutput();
  headingHoldActive = true;
}

void gyroStopHeadingHold()
{
  headingHoldActive = false;
  headingErrorDeg = 0.0F;
  clearControlOutput();
}

bool gyroHeadingHoldActive()
{
  return headingHoldActive;
}

float gyroGetRawXRateDps() { return rawXRateDps; }
float gyroGetRawYRateDps() { return rawYRateDps; }
float gyroGetRawZRateDps() { return rawZRateDps; }
float gyroGetCorrectedZRateDps() { return correctedZRateDps; }
float gyroGetFilteredZRateDps() { return filteredZRateDps; }
float gyroGetYawDeg() { return yawDeg; }
float gyroGetTargetYawDeg() { return targetYawDeg; }
float gyroGetHeadingErrorDeg() { return headingErrorDeg; }

int16_t gyroGetCorrectionPwm()
{
  return gyroDataValid() ? correctionPwm : 0;
}
