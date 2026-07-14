#include <Arduino.h>

#include "gyro.h"
#include "programs.h"

namespace
{
// ------------------------------ Hardware map ------------------------------
// Reserved by sensor modules:
//   A0: wave.cpp TRANSMIT_PIN, 40 kHz ultrasonic burst output.
//   A1: wave.cpp RECEIVE_PIN, active-high ultrasonic echo input.
//   A2: pir.cpp PIR_PIN, RE200B analog PIR input.
// A1 must not be reused for right-rear motor control even if an old wiring
// table lists it there. The current right-rear direction pins are D10/D9.
// D9 is used only as a digital direction pin; Timer1 PWM on D9/D10 is avoided
// because wave.cpp owns Timer1 for ultrasonic burst generation.
struct WheelPins
{
  uint8_t in1;
  uint8_t in2;
  uint8_t pwm;
  bool inverted;
};

constexpr WheelPins LF_WHEEL = {2, 4, 3, true};
constexpr WheelPins LR_WHEEL = {7, 8, 5, false};
constexpr WheelPins RF_WHEEL = {12, 13, 11, true};
constexpr WheelPins RR_WHEEL = {10, 9, 6, false};

// Four independent forward-speed trim entries. Tune these on the real chassis
// to meet the 5 m straight-line requirement without mixing up wheel polarity.
constexpr uint8_t LF_FORWARD_SPEED = 58;
constexpr uint8_t LR_FORWARD_SPEED = 65;
constexpr uint8_t RF_FORWARD_SPEED = 53;
constexpr uint8_t RR_FORWARD_SPEED = 59;

// Four independent base reverse speeds. Retreat levels scale these values;
// PIR and ultrasonic readings never map directly to continuous PWM values.
constexpr uint8_t LF_RETREAT_BASE_SPEED = 53;
constexpr uint8_t LR_RETREAT_BASE_SPEED = 63;
constexpr uint8_t RF_RETREAT_BASE_SPEED = 50;
constexpr uint8_t RR_RETREAT_BASE_SPEED = 55;

// Keep the correction sign independent from the sensor-axis sign. These are
// the same signs used by the standalone gyro motor test and can be changed
// independently after a chassis-direction test if necessary.
constexpr int8_t GYRO_FORWARD_CORRECTION_SIGN = 1;
constexpr int8_t GYRO_REVERSE_CORRECTION_SIGN = 1;

constexpr uint8_t RETREAT_SLOW_PERCENT = 100;
constexpr uint8_t RETREAT_NORMAL_PERCENT = 100;
constexpr uint8_t RETREAT_URGENT_PERCENT = 100;

constexpr float PEDESTRIAN_DANGER_CM = 150.0F;
constexpr float PEDESTRIAN_CLOSE_CM = 120.0F;
constexpr float PEDESTRIAN_VERY_CLOSE_CM = 100.0F;
constexpr float PEDESTRIAN_SAFE_CM = 200.0F;
constexpr float PEDESTRIAN_RETREAT_CM = 100.0F;

constexpr float PARKING_MIN_CM = 30.0F;
constexpr float PARKING_MAX_CM = 60.0F;
constexpr uint8_t PARKING_CONFIRM_COUNT = 3;
constexpr float PARKING_RELEASE_CM = 65.0F;
constexpr uint8_t PARKING_RELEASE_COUNT = 3;
constexpr float TRANSIENT_LOW_DROP_CM = 25.0F;
constexpr float PEDESTRIAN_TREND_DELTA_CM = 3.0F;

constexpr uint16_t WAVE_MEASUREMENT_INTERVAL_MS = 60;
constexpr uint16_t RETREAT_MIN_TIME_MS = 1500;
constexpr uint16_t PIR_REFRACTORY_MS = 0;
constexpr uint16_t STOP_PIR_REFRACTORY_MS = 0;
constexpr uint16_t DEBUG_INTERVAL_MS = 300;

// Parking-mode ultrasonic timeouts are normal beyond roughly two meters. Keep
// this disabled unless the receiver chain is known to produce valid echoes in
// the operating corridor and a long timeout streak should force a stop.
constexpr bool ENABLE_SENSOR_FAULT_STOP = false;
constexpr uint8_t SENSOR_FAULT_TIMEOUT_COUNT = 25;
constexpr uint8_t FORCE_CRUISE_TIMEOUT_COUNT = 3;
constexpr uint8_t FORCE_CRUISE_FAR_COUNT = 3;

static_assert(LF_WHEEL.pwm != 9 && LF_WHEEL.pwm != 10,
              "Timer1 PWM pins D9/D10 are reserved by ultrasonic timing");
static_assert(LR_WHEEL.pwm != 9 && LR_WHEEL.pwm != 10,
              "Timer1 PWM pins D9/D10 are reserved by ultrasonic timing");
static_assert(RF_WHEEL.pwm != 9 && RF_WHEEL.pwm != 10,
              "Timer1 PWM pins D9/D10 are reserved by ultrasonic timing");
static_assert(RR_WHEEL.pwm != 9 && RR_WHEEL.pwm != 10,
              "Timer1 PWM pins D9/D10 are reserved by ultrasonic timing");

VehicleState vehicleState = VehicleState::STARTUP_WAIT;
RetreatLevel currentRetreatLevel = RetreatLevel::NONE;
MotorDebugInfo debugInfo = {
    VehicleState::STARTUP_WAIT,
    RetreatLevel::NONE,
    WaveStatus::TIMEOUT,
    false,
    0.0F,
    0.0F,
    false,
    false,
    PedestrianMotion::STABLE,
    0,
    0,
    0,
    0,
    0,
    0};

uint32_t stateEnteredMs = 0;
uint32_t lastWaveMeasurementMs = 0;
uint32_t lastDebugMs = 0;
uint32_t retreatStartedMs = 0;
bool motorInitialized = false;

float distanceWindow[3] = {};
uint8_t distanceWindowCount = 0;
uint8_t distanceWindowIndex = 0;
bool pendingTransientLowDistance = false;
float pendingTransientLowDistanceCm = 0.0F;
float pendingTransientLowReferenceCm = 0.0F;
uint8_t parkingReleaseCount = 0;
uint8_t farCruiseCount = 0;
bool pedestrianTrendReferenceValid = false;
float pedestrianTrendReferenceCm = 0.0F;

const __FlashStringHelper *lastTransitionReason = nullptr;

void transitionTo(VehicleState nextState,
                  const __FlashStringHelper *reason,
                  uint32_t nowMs);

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
  debugInfo.lfCommandPwm = lf;
  debugInfo.lrCommandPwm = lr;
  debugInfo.rfCommandPwm = rf;
  debugInfo.rrCommandPwm = rr;

  setWheel(LF_WHEEL, lf);
  setWheel(LR_WHEEL, lr);
  setWheel(RF_WHEEL, rf);
  setWheel(RR_WHEEL, rr);
}

void stopAllMotors()
{
  applyWheelCommands(0, 0, 0, 0);
}

uint8_t pwmHeadroomAbove(int16_t basePwm)
{
  if (basePwm <= 0)
    return 255;
  if (basePwm >= 255)
    return 0;
  return static_cast<uint8_t>(255 - basePwm);
}

uint8_t min4Uint8(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
  const uint8_t left = a < b ? a : b;
  const uint8_t right = c < d ? c : d;
  return left < right ? left : right;
}

int16_t clampSignedCorrection(int16_t correction,
                              uint8_t positiveLimit,
                              uint8_t negativeLimit)
{
  if (correction > static_cast<int16_t>(positiveLimit))
    return static_cast<int16_t>(positiveLimit);
  if (correction < -static_cast<int16_t>(negativeLimit))
    return -static_cast<int16_t>(negativeLimit);
  return correction;
}

bool gyroCorrectionAvailable()
{
  return gyroHeadingHoldActive() && gyroReady() && gyroDataValid();
}

int16_t limitedForwardGyroCorrection()
{
  if (!gyroCorrectionAvailable())
    return 0;

  const int16_t correction = static_cast<int16_t>(
      GYRO_FORWARD_CORRECTION_SIGN * gyroGetCorrectionPwm());
  const uint8_t positiveLimit = min4Uint8(
      LF_FORWARD_SPEED,
      LR_FORWARD_SPEED,
      pwmHeadroomAbove(RF_FORWARD_SPEED),
      pwmHeadroomAbove(RR_FORWARD_SPEED));
  const uint8_t negativeLimit = min4Uint8(
      pwmHeadroomAbove(LF_FORWARD_SPEED),
      pwmHeadroomAbove(LR_FORWARD_SPEED),
      RF_FORWARD_SPEED,
      RR_FORWARD_SPEED);
  return clampSignedCorrection(correction, positiveLimit, negativeLimit);
}

int16_t limitedReverseGyroCorrection(uint8_t lfBase,
                                     uint8_t lrBase,
                                     uint8_t rfBase,
                                     uint8_t rrBase)
{
  if (!gyroCorrectionAvailable())
    return 0;

  const int16_t correction = static_cast<int16_t>(
      GYRO_REVERSE_CORRECTION_SIGN * gyroGetCorrectionPwm());
  const uint8_t positiveLimit = min4Uint8(
      pwmHeadroomAbove(lfBase),
      pwmHeadroomAbove(lrBase),
      rfBase,
      rrBase);
  const uint8_t negativeLimit = min4Uint8(
      lfBase,
      lrBase,
      pwmHeadroomAbove(rfBase),
      pwmHeadroomAbove(rrBase));
  return clampSignedCorrection(correction, positiveLimit, negativeLimit);
}

int16_t clampPwmMagnitude(int16_t value)
{
  if (value < 0)
    return 0;
  if (value > 255)
    return 255;
  return value;
}

uint8_t scalePwm(uint8_t basePwm, uint8_t percent)
{
  const uint16_t scaled =
      (static_cast<uint16_t>(basePwm) * percent + 50U) / 100U;
  return static_cast<uint8_t>(scaled > 255U ? 255U : scaled);
}

uint8_t retreatPercentFor(RetreatLevel level)
{
  switch (level)
  {
  case RetreatLevel::SLOW: return RETREAT_SLOW_PERCENT;
  case RetreatLevel::NORMAL: return RETREAT_NORMAL_PERCENT;
  case RetreatLevel::URGENT: return RETREAT_URGENT_PERCENT;
  default: return 0;
  }
}

void driveForward()
{
  const int16_t correction = limitedForwardGyroCorrection();
  applyWheelCommands(clampPwmMagnitude(
                         static_cast<int16_t>(LF_FORWARD_SPEED - correction)),
                     clampPwmMagnitude(
                         static_cast<int16_t>(LR_FORWARD_SPEED - correction)),
                     clampPwmMagnitude(
                         static_cast<int16_t>(RF_FORWARD_SPEED + correction)),
                     clampPwmMagnitude(
                         static_cast<int16_t>(RR_FORWARD_SPEED + correction)));
}

void driveBackward(RetreatLevel level)
{
  const uint8_t percent = retreatPercentFor(level);
  const uint8_t lfBase = scalePwm(LF_RETREAT_BASE_SPEED, percent);
  const uint8_t lrBase = scalePwm(LR_RETREAT_BASE_SPEED, percent);
  const uint8_t rfBase = scalePwm(RF_RETREAT_BASE_SPEED, percent);
  const uint8_t rrBase = scalePwm(RR_RETREAT_BASE_SPEED, percent);
  const int16_t correction =
      limitedReverseGyroCorrection(lfBase, lrBase, rfBase, rrBase);

  applyWheelCommands(
      -clampPwmMagnitude(static_cast<int16_t>(lfBase + correction)),
      -clampPwmMagnitude(static_cast<int16_t>(lrBase + correction)),
      -clampPwmMagnitude(static_cast<int16_t>(rfBase - correction)),
      -clampPwmMagnitude(static_cast<int16_t>(rrBase - correction)));
}

RetreatLevel chooseRetreatLevel(bool pirThreat,
                                bool distanceValid,
                                float distanceCm)
{
  if (!pirThreat || !distanceValid)
    return RetreatLevel::NONE;
  if (distanceCm < PEDESTRIAN_VERY_CLOSE_CM)
    return RetreatLevel::URGENT;
  if (distanceCm < PEDESTRIAN_CLOSE_CM)
    return RetreatLevel::NORMAL;
  if (distanceCm < PEDESTRIAN_DANGER_CM)
    return RetreatLevel::SLOW;
  return RetreatLevel::NONE;
}

bool distanceInParkingBand(float distanceCm)
{
  return distanceCm >= PARKING_MIN_CM && distanceCm <= PARKING_MAX_CM;
}

bool distanceTooCloseToWall(float distanceCm)
{
  return distanceCm > 0.0F && distanceCm < PARKING_MIN_CM;
}

bool isSuddenLowDistance(float distanceCm, float referenceCm)
{
  return distanceCm + TRANSIENT_LOW_DROP_CM < referenceCm;
}

float median3(float a, float b, float c)
{
  if (a > b)
  {
    const float t = a;
    a = b;
    b = t;
  }
  if (b > c)
  {
    const float t = b;
    b = c;
    c = t;
  }
  return a > b ? a : b;
}

void pushDistanceSample(float distanceCm)
{
  distanceWindow[distanceWindowIndex] = distanceCm;
  distanceWindowIndex =
      static_cast<uint8_t>((distanceWindowIndex + 1U) % 3U);
  if (distanceWindowCount < 3) ++distanceWindowCount;

  if (distanceWindowCount == 1)
  {
    debugInfo.filteredDistanceCm = distanceWindow[0];
  }
  else if (distanceWindowCount == 2)
  {
    debugInfo.filteredDistanceCm =
        (distanceWindow[0] + distanceWindow[1]) * 0.5F;
  }
  else
  {
    debugInfo.filteredDistanceCm =
        median3(distanceWindow[0], distanceWindow[1], distanceWindow[2]);
  }
}

bool pushDistanceSampleWithTransientLowFilter(float distanceCm)
{
  if (distanceWindowCount == 0)
  {
    pendingTransientLowDistance = false;
    pushDistanceSample(distanceCm);
    return true;
  }

  if (pendingTransientLowDistance)
  {
    const float pendingDistanceCm = pendingTransientLowDistanceCm;
    const float referenceCm = pendingTransientLowReferenceCm;
    pendingTransientLowDistance = false;

    if (isSuddenLowDistance(distanceCm, referenceCm))
    {
      pushDistanceSample(pendingDistanceCm);
      pushDistanceSample(distanceCm);
      return true;
    }

    pushDistanceSample(distanceCm);
    return true;
  }

  if (isSuddenLowDistance(distanceCm, debugInfo.filteredDistanceCm))
  {
    pendingTransientLowDistance = true;
    pendingTransientLowDistanceCm = distanceCm;
    pendingTransientLowReferenceCm = debugInfo.filteredDistanceCm;
    return false;
  }

  pushDistanceSample(distanceCm);
  return true;
}

void resetPedestrianMotionTrend()
{
  debugInfo.pedestrianMotion = PedestrianMotion::STABLE;
  pedestrianTrendReferenceValid = false;
  pedestrianTrendReferenceCm = 0.0F;
}

void updatePedestrianMotionFromDistance(bool distanceUpdated)
{
  const PirReading &reading = pirGetReading();

  if (!debugInfo.pirReady || reading.eventState == PirEventState::IDLE)
  {
    resetPedestrianMotionTrend();
    return;
  }

  if (!distanceUpdated)
    return;

  if (debugInfo.waveStatus != WaveStatus::VALID || !debugInfo.distanceValid)
  {
    resetPedestrianMotionTrend();
    return;
  }

  const float distanceCm = debugInfo.filteredDistanceCm;
  if (!pedestrianTrendReferenceValid)
  {
    pedestrianTrendReferenceValid = true;
    pedestrianTrendReferenceCm = distanceCm;
    debugInfo.pedestrianMotion = PedestrianMotion::STABLE;
    return;
  }

  const float deltaCm = distanceCm - pedestrianTrendReferenceCm;
  pedestrianTrendReferenceCm = distanceCm;

  if (reading.eventState == PirEventState::EVENT_ACTIVE &&
      deltaCm <= -PEDESTRIAN_TREND_DELTA_CM)
  {
    debugInfo.pedestrianMotion = PedestrianMotion::APPROACH;
  }
  else if (reading.eventState == PirEventState::EVENT_ACTIVE &&
           deltaCm >= PEDESTRIAN_TREND_DELTA_CM)
  {
    debugInfo.pedestrianMotion = PedestrianMotion::DEPART;
  }
  else
  {
    debugInfo.pedestrianMotion = PedestrianMotion::STABLE;
  }
}

bool pirIdle()
{
  const PirReading &reading = pirGetReading();
  return debugInfo.pirReady && reading.eventState == PirEventState::IDLE;
}

bool pirActive()
{
  const PirReading &reading = pirGetReading();
  return debugInfo.pirReady && reading.eventState != PirEventState::IDLE;
}

bool pirStableForParking()
{
  const PirReading &reading = pirGetReading();
  return debugInfo.pirReady &&
         reading.eventState != PirEventState::EVENT_ACTIVE;
}

bool pirRefractoryActive(uint32_t nowMs)
{
  if (vehicleState == VehicleState::STARTUP_WAIT)
    return false;
  const uint16_t refractoryMs =
      vehicleState == VehicleState::PEDESTRIAN_STOP
          ? STOP_PIR_REFRACTORY_MS
          : PIR_REFRACTORY_MS;
  return static_cast<uint32_t>(nowMs - stateEnteredMs) < refractoryMs;
}

bool pirIdleForControl(uint32_t nowMs)
{
  return pirIdle() && !pirRefractoryActive(nowMs);
}

bool pirActiveForControl(uint32_t nowMs)
{
  return pirActive() && !pirRefractoryActive(nowMs);
}

bool parkingConfirmed(uint32_t nowMs)
{
  return pirStableForParking() &&
         !pirRefractoryActive(nowMs) &&
         debugInfo.distanceValid &&
         debugInfo.parkingConfirmCount >= PARKING_CONFIRM_COUNT;
}

bool distanceNull(bool distanceUpdated)
{
  return distanceUpdated && debugInfo.waveStatus != WaveStatus::VALID;
}

bool validDistanceUpdated(bool distanceUpdated)
{
  return distanceUpdated &&
         debugInfo.waveStatus == WaveStatus::VALID &&
         debugInfo.distanceValid;
}

bool distanceReleasedForCruise()
{
  return debugInfo.distanceValid &&
         debugInfo.filteredDistanceCm > PARKING_RELEASE_CM;
}

bool __attribute__((unused)) pedestrianRetreatDistance()
{
  return debugInfo.distanceValid &&
         debugInfo.filteredDistanceCm < PEDESTRIAN_RETREAT_CM;
}

bool __attribute__((unused)) pedestrianStopDistance()
{
  return debugInfo.distanceValid &&
         debugInfo.filteredDistanceCm >= PEDESTRIAN_RETREAT_CM &&
         debugInfo.filteredDistanceCm <= PEDESTRIAN_DANGER_CM;
}

bool pedestrianFarDistance()
{
  return debugInfo.distanceValid &&
         debugInfo.filteredDistanceCm > PEDESTRIAN_DANGER_CM;
}

bool enterRetreatForCurrentDistance(uint32_t nowMs,
                                    const __FlashStringHelper *reason)
{
  const RetreatLevel level = chooseRetreatLevel(
      true, debugInfo.distanceValid, debugInfo.filteredDistanceCm);
  if (level == RetreatLevel::NONE)
    return false;

  currentRetreatLevel = level;
  transitionTo(VehicleState::PEDESTRIAN_RETREAT, reason, nowMs);
  return true;
}

void updateParkingReleaseCount(bool acceptedDistance)
{
  if (vehicleState != VehicleState::PARKED)
  {
    parkingReleaseCount = 0;
    return;
  }

  const bool distanceReleased =
      acceptedDistance &&
      debugInfo.distanceValid &&
      debugInfo.filteredDistanceCm > PARKING_RELEASE_CM;
  const bool distanceNull =
      !acceptedDistance && debugInfo.waveStatus == WaveStatus::TIMEOUT;

  if (pirIdle() && (distanceReleased || distanceNull))
  {
    if (parkingReleaseCount < PARKING_RELEASE_COUNT)
      ++parkingReleaseCount;
  }
  else
  {
    parkingReleaseCount = 0;
  }
}

bool updateDistanceIfDue(uint32_t nowMs)
{
  if (!debugInfo.pirReady)
    return false;
  if (static_cast<uint32_t>(nowMs - lastWaveMeasurementMs) <
      WAVE_MEASUREMENT_INTERVAL_MS)
    return false;

  lastWaveMeasurementMs = nowMs;

  const WaveMeasurement measurement = measureDistance(WaveMode::PARKING);
  debugInfo.waveStatus = measurement.status;
  debugInfo.rawDistanceCm = measurement.distanceCm;

  if (measurement.status == WaveStatus::VALID)
  {
    debugInfo.waveTimeoutCount = 0;
    const bool accepted =
        pushDistanceSampleWithTransientLowFilter(measurement.distanceCm);
    debugInfo.distanceValid = distanceWindowCount > 0;
    if (accepted &&
        debugInfo.distanceValid &&
        debugInfo.filteredDistanceCm > PEDESTRIAN_DANGER_CM)
    {
      if (farCruiseCount < FORCE_CRUISE_FAR_COUNT)
        ++farCruiseCount;
    }
    else
    {
      farCruiseCount = 0;
    }

    if (accepted && distanceInParkingBand(debugInfo.filteredDistanceCm))
    {
      if (debugInfo.parkingConfirmCount < PARKING_CONFIRM_COUNT)
        ++debugInfo.parkingConfirmCount;
    }
    else
    {
      debugInfo.parkingConfirmCount = 0;
    }

    updateParkingReleaseCount(accepted);
  }
  else
  {
    pendingTransientLowDistance = false;
    debugInfo.distanceValid = false;
    debugInfo.rawDistanceCm = 0.0F;
    debugInfo.parkingConfirmCount = 0;
    parkingReleaseCount = 0;
    farCruiseCount = 0;
    if (debugInfo.waveTimeoutCount < 255) ++debugInfo.waveTimeoutCount;
  }

  return true;
}

const __FlashStringHelper *stateText(VehicleState state)
{
  switch (state)
  {
  case VehicleState::STARTUP_WAIT: return F("STARTUP");
  case VehicleState::CRUISE_FORWARD: return F("CRUISE");
  case VehicleState::PEDESTRIAN_STOP: return F("STOP");
  case VehicleState::PEDESTRIAN_RETREAT: return F("RETREAT");
  case VehicleState::PARKED: return F("PARKED");
  case VehicleState::SENSOR_FAULT_STOP: return F("FAULT");
  default: return F("FAULT");
  }
}

const __FlashStringHelper *retreatText(RetreatLevel level)
{
  switch (level)
  {
  case RetreatLevel::SLOW: return F("SLOW");
  case RetreatLevel::NORMAL: return F("NORMAL");
  case RetreatLevel::URGENT: return F("URGENT");
  default: return F("NONE");
  }
}

const __FlashStringHelper *pedestrianMotionText(PedestrianMotion motion)
{
  switch (motion)
  {
  case PedestrianMotion::APPROACH: return F("APPROACH");
  case PedestrianMotion::DEPART: return F("DEPART");
  default: return F("STABLE");
  }
}

const __FlashStringHelper *waveStatusText(WaveStatus status)
{
  return status == WaveStatus::VALID ? F("VALID") : F("TIMEOUT");
}

void printRetreatEntry()
{
#if defined(ENABLE_MOTOR_SERIAL_OUTPUT)
  Serial.print(F("Motor retreat: level="));
  Serial.print(retreatText(currentRetreatLevel));
  Serial.print(F(", mode=until_distance_stable_or_increasing"));
  Serial.print(F(", pwm="));
  Serial.print(debugInfo.lfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.lrCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rfCommandPwm); Serial.print(',');
  Serial.println(debugInfo.rrCommandPwm);
#endif
}

void transitionTo(VehicleState nextState,
                  const __FlashStringHelper *reason,
                  uint32_t nowMs)
{
  if (vehicleState == nextState)
    return;

  vehicleState = nextState;
  debugInfo.state = nextState;
  stateEnteredMs = nowMs;
  lastTransitionReason = reason;
  parkingReleaseCount = 0;

  switch (nextState)
  {
  case VehicleState::STARTUP_WAIT:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    resetPedestrianMotionTrend();
    gyroStopHeadingHold();
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::CRUISE_FORWARD:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    resetPedestrianMotionTrend();
    gyroStartHeadingHold();
    driveForward();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::PEDESTRIAN_STOP:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    resetPedestrianMotionTrend();
    gyroStopHeadingHold();
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::PEDESTRIAN_RETREAT:
    retreatStartedMs = nowMs;
    debugInfo.retreatLevel = currentRetreatLevel;
    gyroStartHeadingHold();
    driveBackward(currentRetreatLevel);
    pirNotifyMotorChange(true);
    printRetreatEntry();
    break;

  case VehicleState::PARKED:
  case VehicleState::SENSOR_FAULT_STOP:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    gyroStopHeadingHold();
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;
  }

#if defined(ENABLE_MOTOR_SERIAL_OUTPUT)
  Serial.print(F("Motor state: "));
  Serial.print(stateText(vehicleState));
  Serial.print(F(", reason="));
  Serial.println(reason);
#endif
}

bool parkingReleaseConfirmed()
{
  return parkingReleaseCount >= PARKING_RELEASE_COUNT;
}

bool sensorFaultActive()
{
  return ENABLE_SENSOR_FAULT_STOP &&
         debugInfo.waveTimeoutCount >= SENSOR_FAULT_TIMEOUT_COUNT;
}

bool forceCruiseOnNullDistance()
{
  return debugInfo.pirReady &&
         debugInfo.waveTimeoutCount >= FORCE_CRUISE_TIMEOUT_COUNT;
}

bool forceCruiseOnFarDistance()
{
  return debugInfo.pirReady &&
         farCruiseCount >= FORCE_CRUISE_FAR_COUNT;
}

bool retreatMinTimeElapsed(uint32_t nowMs)
{
  return static_cast<uint32_t>(nowMs - retreatStartedMs) >=
         RETREAT_MIN_TIME_MS;
}

void printDebugIfDue(uint32_t nowMs)
{
#if !defined(ENABLE_MOTOR_SERIAL_OUTPUT)
  (void)nowMs;
  return;
#else
  if (static_cast<uint32_t>(nowMs - lastDebugMs) < DEBUG_INTERVAL_MS)
    return;
  lastDebugMs = nowMs;

  Serial.print(F("MOTOR,state="));
  Serial.print(stateText(vehicleState));
  Serial.print(F(",retreat="));
  Serial.print(retreatText(currentRetreatLevel));
  Serial.print(F(",wave="));
  Serial.print(waveStatusText(debugInfo.waveStatus));
  Serial.print(F(",raw_cm="));
  if (debugInfo.waveStatus == WaveStatus::VALID)
    Serial.print(debugInfo.rawDistanceCm, 1);
  else
    Serial.print(F("NA"));
  Serial.print(F(",filtered_cm="));
  if (distanceWindowCount > 0)
    Serial.print(debugInfo.filteredDistanceCm, 1);
  else
    Serial.print(F("NA"));
  Serial.print(F(",pir_ready="));
  Serial.print(debugInfo.pirReady ? 1 : 0);
  Serial.print(F(",pir_threat="));
  Serial.print(debugInfo.pirThreat ? 1 : 0);
  Serial.print(F(",motion="));
  Serial.print(pedestrianMotionText(debugInfo.pedestrianMotion));
  Serial.print(F(",pwm="));
  Serial.print(debugInfo.lfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.lrCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rrCommandPwm);
  Serial.print(F(",timeouts="));
  Serial.print(debugInfo.waveTimeoutCount);
  Serial.print(F(",park_count="));
  Serial.print(debugInfo.parkingConfirmCount);
  Serial.print(F(",park_release_count="));
  Serial.print(parkingReleaseCount);
  Serial.print(F(",far_count="));
  Serial.print(farCruiseCount);
  Serial.print(F(",reason="));
  Serial.println(lastTransitionReason ? lastTransitionReason : F("none"));
#endif
}

void serviceGyroForVehicleState()
{
  const bool calibrationStationary =
      vehicleState == VehicleState::STARTUP_WAIT;
  const bool correctionState =
      vehicleState == VehicleState::CRUISE_FORWARD ||
      vehicleState == VehicleState::PEDESTRIAN_RETREAT;

  gyroSetCalibrationStationary(calibrationStationary);

  // The gyro is serviced during startup only to complete its static
  // calibration. Heading correction is serviced exclusively while the car
  // is driving forward or backward; stop, parked, and fault states do not
  // start or continue gyro correction.
  if (calibrationStationary || correctionState)
    gyroUpdate();
  else
    gyroStopHeadingHold();
}
} // namespace

void motorBegin()
{
  setupWheelPins(LF_WHEEL);
  setupWheelPins(LR_WHEEL);
  setupWheelPins(RF_WHEEL);
  setupWheelPins(RR_WHEEL);

  // Ensure A0/A1 ultrasonic pin modes and Timer1 ownership are initialized
  // before motorUpdate starts calling measureDistance().
  waveBegin();

  stopAllMotors();
  gyroBegin();
  gyroSetCalibrationStationary(true);
  gyroStopHeadingHold();
  pirNotifyMotorChange(false);

  vehicleState = VehicleState::STARTUP_WAIT;
  currentRetreatLevel = RetreatLevel::NONE;
  debugInfo.state = vehicleState;
  debugInfo.retreatLevel = currentRetreatLevel;
  debugInfo.waveStatus = WaveStatus::TIMEOUT;
  debugInfo.distanceValid = false;
  debugInfo.rawDistanceCm = 0.0F;
  debugInfo.filteredDistanceCm = 0.0F;
  debugInfo.pirReady = pirReady();
  debugInfo.pirThreat = false;
  debugInfo.pedestrianMotion = PedestrianMotion::STABLE;
  debugInfo.waveTimeoutCount = 0;
  debugInfo.parkingConfirmCount = 0;
  distanceWindowCount = 0;
  distanceWindowIndex = 0;
  pendingTransientLowDistance = false;
  parkingReleaseCount = 0;
  farCruiseCount = 0;
  pedestrianTrendReferenceValid = false;
  pedestrianTrendReferenceCm = 0.0F;
  stateEnteredMs = millis();
  lastWaveMeasurementMs = 0;
  lastDebugMs = 0;
  retreatStartedMs = 0;
  lastTransitionReason = F("motorBegin");
  motorInitialized = true;

#if defined(ENABLE_MOTOR_SERIAL_OUTPUT)
  Serial.println(F("Motor controller ready; waiting for PIR calibration."));
#endif
}

void startMotorForward20SecondTest()
{
  // Legacy entry point kept for older sketches. The current controller is not
  // time-limited; safety and parking states own stopping behavior.
  if (!motorInitialized)
    motorBegin();
  const uint32_t nowMs = millis();
  if (pirReady())
    transitionTo(VehicleState::CRUISE_FORWARD,
                 F("legacy forward start"),
                 nowMs);
  else
    transitionTo(VehicleState::STARTUP_WAIT,
                 F("legacy start waits for PIR"),
                 nowMs);
}

void motorUpdate()
{
  if (!motorInitialized)
    motorBegin();

  const uint32_t nowMs = millis();
  serviceGyroForVehicleState();
  pirUpdate();

  debugInfo.pirReady = pirReady();
  const bool distanceUpdated = updateDistanceIfDue(nowMs);
  debugInfo.pirReady = pirReady();
  updatePedestrianMotionFromDistance(distanceUpdated);
  debugInfo.pirThreat =
      debugInfo.pirReady &&
      debugInfo.pedestrianMotion == PedestrianMotion::APPROACH;

  if (!debugInfo.pirReady && vehicleState != VehicleState::STARTUP_WAIT)
    transitionTo(VehicleState::STARTUP_WAIT, F("PIR not ready"), nowMs);

  const bool forceCruise =
      forceCruiseOnNullDistance() || forceCruiseOnFarDistance();

  if (forceCruise &&
      vehicleState != VehicleState::STARTUP_WAIT &&
      vehicleState != VehicleState::CRUISE_FORWARD &&
      vehicleState != VehicleState::SENSOR_FAULT_STOP)
  {
    transitionTo(VehicleState::CRUISE_FORWARD,
                 forceCruiseOnNullDistance()
                     ? F("ultrasonic NULL x3; force cruise")
                     : F("ultrasonic far x3; force cruise"),
                 nowMs);
  }

  // The distance measurement can occupy the main loop for tens of
  // milliseconds. Service once more before applying this iteration's motor
  // command so the 10 ms gyro scheduler is not unnecessarily delayed by the
  // sensor-processing path.
  serviceGyroForVehicleState();

  switch (vehicleState)
  {
  case VehicleState::STARTUP_WAIT:
    stopAllMotors();
    if (debugInfo.pirReady)
      transitionTo(VehicleState::CRUISE_FORWARD,
                   F("PIR calibration complete"),
                   nowMs);
    break;

  case VehicleState::CRUISE_FORWARD:
    driveForward();
    if (sensorFaultActive())
    {
      transitionTo(VehicleState::SENSOR_FAULT_STOP,
                   F("ultrasonic timeout fault"),
                   nowMs);
    }
    else if (forceCruise)
    {
      break;
    }
    else if (pirActiveForControl(nowMs))
    {
      if (validDistanceUpdated(distanceUpdated))
      {
        if (debugInfo.filteredDistanceCm < PEDESTRIAN_DANGER_CM)
        {
          transitionTo(VehicleState::PEDESTRIAN_STOP,
                       F("PIR active inside stop range"),
                       nowMs);
        }
      }
    }
    else if (parkingConfirmed(nowMs))
    {
      transitionTo(VehicleState::PARKED,
                   F("parking band confirmed"),
                   nowMs);
    }
    else if (debugInfo.distanceValid &&
             distanceTooCloseToWall(debugInfo.filteredDistanceCm))
    {
      transitionTo(VehicleState::PARKED,
                   F("wall too close; stop without reverse"),
                   nowMs);
    }
    break;

  case VehicleState::PEDESTRIAN_STOP:
    stopAllMotors();
    if (sensorFaultActive())
    {
      transitionTo(VehicleState::SENSOR_FAULT_STOP,
                   F("ultrasonic timeout fault"),
                   nowMs);
      break;
    }
    if (pirRefractoryActive(nowMs))
      break;

    if (pirIdle())
    {
      if (parkingConfirmed(nowMs))
      {
        transitionTo(VehicleState::PARKED,
                     F("parking band while stopped"),
                     nowMs);
      }
      else if (debugInfo.distanceValid &&
               distanceTooCloseToWall(debugInfo.filteredDistanceCm))
      {
        transitionTo(VehicleState::PARKED,
                     F("wall too close while stopped"),
                     nowMs);
      }
      else if (distanceNull(distanceUpdated) ||
               (validDistanceUpdated(distanceUpdated) &&
                distanceReleasedForCruise()))
      {
        transitionTo(VehicleState::CRUISE_FORWARD,
                     distanceNull(distanceUpdated)
                         ? F("PIR idle and ultrasonic NULL")
                         : F("PIR idle and distance released"),
                     nowMs);
      }
      break;
    }

    if (distanceNull(distanceUpdated))
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   F("PIR active and ultrasonic NULL"),
                   nowMs);
      break;
    }

    if (validDistanceUpdated(distanceUpdated))
    {
      if (debugInfo.filteredDistanceCm < PEDESTRIAN_RETREAT_CM)
      {
        enterRetreatForCurrentDistance(
            nowMs, F("PIR active inside retreat distance"));
      }
    }
    break;

  case VehicleState::PEDESTRIAN_RETREAT:
    driveBackward(currentRetreatLevel);
    if (!retreatMinTimeElapsed(nowMs))
      break;
    if (pirRefractoryActive(nowMs))
      break;

    if (pirIdleForControl(nowMs))
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   F("PIR idle; stop retreat"),
                   nowMs);
    }
    else if (distanceNull(distanceUpdated))
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   F("PIR active and ultrasonic NULL"),
                   nowMs);
    }
    else if (distanceUpdated &&
             debugInfo.pedestrianMotion != PedestrianMotion::APPROACH)
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   debugInfo.pedestrianMotion == PedestrianMotion::DEPART
                       ? F("distance increasing; stop retreat")
                       : F("distance stable; stop retreat"),
                   nowMs);
    }
    break;

  case VehicleState::PARKED:
    stopAllMotors();
    if (pirRefractoryActive(nowMs))
      break;

    if (pirActiveForControl(nowMs))
    {
      if (distanceNull(distanceUpdated))
      {
        transitionTo(VehicleState::PEDESTRIAN_STOP,
                     F("PIR active and ultrasonic NULL"),
                     nowMs);
      }
      else if (validDistanceUpdated(distanceUpdated))
      {
        if (debugInfo.filteredDistanceCm < PEDESTRIAN_RETREAT_CM)
        {
          enterRetreatForCurrentDistance(
              nowMs, F("PIR active inside retreat distance"));
        }
        else if (debugInfo.filteredDistanceCm < PEDESTRIAN_DANGER_CM)
        {
          transitionTo(VehicleState::PEDESTRIAN_STOP,
                       F("PIR active inside stop range"),
                       nowMs);
        }
        else if (pedestrianFarDistance())
        {
          transitionTo(VehicleState::CRUISE_FORWARD,
                       debugInfo.pedestrianMotion == PedestrianMotion::DEPART
                           ? F("PIR active far and distance increasing")
                           : F("PIR active far and distance stable"),
                       nowMs);
        }
      }
    }
    else if (parkingReleaseConfirmed())
    {
      transitionTo(VehicleState::CRUISE_FORWARD,
                   F("parking release distance confirmed"),
                   nowMs);
    }
    break;

  case VehicleState::SENSOR_FAULT_STOP:
    stopAllMotors();
    break;
  }

  printDebugIfDue(nowMs);
}

void motorStop()
{
  stopAllMotors();
  pirNotifyMotorChange(false);
}

void motorEmergencyStop()
{
  if (!motorInitialized)
    motorBegin();
  transitionTo(VehicleState::PEDESTRIAN_STOP,
               F("external emergency stop"),
               millis());
}

VehicleState motorGetState()
{
  return vehicleState;
}

const MotorDebugInfo &motorGetDebugInfo()
{
  return debugInfo;
}
