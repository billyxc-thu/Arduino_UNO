#include <Arduino.h>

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
constexpr uint8_t LF_FORWARD_SPEED = 160;
constexpr uint8_t LR_FORWARD_SPEED = 160;
constexpr uint8_t RF_FORWARD_SPEED = 150;
constexpr uint8_t RR_FORWARD_SPEED = 150;

// Four independent base reverse speeds. Retreat levels scale these values;
// PIR and ultrasonic readings never map directly to continuous PWM values.
constexpr uint8_t LF_RETREAT_BASE_SPEED = 160;
constexpr uint8_t LR_RETREAT_BASE_SPEED = 160;
constexpr uint8_t RF_RETREAT_BASE_SPEED = 150;
constexpr uint8_t RR_RETREAT_BASE_SPEED = 150;

constexpr uint8_t RETREAT_SLOW_PERCENT = 75;
constexpr uint8_t RETREAT_NORMAL_PERCENT = 100;
constexpr uint8_t RETREAT_URGENT_PERCENT = 120;

constexpr float PEDESTRIAN_DANGER_CM = 100.0F;
constexpr float PEDESTRIAN_CLOSE_CM = 70.0F;
constexpr float PEDESTRIAN_VERY_CLOSE_CM = 50.0F;
constexpr float PEDESTRIAN_SAFE_CM = 120.0F;

constexpr float PARKING_MIN_CM = 30.0F;
constexpr float PARKING_MAX_CM = 50.0F;
constexpr uint8_t PARKING_CONFIRM_COUNT = 3;

constexpr uint16_t WAVE_MEASUREMENT_INTERVAL_MS = 60;
constexpr uint16_t PEDESTRIAN_STOP_HOLD_MS = 300;
constexpr uint16_t RETREAT_SLOW_TIME_MS = 400;
constexpr uint16_t RETREAT_NORMAL_TIME_MS = 600;
constexpr uint16_t RETREAT_URGENT_TIME_MS = 800;
constexpr uint16_t DEBUG_INTERVAL_MS = 300;

// Parking-mode ultrasonic timeouts are normal beyond roughly two meters. Keep
// this disabled unless the receiver chain is known to produce valid echoes in
// the operating corridor and a long timeout streak should force a stop.
constexpr bool ENABLE_SENSOR_FAULT_STOP = false;
constexpr uint8_t SENSOR_FAULT_TIMEOUT_COUNT = 25;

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

const __FlashStringHelper *lastTransitionReason = nullptr;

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

uint16_t retreatDurationFor(RetreatLevel level)
{
  switch (level)
  {
  case RetreatLevel::SLOW: return RETREAT_SLOW_TIME_MS;
  case RetreatLevel::NORMAL: return RETREAT_NORMAL_TIME_MS;
  case RetreatLevel::URGENT: return RETREAT_URGENT_TIME_MS;
  default: return 0;
  }
}

void driveForward()
{
  applyWheelCommands(LF_FORWARD_SPEED,
                     LR_FORWARD_SPEED,
                     RF_FORWARD_SPEED,
                     RR_FORWARD_SPEED);
}

void driveBackward(RetreatLevel level)
{
  const uint8_t percent = retreatPercentFor(level);
  applyWheelCommands(-static_cast<int16_t>(
                         scalePwm(LF_RETREAT_BASE_SPEED, percent)),
                     -static_cast<int16_t>(
                         scalePwm(LR_RETREAT_BASE_SPEED, percent)),
                     -static_cast<int16_t>(
                         scalePwm(RF_RETREAT_BASE_SPEED, percent)),
                     -static_cast<int16_t>(
                         scalePwm(RR_RETREAT_BASE_SPEED, percent)));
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

bool pirApproachThreat()
{
  const PirReading &reading = pirGetReading();
  return pirHasApproachThreat() ||
         reading.pirClass == PirClass::POSSIBLE_APPROACH ||
         reading.pirClass == PirClass::APPROACH;
}

bool pirIdle()
{
  const PirReading &reading = pirGetReading();
  return debugInfo.pirReady && reading.eventState == PirEventState::IDLE;
}

void updateDistanceIfDue(uint32_t nowMs)
{
  if (!debugInfo.pirReady)
    return;
  if (static_cast<uint32_t>(nowMs - lastWaveMeasurementMs) <
      WAVE_MEASUREMENT_INTERVAL_MS)
    return;

  lastWaveMeasurementMs = nowMs;

  const WaveMeasurement measurement = measureDistance(WaveMode::PARKING);
  debugInfo.waveStatus = measurement.status;
  debugInfo.rawDistanceCm = measurement.distanceCm;

  if (measurement.status == WaveStatus::VALID)
  {
    debugInfo.distanceValid = true;
    debugInfo.waveTimeoutCount = 0;
    pushDistanceSample(measurement.distanceCm);

    if (distanceInParkingBand(debugInfo.filteredDistanceCm))
    {
      if (debugInfo.parkingConfirmCount < PARKING_CONFIRM_COUNT)
        ++debugInfo.parkingConfirmCount;
    }
    else
    {
      debugInfo.parkingConfirmCount = 0;
    }
  }
  else
  {
    debugInfo.distanceValid = false;
    debugInfo.rawDistanceCm = 0.0F;
    debugInfo.parkingConfirmCount = 0;
    if (debugInfo.waveTimeoutCount < 255) ++debugInfo.waveTimeoutCount;
  }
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

const __FlashStringHelper *waveStatusText(WaveStatus status)
{
  return status == WaveStatus::VALID ? F("VALID") : F("TIMEOUT");
}

void printRetreatEntry()
{
  Serial.print(F("Motor retreat: level="));
  Serial.print(retreatText(currentRetreatLevel));
  Serial.print(F(", duration_ms="));
  Serial.print(retreatDurationFor(currentRetreatLevel));
  Serial.print(F(", pwm="));
  Serial.print(debugInfo.lfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.lrCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rfCommandPwm); Serial.print(',');
  Serial.println(debugInfo.rrCommandPwm);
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

  switch (nextState)
  {
  case VehicleState::STARTUP_WAIT:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::CRUISE_FORWARD:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    driveForward();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::PEDESTRIAN_STOP:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;

  case VehicleState::PEDESTRIAN_RETREAT:
    retreatStartedMs = nowMs;
    debugInfo.retreatLevel = currentRetreatLevel;
    driveBackward(currentRetreatLevel);
    pirNotifyMotorChange(true);
    printRetreatEntry();
    break;

  case VehicleState::PARKED:
  case VehicleState::SENSOR_FAULT_STOP:
    currentRetreatLevel = RetreatLevel::NONE;
    debugInfo.retreatLevel = currentRetreatLevel;
    stopAllMotors();
    pirNotifyMotorChange(false);
    break;
  }

  Serial.print(F("Motor state: "));
  Serial.print(stateText(vehicleState));
  Serial.print(F(", reason="));
  Serial.println(reason);
}

bool parkingConfirmed()
{
  return pirIdle() &&
         debugInfo.distanceValid &&
         debugInfo.parkingConfirmCount >= PARKING_CONFIRM_COUNT;
}

bool sensorFaultActive()
{
  return ENABLE_SENSOR_FAULT_STOP &&
         debugInfo.waveTimeoutCount >= SENSOR_FAULT_TIMEOUT_COUNT;
}

bool stopHoldElapsed(uint32_t nowMs)
{
  return static_cast<uint32_t>(nowMs - stateEnteredMs) >=
         PEDESTRIAN_STOP_HOLD_MS;
}

bool retreatTimeElapsed(uint32_t nowMs)
{
  return static_cast<uint32_t>(nowMs - retreatStartedMs) >=
         retreatDurationFor(currentRetreatLevel);
}

void printDebugIfDue(uint32_t nowMs)
{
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
  Serial.print(F(",pwm="));
  Serial.print(debugInfo.lfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.lrCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rfCommandPwm); Serial.print(',');
  Serial.print(debugInfo.rrCommandPwm);
  Serial.print(F(",timeouts="));
  Serial.print(debugInfo.waveTimeoutCount);
  Serial.print(F(",park_count="));
  Serial.print(debugInfo.parkingConfirmCount);
  Serial.print(F(",reason="));
  Serial.println(lastTransitionReason ? lastTransitionReason : F("none"));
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
  debugInfo.waveTimeoutCount = 0;
  debugInfo.parkingConfirmCount = 0;
  distanceWindowCount = 0;
  distanceWindowIndex = 0;
  stateEnteredMs = millis();
  lastWaveMeasurementMs = 0;
  lastDebugMs = 0;
  retreatStartedMs = 0;
  lastTransitionReason = F("motorBegin");
  motorInitialized = true;

  Serial.println(F("Motor controller ready; waiting for PIR calibration."));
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
  pirUpdate();

  debugInfo.pirReady = pirReady();
  debugInfo.pirThreat = debugInfo.pirReady && pirApproachThreat();
  updateDistanceIfDue(nowMs);
  debugInfo.pirReady = pirReady();
  debugInfo.pirThreat = debugInfo.pirReady && pirApproachThreat();

  if (!debugInfo.pirReady && vehicleState != VehicleState::STARTUP_WAIT)
    transitionTo(VehicleState::STARTUP_WAIT, F("PIR not ready"), nowMs);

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
    else if (debugInfo.pirThreat)
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   F("PIR approach threat"),
                   nowMs);
    }
    else if (parkingConfirmed())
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
    if (parkingConfirmed() && !debugInfo.pirThreat)
    {
      transitionTo(VehicleState::PARKED,
                   F("parking band while stopped"),
                   nowMs);
      break;
    }
    if (!stopHoldElapsed(nowMs))
      break;

    if (debugInfo.pirThreat)
    {
      const RetreatLevel level = chooseRetreatLevel(
          true, debugInfo.distanceValid, debugInfo.filteredDistanceCm);
      if (level != RetreatLevel::NONE)
      {
        currentRetreatLevel = level;
        transitionTo(VehicleState::PEDESTRIAN_RETREAT,
                     F("pedestrian inside retreat range"),
                     nowMs);
      }
    }
    else
    {
      if (debugInfo.distanceValid &&
          distanceTooCloseToWall(debugInfo.filteredDistanceCm))
      {
        transitionTo(VehicleState::PARKED,
                     F("front wall too close after threat"),
                     nowMs);
      }
      else
      {
        transitionTo(VehicleState::CRUISE_FORWARD,
                     F("PIR threat cleared"),
                     nowMs);
      }
    }
    break;

  case VehicleState::PEDESTRIAN_RETREAT:
    driveBackward(currentRetreatLevel);
    if (retreatTimeElapsed(nowMs))
    {
      transitionTo(VehicleState::PEDESTRIAN_STOP,
                   F("retreat pulse complete"),
                   nowMs);
    }
    break;

  case VehicleState::PARKED:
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
