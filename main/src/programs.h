#pragma once

#include <Arduino.h>

enum class WaveStatus : uint8_t;

// Motor control

enum class VehicleState : uint8_t
{
  STARTUP_WAIT,
  CRUISE_FORWARD,
  PEDESTRIAN_STOP,
  PEDESTRIAN_RETREAT,
  PARKED,
  SENSOR_FAULT_STOP
};

enum class PedestrianMotion : uint8_t
{
  STABLE,
  APPROACH,
  DEPART
};

enum class RetreatLevel : uint8_t
{
  NONE,
  SLOW,
  NORMAL,
  URGENT
};

struct MotorDebugInfo
{
  VehicleState state;
  RetreatLevel retreatLevel;
  WaveStatus waveStatus;
  bool distanceValid;
  float rawDistanceCm;
  float filteredDistanceCm;
  bool pirReady;
  bool pirThreat;
  PedestrianMotion pedestrianMotion;
  int16_t lfCommandPwm;
  int16_t lrCommandPwm;
  int16_t rfCommandPwm;
  int16_t rrCommandPwm;
  uint8_t waveTimeoutCount;
  uint8_t parkingConfirmCount;
};

// Initialize all motor-control pins and leave every motor stopped.
void motorBegin();

// Legacy forward-start entry. The current controller remains safety/parking
// state-machine driven rather than time-limited.
void startMotorForward20SecondTest();

// Non-blocking vehicle controller update. Call this repeatedly from loop().
void motorUpdate();

// Stop all four motors immediately without changing sensor state.
void motorStop();

// Immediately stop all four motors and cancel the active forward test.
void motorEmergencyStop();

VehicleState motorGetState();
const MotorDebugInfo &motorGetDebugInfo();

// Standalone motor wiring/speed test. This does not enter motorUpdate() or the
// final vehicle-control state machine.
void motorTestBegin();
void motorTestUpdate();
bool motorTestIsRunning();

// PIR detection

enum class PirEventState : uint8_t
{
  IDLE,
  EVENT_ACTIVE,
  EVENT_RECOVERY
};

enum class PirClass : uint8_t
{
  UNKNOWN,
  POSSIBLE_APPROACH,
  POSSIBLE_DEPART,
  APPROACH,
  DEPART
};

enum class PirNewPhaseType : uint8_t
{
  NONE,
  SEPARATION_EVIDENCE,
  NEW_APPROACH_EVIDENCE,
  UNKNOWN_CHANGE
};

enum class PirFirstAction : uint8_t
{
  NONE,
  POSSIBLE_APPROACH,
  POSSIBLE_DEPART,
  APPROACH,
  DEPART,
  UNKNOWN
};

enum class PirLobeSequenceState : uint8_t
{
  WAIT_FIRST_LOBE,
  APPROACH_WAIT_POSITIVE,
  DEPART_WAIT_NEGATIVE,
  APPROACH_CONFIRMED,
  DEPART_CONFIRMED,
  SEQUENCE_UNKNOWN
};

struct PirReading
{
  int16_t rawAdc;
  int16_t filteredAdc;
  int16_t baseline;
  int16_t deviation;
  int16_t slope;
  uint16_t envelope;
  uint16_t eventId;
  int16_t approachScore;
  int16_t departScore;
  PirEventState eventState;
  PirClass pirClass;
  PirNewPhaseType newPhaseType;
  PirFirstAction firstAction;
  uint8_t firstActionConfidence;
  uint32_t firstActionTimeMs;
  bool firstActionLocked;
  bool firstActionConflict;
  PirLobeSequenceState lobeSequenceState;
  int8_t firstLobeSign;
  bool firstLobeLocked;
  bool secondLobeConfirmed;
  bool sequenceConflict;
  uint32_t firstLobeTimeMs;
  int16_t firstLobePeak;
  int16_t secondLobePeak;
  bool motionDetected;
  bool ready;
};

// Begin a non-blocking five-second static calibration on A2.
void pirBegin();
void pirUpdate();
bool pirReady();
const PirReading &pirGetReading();
uint16_t pirGetStartThreshold();
bool pirHasApproachThreat();

// Mark known motor switching transients without suppressing PIR sampling.
void pirNotifyMotorChange(bool retreating);

// Alarm output

// Configure A3 as the shared warning lamp / active buzzer output and keep it off.
void alarmBegin();

// Update the non-blocking alarm cadence from the current vehicle state.
void alarmUpdate(VehicleState vehicleState);

// Return the current A3 output state for OLED ALM display.
bool alarmIsOutputOn();

// PIR capture experiment

// Start an interactive serial-controlled PIR waveform capture tool on A2.
// Commands: a=start approach, d=start depart, s=stop, HELP, STATUS.
void pirCaptureBegin();
void pirCaptureUpdate();

// Ultrasonic ranging

enum class WaveMode : uint8_t
{
  LONG_RANGE,
  PARKING
};

enum class WaveStatus : uint8_t
{
  VALID,
  TIMEOUT
};

struct WaveMeasurement
{
  WaveStatus status;
  uint32_t echoTimeUs;
  float distanceCm;
};

// Configure A0 as the 40 kHz transmitter and A1 as the active-high echo input.
void waveBegin();

// Perform one complete blocking measurement. Calls are paced automatically to
// 80 ms in LONG_RANGE mode or 30 ms in PARKING mode (start-to-start).
WaveMeasurement measureDistance(WaveMode mode);

// Test-only measurement entry that does not pull in the PIR sampler while
// pacing between measurements. Use this for standalone wave/OLED experiments.
WaveMeasurement measureDistanceWithoutPirService(WaveMode mode);

// OLED display

// Initialize the SH1106 display on the Uno hardware I2C bus (A4/A5).
// Returns false when no display is found; the rest of the program may continue.
bool oledBegin();

// Periodically draw the attachment-style status screen using live system data.
// alarmOn is display-only; this module never controls an alarm output pin.
void oledShowStatus(const WaveMeasurement &measurement,
                    VehicleState vehicleState,
                    int pirRaw,
                    bool motionDetected,
                    bool alarmOn);
