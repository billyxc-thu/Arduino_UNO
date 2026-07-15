#pragma once

#include <Arduino.h>

void gyroBegin();
void gyroUpdate();

void gyroSetCalibrationStationary(bool stationary);

bool gyroReady();
bool gyroConnected();
bool gyroDataValid();

void gyroStartHeadingHold();
void gyroStopHeadingHold();
bool gyroHeadingHoldActive();

float gyroGetRawXRateDps();
float gyroGetRawYRateDps();
float gyroGetRawZRateDps();
float gyroGetCorrectedZRateDps();
float gyroGetFilteredZRateDps();
float gyroGetYawDeg();
float gyroGetTargetYawDeg();
float gyroGetHeadingErrorDeg();
int16_t gyroGetCorrectionPwm();
