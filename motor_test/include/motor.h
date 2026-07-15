#pragma once

// Motor controller lifecycle.
void motorTestBegin();
void motorTestUpdate();
bool motorTestIsRunning();

// Other continuously running peripherals used by the sketch.
void alarmBegin();
void alarmUpdate();
void pirBegin();
void pirUpdate();
