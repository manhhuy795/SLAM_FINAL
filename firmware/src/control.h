#pragma once

#include <Arduino.h>

extern int32_t prevL, prevR;
void updateOdom();
const char *modeName();
void endMotion(const String &why);
void disarm(const String &why);
void startMotion(Mode mode, const String &name, int a, int b, float goal, uint32_t duration);
void controller();
void resetRosPid();
void runRosMotorAndWatchdog();
