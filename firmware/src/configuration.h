#pragma once

#include <Arduino.h>

struct ControlSettings;

bool validControl(const ControlSettings &c);
bool configureRos(const char *key, const char *txt);
void loadConfiguration();
