#pragma once

#include <Arduino.h>

struct ImuRaw { float ax, ay, az, gx, gy, gz, temperature; };

bool readImu(ImuRaw &out);
bool imuHealthy();
bool calibrateImu();
