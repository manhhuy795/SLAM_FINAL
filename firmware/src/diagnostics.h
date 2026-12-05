#pragma once

#include <Arduino.h>

struct StartTraceEntry;

StartTraceEntry *appendStartTrace(const char *event, uint32_t sentMs, char channel, uint8_t mode,
                                 int pwm, uint32_t duration, int error, const char *fault, uint32_t i2cDoneMs=0);
void beginStartTrace(uint32_t seq, bool pOnly, const char *event="BEGIN");
void captureUsbPidSample();
void runRosBench();
