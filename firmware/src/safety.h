#pragma once

#include <Arduino.h>

void rosStop(bool latch);
void rosFaultStop(const char *why);
void faultAckReply(uint32_t seq, const char *reason);
const char *faultAckGuard();
const char *faultAckVin();
void serviceFaultAck();
