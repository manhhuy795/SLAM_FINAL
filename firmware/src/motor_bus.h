#pragma once

#include <Arduino.h>

struct VelTraceRow;

bool probe(uint8_t addr);
void stopMotors();
bool writeMkeChannels(int a, int b, uint32_t runMs, VelTraceRow *velRow = nullptr);
void motorCommand(int a, int b, uint32_t runMs);
void initMotorBus();
