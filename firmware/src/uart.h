#pragma once

#include <Arduino.h>

enum class CommandPort : uint8_t;
struct ReplyBacklog;

bool parseRosFloat(const char *text, float &value);
void queueRosReply(const char *line);
void serviceUsbTx();
bool executeRosLine(char *line, CommandPort source);
void pollRosSerial();
void pollUsbSerial();
void serviceRosTx();
