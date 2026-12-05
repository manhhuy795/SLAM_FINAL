#pragma once

#include <Arduino.h>

constexpr uint32_t ENC_CAPTURE_CAPACITY=1024, ENC_CAPTURE_BLOCK=8;
enum class EncoderEdgeMode : uint8_t { OFF, BOTH, RISE, FALL };
struct EncoderCapture {
  struct Edge {uint32_t ticks;uint8_t channel,level;};
  struct EdgeCounts {
    uint32_t irq[2]{},valid=0,invalid=0,same=0;
    int hardware[2]{},error[2]{};
  } edgeCounts[2];
  Edge edges[ENC_CAPTURE_CAPACITY];
  uint32_t run=0, startedUs=0, elapsedUs=0, durationMs=0, clockHz=0;
  uint32_t count=0, dropped=0;
  int32_t isrTicks[2]{}, pcntTicks[2]{};
  int pcntError[2]{}, driverError=0;
  uint8_t ab[2]{};
  EncoderEdgeMode edgeMode=EncoderEdgeMode::OFF;
  bool right=false, active=false;
  const char *state="IDLE";
};
struct EncoderEdges {
  uint32_t irq[2]{}, valid=0, invalid=0, same=0, transition[16]{};
};
struct EncoderSnapshot {
  EncoderEdges edges;
  int32_t ticks;
  uint8_t ab;
};
extern EncoderCapture encCapture;
extern portMUX_TYPE encCaptureMux;

void encoderDiagnostics(bool right, EncoderSnapshot &snapshot);
void counts(int32_t &l, int32_t &r);
void encoderActivity(uint32_t &l, uint32_t &r);
void zeroPose();
esp_err_t getEncoderPcnt(bool right, int &ticks);
int startEncoderEdgeCounters(EncoderEdgeMode mode);
int startEncoderCaptureHardware(bool right, uint32_t &hz);
void encoderCaptureSnapshot(unsigned endpoint);
void finishEncoderCapture(const char *state);
void serviceEncoderCapture();
bool encoderCaptureStopped();
void initEncoders();
