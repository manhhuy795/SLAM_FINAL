#include "firmware_state.h"
#include "imu.h"
#include "motor_bus.h"

#include <Wire.h>
#include <math.h>

bool mpuWrite(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  return Wire.endTransmission() == 0;
}
bool readImu(ImuRaw &out) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write((uint8_t)0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; ++i) {
    const uint16_t hi = (uint8_t)Wire.read(), lo = (uint8_t)Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  out.ax = raw[0] / 16384.0f;
  out.ay = raw[1] / 16384.0f;
  out.az = raw[2] / 16384.0f;
  out.temperature = raw[3] / 340.0f + 36.53f;
  out.gx = raw[4] / 131.0f;
  out.gy = raw[5] / 131.0f;
  out.gz = raw[6] / 131.0f;
  return true;
}
bool imuHealthy() {
  return imuOK && lastImuOK != 0 && (uint32_t)(millis() - lastImuOK) <= IMU_STALE_MS;
}
bool calibrateImu() {
  imuOK = false;
  lastImuOK = 0;
  if (!probe(MPU_ADDR) || !mpuWrite(0x6B, 0x00)) return false;
  delay(100);
  if (!mpuWrite(0x1B, 0x00) || !mpuWrite(0x1C, 0x00)) return false;
  double sum = 0, sum2 = 0, normSum = 0;
  uint16_t good = 0;
  for (int i = 0; i < 240; ++i) {
    ImuRaw s;
    if (readImu(s)) {
      sum += s.gz; sum2 += (double)s.gz * s.gz;
      normSum += sqrtf(s.ax*s.ax + s.ay*s.ay + s.az*s.az);
      good++;
    }
    delay(4);
  }
  if (good < 210) return false;
  const double mean = sum / good;
  const double sigma = sqrt(fmax(0.0, sum2 / good - mean * mean));
  const double gravity = normSum / good;
  if (fabs(mean) > 8.0 || sigma > 1.5 || gravity < 0.70 || gravity > 1.30) return false;
  biasZ = (float)mean;
  imuOK = true;
  lastImuOK = millis();
  lastOdom = 0;
  return true;
}
