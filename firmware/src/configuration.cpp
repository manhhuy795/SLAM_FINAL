#include "firmware_state.h"
#include "imu.h"
#include "control.h"
#include "uart.h"
#include "configuration.h"

#include <Preferences.h>
#include <errno.h>
#include <esp_system.h>

bool validControl(const ControlSettings &c) {
  if (c.version != 2 || !isfinite(c.filterMs) || c.filterMs < 0 || c.filterMs > 500 ||
      !isfinite(c.slew) || c.slew < 50 || c.slew > 1000) return false;
  for (const auto &w : c.wheel) {
    if (!isfinite(w.kp) || w.kp < 0 || w.kp > 500 ||
        !isfinite(w.ki) || w.ki < 0 || w.ki > 250 ||
        !isfinite(w.kd) || w.kd < 0 || w.kd > 100 ||
        !isfinite(w.minimum) || w.minimum < 0 || w.minimum > w.maximum ||
        !isfinite(w.maximum) || w.maximum < 1 || w.maximum > ROS2_BENCH_MAX_PWM ||
        !isfinite(w.kv) || w.kv < 0 || w.kv > 1000) return false;
  }
  return true;
}

bool loadableControl(const ControlSettings &c, bool allowRaisedPwm) {
  return validControl(c) && (allowRaisedPwm ||
    (c.wheel[0].maximum <= 90 && c.wheel[1].maximum <= 90));
}

bool configureRos(const char *key, const char *txt) {
  if (!key || !txt || !rosEStop || rosMotionActive) return false;
  float v = 0;
  if (!parseRosFloat(txt, v)) return false;
  ControlSettings next = control;
  int first = 0, last = 1;
  const char *parameter = key;
  if ((key[0] == 'L' || key[0] == 'R') && key[1] == '_') {
    first = last = key[0] == 'L' ? 0 : 1; parameter += 2;
  }
  bool changed = false;
  for (int i = first; i <= last; ++i) {
    auto &w = next.wheel[i];
    if (!strcmp(parameter, "KP")) w.kp = v;
    else if (!strcmp(parameter, "KI")) w.ki = v;
    else if (!strcmp(parameter, "KD")) w.kd = v;
    else if (!strcmp(parameter, "MINPWM")) w.minimum = v;
    else if (!strcmp(parameter, "MAXPWM")) w.maximum = v;
    else if (!strcmp(parameter, "KV")) w.kv = v;
    else continue;
    changed = true;
  }
  if (!strcmp(key, "FILTER_MS")) { next.filterMs = v; changed = true; }
  if (!strcmp(key, "SLEW")) { next.slew = v; changed = true; }
  if (changed) {
    if (!validControl(next) || !prefsOK ||
        prefs.putBytes("pid_v2", &next, sizeof(next)) != sizeof(next)) return false;
    // Old, previously invalid NVS caps must not become active just by upgrading.
    if ((next.wheel[0].maximum > 90 || next.wheel[1].maximum > 90) && !prefs.getBool("pwm210", false) &&
        prefs.putBool("pwm210", true) != sizeof(bool)) return false;
    control = next;
  } else if (!strcmp(key, "CPR") && v == MEAN_WHEEL_CPR) {
    // Acknowledge the STAT summary without changing either wheel calibration.
  } else if (!strcmp(key, "WHEEL_MM") && v == 65) wheelDiameterM = 0.065f;
  else if (!strcmp(key, "TRACK_MM") && v == 250) wheelTrackM = 0.25f;
  else if (!strcmp(key, "MOTOR_SIGN_B") && v == -1) motorBSign = -1;
  else if ((!strcmp(key, "MOTOR_SIGN_A") || !strcmp(key, "ENC_SIGN_L") ||
            !strcmp(key, "ENC_SIGN_R") || !strcmp(key, "PIDSIGN_L") ||
            !strcmp(key, "PIDSIGN_R")) && (v == 1 || v == -1)) {
    const char *nvs = !strcmp(key, "MOTOR_SIGN_A") ? "mas" :
                      !strcmp(key, "ENC_SIGN_L") ? "els" :
                      !strcmp(key, "ENC_SIGN_R") ? "ers" :
                      !strcmp(key, "PIDSIGN_L") ? "p_ls" : "p_rs";
    if (!prefsOK || prefs.putInt(nvs, (int)v) != sizeof(int)) return false;
    if (!strcmp(nvs, "mas")) motorASign = (int)v;
    else if (!strcmp(nvs, "els")) encLSign = (int)v;
    else if (!strcmp(nvs, "ers")) encRSign = (int)v;
    else if (!strcmp(nvs, "p_ls")) pidLeftSign = (int)v;
    else pidRightSign = (int)v;
  } else if (!strcmp(key, "CALIMU") && v == 1) {
    if (!calibrateImu()) return false;
  } else if (!strcmp(key, "IMU") && (v == 0 || v == 1)) imuStreamEnabled = v == 1;
  else if (!strcmp(key, "MOT") && (v == 0 || v == 1)) motStreamEnabled = v == 1;
  else if (!strcmp(key, "SMOOTH_PI") && (v == 0 || v == 1)) {
    if (!prefsOK || prefs.putBool("smooth_pi", v == 1) != sizeof(bool)) return false;
    smoothPiEnabled = v == 1;
    if (!smoothPiEnabled) rosBreakawayHoldPwm = 0;  // needs smooth PI: must not return by itself later
  } else if (!strcmp(key, "RAMP") && v >= ROS2_RAMP_MIN_MPS2 && v <= ROS2_RAMP_MAX_MPS2) {
    rosRampMps2 = v;  // RAM only: every reboot returns to ROS2_RAMP_DEFAULT_MPS2.
  } else if (!strcmp(key, "RAMP_PROP") && (v == 0 || v == 1)) {
    rosRampProportional = v == 1;  // RAM only.
  } else if (!strcmp(key, "BREAKAWAY") && (v == 0 || (smoothPiEnabled && (v == 1 || (v >= 80 && v <= 150))))) {
    // RAM only. 0 = off, 1 = on, 80..150 = on with this hold PWM. Without smooth PI it would do nothing.
    rosBreakawayHoldPwm = v == 1 ? KICK_HOLD_DEFAULT_PWM : v;
  } else if (!strcmp(key, "YAW_SIGN") && (v == 1 || v == -1)) {
    if (!prefsOK || prefs.putInt("yws", (int)v) != sizeof(int)) return false;
    yawSign = (int)v;
  }
  else return false;
  resetRosPid();
  return true;
}

void loadConfiguration() {
  prefsOK = prefs.begin("robot-test",false);
  rosBootId = esp_random();
  // Keep legacy keys intact for rollback; fixed mechanics override stale calibration.
  wheelDiameterM = 0.065f; wheelTrackM = 0.25f;
  ControlSettings legacy;
  auto &w = legacy.wheel[0];
  w.kp = prefs.getFloat("p_kp", 65);
  w.ki = prefs.getFloat("p_ki", 35);
  w.kd = prefs.getFloat("p_kd", 0);
  w.minimum = prefs.getFloat("p_min", 70);
  w.maximum = prefs.getFloat("p_max", 90);
  legacy.wheel[1] = w;
  if (loadableControl(legacy, false)) control = legacy;
  ControlSettings saved;
  if (prefs.getBytesLength("pid_v2") == sizeof(saved) &&
      prefs.getBytes("pid_v2", &saved, sizeof(saved)) == sizeof(saved) &&
      loadableControl(saved, prefs.getBool("pwm210", false))) control = saved;
  pidLeftSign = prefs.getInt("p_ls", 1); pidRightSign = prefs.getInt("p_rs", -1);
  if (pidLeftSign != 1 && pidLeftSign != -1) pidLeftSign = 1;
  if (pidRightSign != 1 && pidRightSign != -1) pidRightSign = -1;
  motorASign = prefs.getInt("mas",1); motorBSign = -1;
  encLSign = prefs.getInt("els",1); encRSign = prefs.getInt("ers",1);
  yawSign = prefs.getInt("yws",1);
  if (motorASign != 1 && motorASign != -1) motorASign = 1;
  if (encLSign != 1 && encLSign != -1) encLSign = 1;
  if (encRSign != 1 && encRSign != -1) encRSign = 1;
  smoothPiEnabled = prefs.getBool("smooth_pi", false);
}
