#include "firmware_state.h"
#include "encoder.h"
#include "imu.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "web_console.h"

#include <MKE_I2C_MotorDriver.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif
#include "index_html.h"

// Optional onboard Wi-Fi control and dashboard.
bool numberArg(const String &s, float &v) {
  if (s.isEmpty() || s.length() > 20) return false;
  char *end = nullptr;
  v = strtof(s.c_str(), &end);
  return end != s.c_str() && *end == '\0' && isfinite(v);
}
void jsonReply(int code, const String &message) {
  JsonDocument j;
  j["ok"] = code == 200;
  j["message"] = message;
  String body;
  serializeJson(j, body);
  web.send(code, "application/json", body);
}
bool allowedCommand() {
  // Non-simple cross-site requests need CORS preflight; no CORS is enabled.
  if (web.header("X-Robot-Control") != "1") { jsonReply(403, "Control header missing"); return false; }
  return true;
}
void handleCommand() {
  if (!allowedCommand()) return;
  String action = web.arg("action"); action.toUpperCase();
  if (ROS2_SERIAL_MODE) {
    if (action == "STOP" || action == "DISARM") {
      rosStop(true); disarm("Web safety stop");
      jsonReply(200, "ROS2 E-stop latched; clear from ROS2 after inspection");
      return;
    }
    jsonReply(409, "ROS2 owns motor control; Web is read-only except STOP/DISARM");
    return;
  }
  if (action == "STOP") { endMotion("STOP pressed"); jsonReply(200, "Stopped"); return; }
  if (action == "DISARM") { disarm("DISARMED"); jsonReply(200, "Motors disarmed"); return; }
  if (action == "ARM") {
    if (motion.mode != Mode::IDLE) { jsonReply(409, "STOP before ARM"); return; }
    if (!mkeOK) { jsonReply(503, "MKE-M18 not found at 0x40"); return; }
    if (web.arg("confirm") != "YES") { jsonReply(400, "Safety confirmation required"); return; }
    const float vin = motor.getVin() / 1000.0f;
    rosVin = vin; mkeLastError = motor.lastError();
    if (mkeLastError) { rosFaultStop("MKE_I2C_ERROR"); return; }
    if (!isfinite(vin) || vin < 8.0f || vin > 12.9f) {
      jsonReply(503, "MKE Vin outside 8..12.9V: inspect power"); return;
    }
    armed = true; armSince = millis(); lastEvent = "ARMED";
    jsonReply(200, "ARMED: test with wheels lifted"); return;
  }
  if (motion.mode != Mode::IDLE) { jsonReply(409, "Busy: STOP first"); return; }
  if (action == "ZERO") { zeroPose(); jsonReply(200, "Encoder and pose reset"); return; }
  if (action == "CALIMU") {
    stopMotors();
    bool ok = calibrateImu();
    jsonReply(ok ? 200 : 503, ok ? "MPU calibrated" : "MPU calibration failed: keep still"); return;
  }
  if (action == "FLIP_A" || action == "FLIP_B" || action == "FLIP_EL" ||
      action == "FLIP_ER" || action == "FLIP_YAW") {
    if (action == "FLIP_A") { motorASign = -motorASign; prefs.putInt("mas", motorASign); }
    if (action == "FLIP_B") { jsonReply(409, "Motor B sign fixed at -1"); return; }
    if (action == "FLIP_EL") { encLSign = -encLSign; prefs.putInt("els", encLSign); }
    if (action == "FLIP_ER") { encRSign = -encRSign; prefs.putInt("ers", encRSign); }
    if (action == "FLIP_YAW") { yawSign = -yawSign; prefs.putInt("yws", yawSign); }
    zeroPose();
    jsonReply(200, "Sign inverted; encoder and pose reset"); return;
  }
  float value = 0;
  if (!numberArg(web.arg("value"), value)) { jsonReply(400, "Invalid numeric value"); return; }
  if (action == "CPR") { jsonReply(409, "Per-wheel CPR is fixed in firmware"); return; }
  if (action == "WHEEL" || action == "TRACK") {
    if (action == "WHEEL" && value >= 20 && value <= 250) {
      wheelDiameterM = value / 1000.0f; prefs.putFloat("dia", wheelDiameterM);
    } else if (action == "TRACK" && value >= 50 && value <= 600) {
      wheelTrackM = value / 1000.0f; prefs.putFloat("track", wheelTrackM);
    } else { jsonReply(422, "Calibration value out of range"); return; }
    zeroPose(); jsonReply(200, "Calibration saved to ESP32 flash"); return;
  }
  if (!armed || (uint32_t)(millis()-armSince) > ARM_LIMIT_MS) {
    disarm("DISARMED: arm expired"); jsonReply(409, "Press ARM before motor commands"); return;
  }
  if (!mkeOK) { jsonReply(503, "MKE-M18 not detected"); return; }
  if (action == "FWD" || action == "BACK" || action == "LEFT" || action == "RIGHT" ||
      action == "A_FWD" || action == "A_BACK" || action == "B_FWD" || action == "B_BACK") {
    const int ms = (int)value;
    if (value != ms || ms < 100 || ms > (int)MAX_PULSE_MS) {
      jsonReply(422, "Duration must be 100..600 ms"); return;
    }
    float pwmFloat = 0;
    if (!numberArg(web.arg("pwm"), pwmFloat) || pwmFloat < 50 || pwmFloat > 120 ||
        floorf(pwmFloat) != pwmFloat) {
      jsonReply(422, "PWM must be integer 50..120"); return;
    }
    const int pwm = (int)pwmFloat;
    int a = 0, b = 0;
    if (action == "FWD") { a = pwm; b = pwm; }
    if (action == "BACK") { a = -pwm; b = -pwm; }
    if (action == "LEFT") { a = -pwm; b = pwm; }
    if (action == "RIGHT") { a = pwm; b = -pwm; }
    if (action == "A_FWD") a = pwm;
    if (action == "A_BACK") a = -pwm;
    if (action == "B_FWD") b = pwm;
    if (action == "B_BACK") b = -pwm;
    if (!ROS2_SERIAL_MODE) Serial.printf("[MOTOR] %s: A=%d B=%d ms=%d\n", action.c_str(), a, b, ms);
    startMotion(Mode::PULSE, action, a, b, 0, ms);
    jsonReply(200, "Command accepted: " + action); return;
  }
  if (action == "DRIVE") {
    if (!imuHealthy()) { jsonReply(422, "MPU not ready"); return; }
    if (fabsf(value) < 2 || fabsf(value) > 100) { jsonReply(422, "DRIVE 2..100 cm"); return; }
    startMotion(Mode::DRIVE, action, 0, 0, value / 100.0f, 0);
    jsonReply(200, "DRIVE accepted"); return;
  }
  if (action == "TURN") {
    if (!imuHealthy()) { jsonReply(422, "MPU not ready"); return; }
    if (fabsf(value) < 5 || fabsf(value) > 180) { jsonReply(422, "TURN 5..180 degrees"); return; }
    startMotion(Mode::TURN, action, 0, 0, value * PI_F / 180.0f, 0);
    jsonReply(200, "TURN accepted"); return;
  }
  jsonReply(400, "Unknown action");
}
void handleStatus() {
  int32_t l, r; counts(l, r);
  JsonDocument j;
  j["wifi_ip"] = WiFi.localIP().toString();
  j["rssi"] = WiFi.RSSI();
  j["armed"] = armed;
  j["control_owner"] = ROS2_SERIAL_MODE ? "ros2_serial" : "wifi_web";
  j["ros_estop"] = ROS2_SERIAL_MODE ? rosEStop : false;
  j["ros_motion_active"] = ROS2_SERIAL_MODE ? rosMotionActive : false;
  j["ros_motor_output_enabled"] = ROS2_SERIAL_MODE && ROS2_ENABLE_BENCH_MOTION;
  j["ros_left_target_mps"] = ROS2_SERIAL_MODE ? rosLeftMps : 0.0f;
  j["ros_right_target_mps"] = ROS2_SERIAL_MODE ? rosRightMps : 0.0f;
  j["mke_ok"] = mkeOK;
  j["mpu_ok"] = imuHealthy();
  j["enc_left"] = l; j["enc_right"] = r;
  j["x_m"] = xM; j["y_m"] = yM;
  j["yaw_deg"] = yawRad*180.0f/PI_F;
  j["gyro_z"] = gyroZ;
  j["accel_x"] = accelX; j["accel_y"] = accelY; j["accel_z"] = accelZ;
  j["imu_temp"] = tempC; j["imu_errors"] = imuErrors;
  j["mode"] = modeName(); j["event"] = lastEvent;
  j["cpr"] = MEAN_WHEEL_CPR; j["cpr_left"] = WHEEL_CPR[0]; j["cpr_right"] = WHEEL_CPR[1];
  j["wheel_mm"] = wheelDiameterM*1000;
  j["track_mm"] = wheelTrackM*1000;
  j["mas"] = motorASign; j["mbs"] = motorBSign;
  j["els"] = encLSign; j["ers"] = encRSign; j["ys"] = yawSign;
  if (mkeOK) {
    float vin = motor.getVin()/1000.0f;
    if (isfinite(vin) && vin >= 0 && vin <= 20) j["voltage_v"] = vin;
    else j["voltage_v"] = nullptr;
  } else j["voltage_v"] = nullptr;
  String response;
  serializeJson(j,response);
  web.sendHeader("Cache-Control", "no-store");
  web.send(200,"application/json",response);
}
void initWeb() {
  const char* headers[] = {"X-Robot-Control"};
  web.collectHeaders(headers,1);
  web.on("/",HTTP_GET,[](){ web.send_P(200,"text/html; charset=utf-8",WEB_HTML); });
  web.on("/api/status",HTTP_GET,handleStatus);
  web.on("/api/command",HTTP_POST,handleCommand);
  web.on("/api/heartbeat",HTTP_POST,[](){
    if (!allowedCommand()) return;
    lastHeartbeat = millis();
    jsonReply(200,"OK");
  });
  web.onNotFound([](){web.send(404,"text/plain","Not found");});
  web.begin();
}
void connectWifi() {
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  if (!ROS2_SERIAL_MODE) Serial.print("Connecting to Wi-Fi");
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (uint32_t)(millis()-start) < 12000) {
    delay(250); if (!ROS2_SERIAL_MODE) Serial.print(".");
  }
  if (!ROS2_SERIAL_MODE) {
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) Serial.println("WEB URL: http://" + WiFi.localIP().toString());
    else Serial.println("No Wi-Fi. Check 2.4 GHz SSID/password; retry automatically.");
  }
}
void serviceWeb() {
  static bool wifiWasConnected = (WiFi.status() == WL_CONNECTED);
  const bool wifiConnected = WiFi.status() == WL_CONNECTED;
  if (wifiConnected && !wifiWasConnected) {
    Serial.println("WEB URL: http://" + WiFi.localIP().toString());
  }
  wifiWasConnected = wifiConnected;
  web.handleClient();
  updateOdom();
  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (armed || motion.mode != Mode::IDLE) disarm("STOP: Wi-Fi disconnected");
    if ((uint32_t)(now-lastWifiRetry)>5000) {
      lastWifiRetry=now; WiFi.reconnect();
    }
  }
  if (armed && (uint32_t)(now-armSince)>ARM_LIMIT_MS) disarm("DISARMED: 2 minute safety lease ended");
  if ((uint32_t)(now-lastCtrl)>=CTRL_MS) { lastCtrl=now; controller(); }
  if (Serial.available()) {
    String s=Serial.readStringUntil('\n'); s.trim(); s.toUpperCase();
    if (s=="STOP") endMotion("Serial STOP");
    if (s=="DISARM") disarm("Serial DISARM");
    if (s=="STATUS") Serial.printf("IP=%s MKE=%d MPU=%d armed=%d ENC CPR=%.1f Event=%s\n",
      WiFi.localIP().toString().c_str(),mkeOK,imuHealthy(),armed,MEAN_WHEEL_CPR,lastEvent.c_str());
  }
  delay(2);
}
