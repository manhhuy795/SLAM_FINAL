#include "ota_service.h"

#include "encoder.h"
#include "firmware_state.h"
#include "safety.h"

#include <ArduinoOTA.h>
#include <WiFi.h>
#include <esp_ota_ops.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
constexpr char WIFI_SSID[]="";
constexpr char WIFI_PASSWORD[]="";
#endif
#ifndef OTA_WIFI_FALLBACK_SSID
#define OTA_WIFI_FALLBACK_SSID ""
#define OTA_WIFI_FALLBACK_PASSWORD ""
#endif
#ifndef OTA_PASSWORD_SHA256
#define OTA_PASSWORD_SHA256 ""
#endif

namespace {
enum class OtaPhase { NORMAL, CHECKING, PRIMARY, FALLBACK, READY, ENCODER_MOVING, OFFLINE, ERROR };
OtaPhase otaPhase=OtaPhase::NORMAL;
constexpr char otaHostname[]="slam-kltn-n16r8";
constexpr uint32_t OTA_WIFI_WAIT_MS=12000;
uint32_t phaseStarted;
bool otaFailed;
EncoderSnapshot stoppedEncoder[2];

void otaOffline(OtaPhase failure) {
  if (otaPhase==OtaPhase::READY) ArduinoOTA.end();
  WiFi.mode(WIFI_OFF);
  otaPhase=failure;
  Serial.printf("[OTA] %s; ESTOP latched, reboot required\n",otaStatus());
}

bool otaEncoderMoved() {
  for (int side=0;side<2;++side) {
    EncoderSnapshot current;
    encoderDiagnostics(side,current);
    const auto &baseline=stoppedEncoder[side];
    if (current.ticks!=baseline.ticks || current.ab!=baseline.ab ||
        current.edges.irq[0]!=baseline.edges.irq[0] || current.edges.irq[1]!=baseline.edges.irq[1]) return true;
  }
  return false;
}

bool otaStopConfirmed() {
  return rosEStop && stopSent && !stopError && !mkeChannelError[0] && !mkeChannelError[1];
}

void otaConnect(bool fallback) {
  phaseStarted=millis();
  otaPhase=fallback?OtaPhase::FALLBACK:OtaPhase::PRIMARY;
  WiFi.begin(fallback?OTA_WIFI_FALLBACK_SSID:WIFI_SSID,fallback?OTA_WIFI_FALLBACK_PASSWORD:WIFI_PASSWORD);
}
}

bool otaLocked() { return otaPhase!=OtaPhase::NORMAL; }

const char *otaStatus() {
  switch (otaPhase) {
    case OtaPhase::NORMAL: return "NORMAL_ROS2";
    case OtaPhase::CHECKING: return "CHECKING_STOP";
    case OtaPhase::PRIMARY: return "CONNECTING_PRIMARY";
    case OtaPhase::FALLBACK: return "CONNECTING_FALLBACK";
    case OtaPhase::READY: return "READY";
    case OtaPhase::ENCODER_MOVING: return "ENCODER_MOVING";
    case OtaPhase::OFFLINE: return "WIFI_OFFLINE";
    case OtaPhase::ERROR: return "OTA_ERROR";
  }
  return "OTA_ERROR";
}

const char *enterOtaMaintenance() {
  if (!ROS2_SERIAL_MODE) return "OTA_ROS2_ONLY";
  if (otaLocked()) return "OTA_LOCKED";
  if (rosMotionActive || armed || motion.mode!=Mode::IDLE || usbBenchOwner || bench.active ||
      floorProbe.owns() || ground.owns() || calVel.armed() || ramPi.enabled || pTrialOverride ||
      pTrialSide!=-1 || encCapture.active || faultAck.active) return "OTA_MOTION_OWNER";
  if (!rosEStop) return "OTA_ESTOP_REQUIRED";
  if (rosLeftMps!=0 || rosRightMps!=0 || pidOutput[0] || pidOutput[1] ||
      wheels[0].output!=0 || wheels[1].output!=0 || mkeLastPwm[0] || mkeLastPwm[1]) return "OTA_OUTPUT_NOT_ZERO";
  if (strlen(OTA_PASSWORD_SHA256)!=64 || strspn(OTA_PASSWORD_SHA256,"0123456789abcdef")!=64 ||
      (!WIFI_SSID[0] && !OTA_WIFI_FALLBACK_SSID[0])) return "OTA_NOT_CONFIGURED";
  if (!esp_ota_get_next_update_partition(nullptr) ||
      !esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_OTA,nullptr)) return "OTA_PARTITION";

  for (int side=0;side<2;++side) encoderDiagnostics(side,stoppedEncoder[side]);
  rosStop(true);
  if (!otaStopConfirmed()) return "OTA_STOP_UNCONFIRMED";
  // Parser and control run on the same loop. Lock before returning to either UART poll.
  otaPhase=OtaPhase::CHECKING;
  phaseStarted=millis();
  return nullptr;
}

void serviceOtaMaintenance() {
  if (otaPhase==OtaPhase::NORMAL || otaPhase==OtaPhase::ENCODER_MOVING ||
      otaPhase==OtaPhase::OFFLINE || otaPhase==OtaPhase::ERROR) return;
  if (!otaStopConfirmed()) { otaOffline(OtaPhase::ERROR); return; }
  if (otaPhase==OtaPhase::CHECKING) {
    if (otaEncoderMoved()) { otaPhase=OtaPhase::ENCODER_MOVING; return; }
    if (millis()-phaseStarted<FAULT_ACK_QUIET_MS) return;
    WiFi.persistent(false);
    WiFi.setHostname(otaHostname);
    if (!WiFi.mode(WIFI_STA)) { otaOffline(OtaPhase::OFFLINE); return; }
    WiFi.setAutoReconnect(false);
    otaConnect(!WIFI_SSID[0]);
    return;
  }
  if (otaPhase==OtaPhase::PRIMARY || otaPhase==OtaPhase::FALLBACK) {
    if (otaEncoderMoved()) { otaOffline(OtaPhase::ENCODER_MOVING); return; }
    if (WiFi.status()==WL_CONNECTED) {
      ArduinoOTA.setHostname(otaHostname);
      ArduinoOTA.setPasswordHash(OTA_PASSWORD_SHA256);
      ArduinoOTA.setRebootOnSuccess(true);
      ArduinoOTA.onStart([] {
        if (ArduinoOTA.getCommand()!=U_FLASH) { Update.abort(); otaFailed=true; }
      });
      ArduinoOTA.onError([](ota_error_t) { otaFailed=true; });
      ArduinoOTA.begin();
      otaPhase=OtaPhase::READY;
      Serial.printf("[OTA] %s at %s; ESTOP latched\n",otaHostname,WiFi.localIP().toString().c_str());
    } else if (millis()-phaseStarted>=OTA_WIFI_WAIT_MS) {
      if (otaPhase==OtaPhase::FALLBACK || !OTA_WIFI_FALLBACK_SSID[0]) { otaOffline(OtaPhase::OFFLINE); return; }
      WiFi.disconnect();
      otaConnect(true);
    }
    return;
  }
  if (WiFi.status()!=WL_CONNECTED) { otaOffline(OtaPhase::OFFLINE); return; }
  if (otaEncoderMoved()) { otaOffline(OtaPhase::ENCODER_MOVING); return; }
  ArduinoOTA.handle();
  if (otaFailed) otaOffline(OtaPhase::ERROR);
}
