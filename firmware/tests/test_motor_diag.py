"""Host-only tests: actual firmware functions/library, simulated USB/I2C/clock."""
import contextlib
import csv
import importlib.util
import io
from pathlib import Path
import re
import subprocess
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "motor-diag-tests"
ENCODER_FUNCTIONS = ("encoderAB", "encoderEdge", "encoderL6", "encoderL7", "encoderR4", "encoderR5",
                     "encoderActivity", "encoderDiagnostics", "recordEncoderCapture", "encoderCaptureStopped",
                     "encoderCaptureSnapshot", "finishEncoderCapture", "serviceEncoderCapture")


def firmware_globals():
    directory = ROOT / "src"
    header = (directory / "firmware_state.h").read_text(encoding="utf-8")
    types = header[header.index("constexpr int PIN_SDA"):header.index("extern WebServer web")]
    definitions = (directory / "firmware_state.cpp").read_text(encoding="utf-8")
    state = definitions[definitions.index("bool loadedStartUsed"):definitions.index("WebServer web")]
    return types + state


def encoder_globals(source):
    header = (ROOT / "src/encoder.h").read_text(encoding="utf-8")
    types = header[header.index("constexpr uint32_t ENC_CAPTURE_CAPACITY"):header.index("extern EncoderCapture")]
    return types + source[source.index("portMUX_TYPE encMux"):source.index("uint8_t IRAM_ATTR encoderAB")]


def firmware_functions():
    directory = ROOT / "src"
    modules = ("encoder", "motor_bus", "diagnostics", "safety", "uart",
               "configuration", "control", "floor_probe")
    source = "\n".join((directory / f"{name}.cpp").read_text(encoding="utf-8") for name in modules)
    # The host compiles selected real definitions in one TU. Restore the defaults
    # declared by firmware headers before compiling the selected definitions.
    for module in ("motor_bus", "diagnostics"):
        header = (directory / f"{module}.h").read_text(encoding="utf-8")
        for signature in re.findall(r"^[^#;\n]+\([^);]*=[^);]*\);", header, re.M):
            declaration = signature[:-1]
            without_defaults = re.sub(r'\s*=\s*(?:nullptr|"[^"]*"|0)(?=[,)])', "", declaration)
            source = source.replace(without_defaults + " {", declaration + " {")
    return source


def production_function(source, name):
    match = re.search(r"^(?:const )?\w+ (?:IRAM_ATTR )?\*?" + name + r"\([^)]*\) \{", source, re.MULTILINE)
    if not match:
        raise AssertionError(name)
    end = source.index("{", match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


WIRE = r"""
#pragma once
#include <cstdint>
#include <map>
#include <vector>
extern bool rosEStop;
extern uint32_t hostMs;
extern int32_t rawL;
struct TwoWire {
  std::vector<std::vector<uint8_t>> packets;
  std::vector<uint32_t> packetStartedMs;
  std::vector<uint8_t> current;
  std::map<int, uint8_t> errors;
  uint32_t vin = 12000;
  int rxLength = 4, offset = 0;
  uint8_t probeError = 0;
  uint32_t transactionMs = 0;
  std::map<int, uint32_t> commandLatency;
  std::map<int, int32_t> commandLeftTicks;
  uint16_t timeoutMs=25;
  void setTimeOut(uint16_t value) { timeoutMs=value; }
  bool estopOnLastVin = false;
  void beginTransmission(uint8_t addr) { current = {addr}; }
  void write(uint8_t value) { current.push_back(value); }
  uint8_t endTransmission() {
    packetStartedMs.push_back(hostMs);
    const auto latency=current.size()>2?commandLatency.find(current[2]):commandLatency.end();
    hostMs += latency==commandLatency.end()?transactionMs:latency->second;
    const auto ticks=current.size()>2?commandLeftTicks.find(current[2]):commandLeftTicks.end();
    if (ticks!=commandLeftTicks.end()) rawL+=ticks->second;
    packets.push_back(current);
    if (current.size() == 1) return probeError;
    if (current.at(2) == 112) estopOnLastVin = rosEStop;
    return errors[current.at(2)];
  }
  int requestFrom(uint8_t, uint8_t) { offset = 0; return rxLength; }
  int available() { return rxLength - offset; }
  int read() { return (vin >> (8 * (3 - offset++))) & 255; }
};
extern TwoWire Wire;
"""

OTA_HARDWARE = r"""
constexpr char WIFI_SSID[]="primary";
constexpr char WIFI_PASSWORD[]="dummy";
#define OTA_WIFI_FALLBACK_SSID "fallback"
#define OTA_WIFI_FALLBACK_PASSWORD "dummy"
const char *testOtaHash;
#define OTA_PASSWORD_SHA256 testOtaHash
bool testOtaPartitions;
constexpr int ESP_PARTITION_TYPE_DATA=1, ESP_PARTITION_SUBTYPE_DATA_OTA=0;
const bool *esp_ota_get_next_update_partition(const void *) {
  return testOtaPartitions?&testOtaPartitions:nullptr;
}
const bool *esp_partition_find_first(int,int,const char *) {
  return esp_ota_get_next_update_partition(nullptr);
}
constexpr int WIFI_OFF=0, WIFI_STA=1, WL_CONNECTED=3, U_FLASH=0;
struct WifiMock {
  int radio=0, link=0;
  std::vector<std::string> attempts;
  void persistent(bool enabled) { assert(!enabled); }
  void setHostname(const char *) {}
  bool mode(int value) { radio=value; return true; }
  void setAutoReconnect(bool enabled) { assert(!enabled); }
  void begin(const char *ssid,const char *) { assert(radio==WIFI_STA); attempts.push_back(ssid); }
  void disconnect() { link=0; }
  int status() { return link; }
  WifiMock &localIP() { return *this; }
  std::string toString() { return "192.0.2.1"; }
} WiFi;
using ota_error_t=int;
struct OtaMock {
  bool server=false, injectError=false;
  int kind=U_FLASH, handled=0;
  std::function<void()> start;
  std::function<void(ota_error_t)> error;
  void end() { server=false; }
  void begin() { server=true; }
  void setHostname(const char *) {}
  void setPasswordHash(const char *value) { assert(strlen(value)==64); }
  void setRebootOnSuccess(bool enabled) { assert(enabled); }
  void onStart(std::function<void()> fn) { start=fn; }
  void onError(std::function<void(ota_error_t)> fn) { error=fn; }
  int getCommand() { return kind; }
  void handle() { assert(server); ++handled; if (injectError) error(1); }
} ArduinoOTA;
struct UpdateMock { bool aborted=false; void abort() { aborted=true; } } Update;
"""

OTA_RESET = r"""
void resetOtaFixture() {
  otaPhase=OtaPhase::NORMAL;otaFailed=false;
  testOtaHash="0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
  testOtaPartitions=true;
  WiFi=WifiMock{};ArduinoOTA=OtaMock{};Update=UpdateMock{};
}
"""


def with_ota(harness):
    directory = ROOT / "src"
    header = (directory / "ota_service.h").read_text(encoding="utf-8").replace("#pragma once", "")
    source = (directory / "ota_service.cpp").read_text(encoding="utf-8")
    return harness.replace('#include "ota_service.h"', header).replace(
        "@OTA@", OTA_HARDWARE+source[source.index("namespace {"):]+OTA_RESET)


HARNESS = r"""
#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include "wheel_control.h"
#include "MKE_I2C_MotorDriver.h"
#include "ota_service.h"
using std::isfinite;
#ifdef _WIN32
char *strtok_r(char *text, const char *delimiters, char **state) {
  char *p = text ? text : *state; p += strspn(p, delimiters);
  if (!*p) return nullptr;
  char *end = p + strcspn(p, delimiters); *state = *end ? end + 1 : end;
  if (*end) *end = 0;
  return p;
}
#endif
template<class T> T constrain(T v, T lo, T hi) { return std::max(lo, std::min(v, hi)); }
uint32_t hostMs = 1000;
uint32_t millis() { return hostMs; }
uint32_t micros() { return hostMs*1000; }
struct SerialMock {
  std::string input, output;
  int availableForWrite() { return 3; }
  size_t write(const uint8_t *data,size_t n) { output.append((const char*)data,n); return n; }
  int available() { return (int)input.size(); }
  int read() { int ch = (uint8_t)input.at(0); input.erase(0,1); return ch; }
  void println(const char *) {}
  template<class... T> void printf(const char *, T...) {}
} Serial, Serial1;
TwoWire Wire;
MKE_I2C_MotorDriver motor;
bool mkeOK = true, imuOK = true;
bool armed = false;
enum class Mode : uint8_t { IDLE, PULSE, DRIVE, TURN };
struct { Mode mode = Mode::IDLE; } motion;
int motorASign = 1, motorBSign = -1, encLSign = 1, encRSign = 1, yawSign = 1;
float wheelDiameterM = .065f, wheelTrackM = .25f;
float xM=0, yM=0, yawRad=0, unwrappedYaw=0, biasZ=0;
float accelX=0, accelY=0, accelZ=0, gyroZ=0, tempC=0;
uint32_t lastOdom=0, lastImuOK=0, imuErrors=0;
int32_t prevL=0, prevR=0;
struct ImuRaw { float ax, ay, az, gx, gy, gz, temperature; };
bool readImu(ImuRaw &) {return false;}
int32_t rawL = 0, rawR = 0;
void counts(int32_t &l, int32_t &r) { l = rawL; r = rawR; }
bool configureRos(const char *, const char *);
struct PreferencesMock {
  bool fail=false;
  bool failBool=false, raised=false;
  size_t writes=0;
  size_t putBytes(const char *, const void *, size_t size) { ++writes; return fail?0:size; }
  size_t otherWrites=0;
  size_t putInt(const char *, int) { ++otherWrites;return fail?0:sizeof(int); }
  size_t putBool(const char *, bool value) { ++otherWrites;if(failBool)return 0;raised=value;return sizeof(bool); }
  bool getBool(const char *, bool) { return raised; }
} prefs;
bool calibrateImu() { return true; }
#define IRAM_ATTR
#define DRAM_ATTR
using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
bool hostEncoderLocked=false;
#define portENTER_CRITICAL_ISR(mux) do { (void)(mux);assert(!hostEncoderLocked);hostEncoderLocked=true; } while (0)
#define portEXIT_CRITICAL_ISR(mux) do { (void)(mux);assert(hostEncoderLocked);hostEncoderLocked=false; } while (0)
#define portENTER_CRITICAL(mux) portENTER_CRITICAL_ISR(mux)
#define portEXIT_CRITICAL(mux) portEXIT_CRITICAL_ISR(mux)
uint8_t hostRightAB=0, hostLeftAB=0;
unsigned hostEncoderReads=0;
uint32_t hostEncoderInputs() {
  assert(hostEncoderLocked);++hostEncoderReads;
  return ((hostRightAB&2u)<<3)|((hostRightAB&1u)<<5)|((hostLeftAB&2u)<<5)|((hostLeftAB&1u)<<7);
}
#define REG_READ(reg) hostEncoderInputs()
int hostPcntError[2]{}, hostPcntTicks[2]{};
int getEncoderPcnt(bool right,int &ticks) {ticks=hostPcntTicks[right];return hostPcntError[right];}
int hostCaptureStarts=0, hostCaptureStops=0, hostCaptureError=0;
int startEncoderCaptureHardware(bool,uint32_t &hz) {++hostCaptureStarts;hz=80000000;return hostCaptureError;}
int stopEncoderCaptureHardware(bool) {++hostCaptureStops;return hostCaptureError;}
@GLOBALS@
@ENCODER_GLOBALS@
EncoderEdgeMode hostEdgeMode=EncoderEdgeMode::OFF;
int hostEdges[2]{},hostEdgeReadError[2]{},hostEdgeStarts=0,hostEdgeStops=0;
int startEncoderEdgeCounters(EncoderEdgeMode mode) {++hostEdgeStarts;hostEdgeMode=mode;return hostCaptureError;}
int stopEncoderEdgeCounters() {++hostEdgeStops;return hostCaptureError;}
int getEncoderEdgeCount(unsigned pin,int &count) {count=hostEdges[pin];return hostEdgeReadError[pin];}
void resetEncoderStats(bool right) {
  auto &s=encoderEdges[right];
  s.irq[0]=s.irq[1]=s.valid=s.invalid=s.same=0;
  for (auto &edge:s.transition) edge=0;
}
void pollRosSerial();
void rosFaultStop(const char *why);
@FUNCTIONS@
@OTA@

bool command(const std::string &line, CommandPort source = CommandPort::UsbConsole) {
  char data[96]; snprintf(data, sizeof(data), "%s", line.c_str());
  usbReplyQueued = rosReplyQueued = false;
  return handleRosLine(data, source);
}
int commands(int mode) {
  int n = 0; for (const auto &p : Wire.packets) if (p.size() > 2 && p.at(2) == mode) ++n;
  return n;
}
void fresh() {
  resetOtaFixture();
  ++rosBootId;loadedStartUsed=false; // Simulate a fresh application boot.
  startTrace=StartTrace{};
  encCapture=EncoderCapture{};
  ground=GroundTest{};
  floorProbe=FloorProbe{};
  velTraceRun=velTraceTotal=0;
  ramPi=RamPiTrial{};
  calVel=CalVelRun{};
  faultAck=FaultAckState{};armed=false;motion.mode=Mode::IDLE;
  stopSent=false;stopError=0;mkeChannelError[0]=mkeChannelError[1]=0;
  mkeLastPwm[0]=mkeLastPwm[1]=0;
  pTrialOverride=false;pTrialSide=-1;
  control = ControlSettings{};
  prefsOK=true;prefs.fail=prefs.failBool=prefs.raised=false;
  piBacklog=ReplyBacklog{}; usbBacklog=ReplyBacklog{};
  rosReplyQueued=usbReplyQueued=false;
  bench = BenchState{}; Wire = TwoWire{}; motor.begin(0x40, Wire);
  wheels[0] = WheelControl{}; wheels[1] = WheelControl{};
  rosEStop = true; rosMotionActive = usbBenchOwner = false;
  mkeOK = true; mkeLastError = 0; rosVin = 0; rawL = rawR = 0; hostMs = 1000;
  rosLineUsed = 0; rosDiscardLine = false; Serial1.input.clear();
  rosLineStartedMs = rosLineLastByteMs = hostMs;
  lastPiMotorRequestMs = 0; strcpy(rosFault, "STARTUP_ESTOP");
  motorASign=1;motorBSign=-1;encLSign=encRSign=1;pidLeftSign=1;pidRightSign=-1;
}
void take() { assert(command("USB,1,TAKE")); assert(usbBenchOwner); }
void start(const char *direction = "CW", int pwm = 70, int duration = 800) {
  take();
  assert(command(std::string("MOTOR_DIAG,2,B,") + direction + "," +
                 std::to_string(pwm) + "," + std::to_string(duration)));
  assert(bench.active && bench.directB && !rosEStop && !rosMotionActive);
  assert(Wire.estopOnLastVin); // E-stop may clear only after a successful VIN preflight.
}
void assertStopped(const char *state, const char *fault) {
  assert(!bench.active && rosEStop && bench.stopConfirmed);
  assert(!strcmp(bench.state, state) && !strcmp(rosFault, fault));
  assert(commands(106) == 0 && commands(107) == 0);
}
int main() {
  // Release defaults fail closed before any movement or STOP/I2C side effects.
  fresh();
  assert(command("GET,1,GROUND_SAFETY",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"GROUND_SAFETY,1,1,BLOCKED_SAFETY,BLOCKED_SAFETY\n"));
  for (const char *request : {"GROUND_TEST,2,START,CLEAR,FLOOR,CUTOFF,TARGET,50,BREAKAWAY,50,REVIEWED",
                             "GROUND_TEST,2,START,CLEAR,FIXTURE,CUTOFF,LOADED,L,50,35,OPERATOR_CONFIRMED"}) {
    assert(!command(request,CommandPort::PiUart) && strstr(rosPendingReply,"BLOCKED_SAFETY"));
    assert(!ground.owns() && rosEStop && Wire.packets.empty());
  }
  // Exercise the remaining state machine in simulation only.
  FLOOR_TRIAL_APPROVED=true;
  // Loaded fixture characterization is opt-in, uses one wheel, and never retries.
  fresh();
  for (const char *bad : {"GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,LOADED,L,50,35,OPERATOR_CONFIRMED",
      "GROUND_TEST,1,START,CLEAR,FIXTURE,CUTOFF", "GROUND_TEST,1,START,CLEAR,FIXTURE,CUTOFF,LOADED,L,50,35",
      "GROUND_TEST,1,START,CLEAR,FIXTURE,LOADED,L,50,35,OPERATOR_CONFIRMED",
      "GROUND_TEST,1,START,CLEAR,FIXTURE,CUTOFF,LOADED,R,36,37,OPERATOR_CONFIRMED"}) {
    assert(!command(bad,CommandPort::PiUart) && rosEStop && !ground.owns());
  }
  assert(!commands(106) && !commands(109));
  // Replay the RIGHT START70 trace through the real BREAKAWAY and STOP paths.
  for (int scenario : {0,1,2}) {
    fresh();
    const bool floor=scenario==2;
    const char *request=floor?"GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,BREAKAWAY,50,REVIEWED":
        "GROUND_TEST,1,START,CLEAR,FIXTURE,CUTOFF,LOADED,R,70,0,OPERATOR_CONFIRMED";
    if (floor) assert(command(request,CommandPort::PiUart));
    else beginGroundTrial(1,70,1,0); // Maintain coverage of the dormant RIGHT service path.
    hostMs+=250;runRosMotorAndWatchdog();
    assert(ground.breaking() && mkeLastPwm[1]==(floor?-50:-70));
    hostMs+=25;rawR-=3;if (floor) rawL+=3;
    runRosMotorAndWatchdog();
    assert(ground.breaking() && ground.pulseSamples[1]==1);
    assert(groundTrace[ground.count-1].ticks[1]==3);
    const int delta=scenario==1?10:8;
    const auto stopA=commands(111), stopB=commands(110);
    hostMs+=26;rawR-=delta;if (floor) rawL+=delta;
    runRosMotorAndWatchdog();
    const auto &row=groundTrace[ground.count-1];
    assert(row.ticks[1]==3+delta && fabsf(row.raw[1]-(delta==8?.06706f:.08382f))<.00001f);
    assert(rosEStop && ground.stopSent && ground.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(commands(111)==stopA+1 && commands(110)==stopB+1);
    assert(commands(109)==1 && commands(106)==floor);
    if (scenario==0) {
      assert(row.handoff && row.loadedCovered && ground.phase==GroundPhase::VERIFY_STOP);
      assert(!strcmp(ground.fault,"NONE"));
      for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
      assert(ground.phase==GroundPhase::DONE);
    } else {
      assert(!row.handoff && ground.phase==GroundPhase::FAULT);
      assert(!strcmp(ground.fault,floor?"GROUND_COAST":"GROUND_OVERSPEED"));
      assert(!command(request,CommandPort::PiUart) && commands(109)==1);
    }
  }
  for (int side : {0,1}) for (int scenario=0;scenario<15;++scenario) {
    fresh();const auto saved=control;const auto writes=prefs.writes;
    const int drive=side?109:106, otherDrive=side?106:109, otherStop=side?110:111;
    const int startPwm=side?60:50, holdPwm=scenario==0?0:side?40:35;
    const std::string start=std::string("GROUND_TEST,1,START,CLEAR,FIXTURE,CUTOFF,LOADED,")
      +(side?"R,":"L,")+std::to_string(startPwm)+","+std::to_string(holdPwm)+",OPERATOR_CONFIRMED";
    beginGroundTrial(1,startPwm,side,holdPwm); // Internal service replay, no UART authorization.
    assert(ground.phase==GroundPhase::READY && rosEStop && !commands(drive));
    assert(command("GET,1,LOADED",CommandPort::PiUart) && strstr(rosPendingReply,",META,1,READY,"));
    if (scenario==3) Wire.errors[otherStop]=4;
    if (scenario==12) Wire.errors[drive]=4;
    unsigned seq=2;
    const auto sample=[&](uint32_t dt,int ticks,int otherTicks=0) {
      hostMs+=dt;
      rawL+=side?otherTicks:ticks;rawR-=side?ticks:otherTicks;
      assert(command("GROUND_TEST,"+std::to_string(seq++)+",HB,1",CommandPort::PiUart));
      runRosMotorAndWatchdog();
      assert(!commands(otherDrive));
    };
    sample(250,0);
    if (scenario==3 || scenario==12) {
      assert(commands(drive)==(scenario==12) && !strcmp(ground.fault,"MKE_I2C_ERROR"));
      assert(ground.stopAck==(scenario==12));
    } else {
      assert(ground.breaking() && commands(drive)==1);
      assert(Wire.packets[Wire.packets.size()-2][2]==otherStop && Wire.packets.back()[2]==drive);
      assert(groundTrace[0].applied[side]==(side?-startPwm:startPwm) && groundTrace[0].i2c[1-side]==0);
      if (scenario==2) sample(150,0);
      else if (scenario==4) sample(25,3,6);
      else if (scenario==5) sample(25,-3);
      else if (scenario==6) sample(25,12);
      else {
        sample(25,3);sample(25,3);
        assert(groundTrace[ground.count-1].handoff && groundTrace[ground.count-1].loadedCovered);
        if (scenario==0) {
          assert(ground.phase==GroundPhase::VERIFY_STOP && commands(drive)==1);
        } else {
          assert(ground.holding() && commands(drive)==2);
          if (scenario==7) {
            hostMs=rosLastVelocityMs+500;runRosMotorAndWatchdog();
          } else if (scenario==8) {
            sample(50,0);sample(50,0);sample(50,0);
          } else if (scenario==9) {
            sample(50,4);sample(475,4);
          } else if (scenario==10) {
            Wire.vin=11000;sample(50,4);
          } else if (scenario==11) {
            Wire.errors[drive]=3;sample(50,4);
          } else if (scenario==14) {
            for (int i=0;i<10 && ground.holding();++i) sample(50,17);
            const auto &row=groundTrace[ground.count-1];
            assert(row.raw[side]<GROUND_MAX_RAW && row.filtered[side]>=GROUND_MAX_FILTERED);
          } else {
            for (int i=0;i<10;++i) {
              if (i==9 && scenario==13) Wire.errors[otherStop]=4;
              sample(50,4);
            }
            assert(scenario==13?!ground.stopAck:ground.phase==GroundPhase::VERIFY_STOP);
          }
        }
        if (scenario<=1) {
          assert(ground.stopAck && ground.phase==GroundPhase::VERIFY_STOP);
          for (int i=0;i<6 && ground.phase==GroundPhase::VERIFY_STOP;++i) sample(50,0);
          assert(ground.phase==GroundPhase::DONE);
          assert(command("GET,90,LOADED,1",CommandPort::PiUart) && strstr(rosPendingReply,",ROW,1,1,"));
        }
      }
    }
    const char *faults[]={"NONE","NONE","GROUND_BREAKAWAY_NO_PROGRESS","MKE_I2C_ERROR",
      "LOADED_OTHER_WHEEL_MOVED",side?"GROUND_RIGHT_DIRECTION":"GROUND_LEFT_DIRECTION",
      "GROUND_OVERSPEED","CMD_TIMEOUT_500MS","LOADED_NO_PROGRESS","LOADED_HOLD_TIMEOUT",
      "LOADED_HOLD_VIN_SAG","MKE_I2C_ERROR","MKE_I2C_ERROR","MKE_STOP_I2C_ERROR","GROUND_OVERSPEED"};
    assert(rosEStop && !ground.owns() && ground.stopSent && !strcmp(ground.fault,faults[scenario]));
    assert(!mkeLastPwm[0] && !mkeLastPwm[1] && !memcmp(&saved,&control,sizeof(saved)) &&
           writes==prefs.writes && motorBSign==-1 && pidRightSign==-1);
    for (unsigned i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if (p[2]!=drive) continue;
      const uint32_t age=Wire.packetStartedMs[i]-ground.started, timer=(p[3]<<8)|p[4];
      assert(timer && timer<=120);
      assert(p[6]==startPwm ? age+timer+25<=150 :
        p[6]==holdPwm && age+timer+25<=ground.handoffAt-ground.started+550);
    }
    if (scenario>1) {
      const int count=commands(drive);
      assert(!command(start,CommandPort::PiUart));
      assert(commands(drive)==count);
    }
  }

  // Ground motion uses the production UART, motor writer, controller, and STOP path.
  fresh();
  for (const char *bad : {"GROUND_TEST,1,START,CLEAR,FLOOR","GROUND_TEST,1,START,CLEAR,LIFTED,CUTOFF",
                           "GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,EXTRA"}) {
    assert(!command(bad,CommandPort::PiUart) && !ground.owns() && rosEStop);
  }
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF",CommandPort::UsbConsole));
  assert(!commands(106) && !commands(109));
  for (const char *target : {"100","150"}) {
    const std::string request=std::string("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,TARGET,")+target;
    const auto packets=Wire.packets.size();
    const auto writes=prefs.writes;
    for (const auto &line : {request,request+",BREAKAWAY,60,REVIEWED"}) {
      assert(!command(line,CommandPort::PiUart) && strstr(rosPendingReply,"GROUND_TARGET_LOCKED"));
      assert(rosEStop && !ground.owns() && !strcmp(rosFault,"STARTUP_ESTOP"));
      assert(Wire.packets.size()==packets && prefs.writes==writes);
    }
  }
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,TARGET,51",CommandPort::PiUart));
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,TARGET,50",CommandPort::PiUart));
  assert(strstr(rosPendingReply,"GROUND_BREAKAWAY_REQUIRED") && rosEStop && !ground.owns());
  assert(!commands(106) && !commands(109));
  const char *pulseStart="GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,TARGET,50,BREAKAWAY,50,REVIEWED";
  for (int scenario=0;scenario<18;++scenario) {
    fresh();const auto writes=prefs.writes;const auto saved=control;
    const char *startGround=pulseStart;
    assert(command(startGround,CommandPort::PiUart) && ground.phase==GroundPhase::READY);
    assert(rosEStop && !commands(106) && !commands(109));
    if (scenario==12) {
      rawL+=2;runRosMotorAndWatchdog();
      assert(!ground.owns() && rosEStop && !strcmp(rosFault,"GROUND_NOT_STATIONARY"));
      assert(!commands(106) && !commands(109));
      continue;
    }
    const char *faults[]={"NONE","CMD_TIMEOUT_500MS","GROUND_RIGHT_DIRECTION","GROUND_LEFT_NO_PROGRESS",
      "GROUND_SPEED_SKEW","GROUND_OVERSPEED","GROUND_DISTANCE_LIMIT","MKE_STOP_I2C_ERROR","NONE",
      "GROUND_STOP_UNCONFIRMED","MKE_I2C_ERROR","GROUND_SOURCE_CONFLICT","GROUND_NOT_STATIONARY","GROUND_COAST",
      "GROUND_DEADLINE","GROUND_I2C_LATENCY","GROUND_RIGHT_NO_PROGRESS","MOTOR_VIN_OUT_OF_RANGE"};
    hostMs+=250;runRosMotorAndWatchdog();
    for (int i=0;i<2;++i) {hostMs+=25;rawL+=3;rawR-=3;runRosMotorAndWatchdog();}
    assert(ground.phase==GroundPhase::ACTIVE);
    unsigned heartbeat=1;
    for (int step=0;step<100 && ground.owns();++step) {
      hostMs+=50;
      if (scenario!=1 || !ground.active()) {
        const auto ping="GROUND_TEST,"+std::to_string(++heartbeat)+",HB,1";
        assert(command(ping,CommandPort::PiUart));
      } else assert(command("GET,40,GROUND",CommandPort::PiUart)); // GET never feeds the watchdog.
      if (ground.active()) {
        const uint32_t age=hostMs-ground.started;
        if (age>=200 || scenario==4) {
          if (scenario!=3) rawL+=scenario==5?21:scenario==13?16:scenario==14?2:scenario==16?6:11;
          if (scenario!=16) rawR+=scenario==2?3:scenario==4 || scenario==14?-2:scenario==3?-6:-11;
          if (scenario==7 && rawL*metresPerTick(0,.065f)>=GROUND_GOAL) Wire.errors[111]=4;
          if (scenario==17 && age==500) Wire.vin=12901;
        }
        if (age==300 && scenario==8) {
          assert(command("ESTOP,70,1",CommandPort::PiUart));
        }
        if (age==300 && (scenario==10 || scenario==15)) {
          if (scenario==10) Wire.errors[106]=4;
          else Wire.commandLatency[106]=26;
          const int bWrites=commands(109);
          runRosMotorAndWatchdog();
          assert(commands(109)==bWrites);
        }
        if (age==300 && scenario==11) command("VEL,70,.05,.05",CommandPort::PiUart);
      }
      if (ground.phase==GroundPhase::VERIFY_STOP) {
        assert(rosEStop && ground.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
        if (scenario==6) {rawL+=11;rawR-=11;}
        if (scenario==9) {++rawL;--rawR;}
      }
      runRosMotorAndWatchdog();
      assert(mkeLastPwm[0]>=0 && mkeLastPwm[0]<=36 && mkeLastPwm[1]<=0 && mkeLastPwm[1]>=-45);
    }
    assert(rosEStop && !rosMotionActive && !ground.owns());
    assert(!mkeLastPwm[0] && !mkeLastPwm[1] && ground.stopSent);
    assert(commands(110)>=2 && commands(111)>=2 && ground.stopAck==(scenario!=7));
    assert(ground.stopI2c[0]==0 && ground.stopI2c[1]==(scenario==7?4:0));
    if (strcmp(ground.fault,faults[scenario]))
      fprintf(stderr,"FLOOR scenario %d: expected %s, got %s\n",scenario,faults[scenario],ground.fault);
    assert(!strcmp(ground.fault,faults[scenario]));
    if (scenario==3 || scenario==16) {
      const auto &last=groundTrace[ground.count-1];
      const int stoppedSide=scenario==3?0:1;
      assert(last.ticks[stoppedSide]==6 && last.ticks[1-stoppedSide]>6);
      assert(last.pwmFlags[stoppedSide]&GROUND_STALLED);
    }
    if (scenario==17) assert(ground.vinMv==12901 && !ground.vinI2c && ground.vinAt==ground.stopMs);
    for (unsigned i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if (p[2]!=106 && p[2]!=109) continue;
      const uint32_t duration=(p[3]<<8)|p[4];
      assert(duration && duration<=GROUND_LEASE_MS);
      assert(Wire.packetStartedMs[i]-ground.started+duration+I2C_TIMEOUT_MS<=GROUND_DRIVE_MS);
    }
    assert(!memcmp(&saved,&control,sizeof(saved)) && writes==prefs.writes && motorBSign==-1);
    if (scenario==0) {
      assert(ground.phase==GroundPhase::DONE && hostMs-ground.stopMs>=250);
      command("GET,71,GROUND",CommandPort::PiUart);
      assert(strstr(rosPendingReply,",DONE,") && strstr(rosPendingReply,",1,1,1,1,NONE,7,50,12000,0,0,"));
      assert(rawL*metresPerTick(0,.065f)>=.09f && rawL*metresPerTick(0,.065f)<.10f);
      assert(groundTrace[0].vinMv==12000 && groundTrace[0].vinI2c==0);
      const auto read="GET,4294967295,GROUND,"+std::to_string(ground.count-1);
      assert(command(read,CommandPort::PiUart) && strstr(rosPendingReply,",VERIFY_STOP,1,"));
      assert(std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==32);
    } else if (scenario==8) {
      assert(ground.phase==GroundPhase::ABORTED);
    } else {
      assert(ground.phase==GroundPhase::FAULT);
      assert(!command(startGround,CommandPort::PiUart) && !strcmp(rosFault,faults[scenario]));
    }
  }
  // One opt-in pulse attempt per wheel, then handoff or fault. No pulse refresh.
  fresh();
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,BREAKAWAY,61,REVIEWED",CommandPort::PiUart));
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,BREAKAWAY,80,REVIEWED",CommandPort::PiUart));
  assert(!command("GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,BREAKAWAY,50",CommandPort::PiUart));
  control.wheel[1].maximum=45;
  assert(!command(pulseStart,CommandPort::PiUart) && !ground.owns() && rosEStop);
  for (int scenario=0;scenario<10;++scenario) {
    fresh();const auto writes=prefs.writes;
    assert(command(pulseStart,CommandPort::PiUart) && ground.phase==GroundPhase::READY);
    hostMs+=scenario==5?440:250;
    if (scenario==7) Wire.commandLatency[106]=20;
    runRosMotorAndWatchdog();
    assert(ground.breaking() && ground.pulseVinMv==12000 && commands(106)==1 && commands(109)==1);
    assert(mkeLastPwm[0]==50 && mkeLastPwm[1]==-50 && groundTrace[0].vinI2c==0);
    for (unsigned i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if (p[2]!=106 && p[2]!=109) continue;
      const uint32_t duration=(p[3]<<8)|p[4];
      assert(p[6]==50 && duration && Wire.packetStartedMs[i]-ground.started+duration+25<=150);
      if (scenario==5) assert(Wire.packetStartedMs[i]-rosLastVelocityMs+duration+25<=500);
    }
    const char *faults[]={"NONE","GROUND_BREAKAWAY_NO_PROGRESS","GROUND_BREAKAWAY_NO_PROGRESS",
      "GROUND_OVERSPEED","GROUND_BREAKAWAY_VIN_SAG","CMD_TIMEOUT_500MS","GROUND_OVERSPEED","NONE",
      "GROUND_BREAKAWAY_NO_PROGRESS","GROUND_COAST"};
    for (int sample=1;sample<=6 && ground.breaking();++sample) {
      hostMs=ground.started+25*sample;
      if (scenario==0 || scenario==2 || scenario==7) rawL+=3;
      if (scenario==0 || scenario==7) rawR-=3;
      if (scenario==3 || scenario==6) rawR-=10;
      if (scenario==8 && sample==3) ++rawL; // Actual failure: one LEFT tick and no RIGHT ticks.
      if (scenario==9) rawR-=8;
      if (scenario==4) Wire.vin=11250;
      if (scenario==6) Wire.errors[111]=4;
      runRosMotorAndWatchdog();
      if (ground.breaking()) assert(commands(106)==1 && commands(109)==1);
    }
    if (scenario==0 || scenario==7) {
      assert(ground.phase==GroundPhase::ACTIVE && !rosEStop);
      assert(commands(106)==2 && commands(109)==2 && mkeLastPwm[0]==36 && mkeLastPwm[1]==-45);
      const auto &handoff=groundTrace[ground.count-1];
      assert(handoff.handoff && handoff.vinMv==12000 && handoff.ticks[0]==6 && handoff.ticks[1]==6);
      for (const auto &w : wheels) assert(w.tracking && w.reference==.05f && w.integral>0 && w.integral<7);
      const float integralL=wheels[0].integral, integralR=wheels[1].integral;
      hostMs+=50;++rawL;assert(command("GROUND_TEST,2,HB,1",CommandPort::PiUart));runRosMotorAndWatchdog();
      assert(ground.phase==GroundPhase::ACTIVE && mkeLastPwm[0]<=36 && mkeLastPwm[1]>=-45);
      assert(wheels[0].integral==integralL && wheels[1].integral==integralR);
      hostMs+=50;rawL+=6;rawR-=6;runRosMotorAndWatchdog();
      if (ground.phase!=GroundPhase::ACTIVE) fprintf(stderr,"PI handoff scenario %d: %s\n",scenario,ground.fault);
      assert(ground.phase==GroundPhase::ACTIVE && mkeLastPwm[0]<=36 && mkeLastPwm[1]>=-45);
      assert(command("STOP,3",CommandPort::PiUart));
    } else {
      assert(ground.phase==GroundPhase::FAULT && commands(106)==1 && commands(109)==1);
      assert(!strcmp(ground.fault,faults[scenario]) && rosEStop);
      assert(ground.stopAck==(scenario!=6));
      if (scenario==8) assert(groundTrace[ground.count-1].ticks[0]==1 && groundTrace[ground.count-1].ticks[1]==0);
      if (scenario==4) {
        const auto &sag=groundTrace[ground.count-1];
        assert(sag.vinMv==11250 && sag.vinI2c==0 && sag.vinAt==hostMs);
      }
      assert(!command(pulseStart,CommandPort::PiUart));
      if (scenario==1) {
        const char *ack="FAULT_ACK,3,GROUND_BREAKAWAY_NO_PROGRESS";
        assert(command(ack,CommandPort::PiUart) && faultAck.active);
        ++rawL;serviceFaultAck();
        assert(strstr(rosPendingReply,"FAULT_ACK_ENCODER_MOVING") && !strcmp(rosFault,faults[scenario]));
        assert(command(ack,CommandPort::PiUart) && faultAck.active);
        hostMs+=250;serviceFaultAck();
        assert(strstr(rosPendingReply,"ACK,3,FAULT_ACK,GROUND_BREAKAWAY_NO_PROGRESS,ESTOP_1"));
        assert(!strcmp(rosFault,"NONE") && rosEStop && commands(106)==1 && commands(109)==1);
      }
      if (scenario==6) {
        command("FAULT_ACK,3,GROUND_OVERSPEED",CommandPort::PiUart);
        assert(!faultAck.active && !strcmp(rosFault,"GROUND_OVERSPEED"));
      }
    }
    assert(writes==prefs.writes && motorBSign==-1 && rosEStop);
  }
  const char *pulse60="GROUND_TEST,1,START,CLEAR,FLOOR,CUTOFF,TARGET,50,BREAKAWAY,60,REVIEWED";
  for (int scenario : {0,1,2,3,4}) {
    fresh();hostMs=126352;Wire.vin=12390;
    assert(command(pulse60,CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    const auto sample=[&](uint32_t dt,int left,int right) {
      hostMs+=dt;rawL+=left;rawR-=right;
      runRosMotorAndWatchdog();
    };
    // Reconstruct the two qualifying samples from the reported 6/6 totals.
    sample(25,3,3);
    assert(ground.breaking() && !ground.trimmed && mkeLastPwm[0]==60 && mkeLastPwm[1]==-60);
    if (scenario==3) Wire.errors[109]=4;
    if (scenario==4) Wire.commandLatency[112]=25;
    sample(25,3,3);
    if (scenario<3) {
      const auto &trim=groundTrace[ground.count-1];
      assert(trim.at==126652 && trim.ticks[0]==6 && trim.ticks[1]==6 && trim.trimmed && !trim.handoff);
      assert(ground.breaking() && !wheels[0].tracking && !wheels[1].tracking);
      assert(mkeLastPwm[0]==48 && mkeLastPwm[1]==-52 && !trim.i2c[0] && !trim.i2c[1]);
      if (scenario==0) {
        sample(50,3,1); // Frozen hardware counts 9/7. This does not predict the new mechanical response.
        assert(!groundTrace[ground.count-1].handoff && commands(106)==2 && commands(109)==2);
      } else {
        sample(25,3,3);
        const auto &handoff=groundTrace[ground.count-1];
        assert(handoff.handoff && !handoff.trimmed && ground.phase==GroundPhase::ACTIVE);
        assert(mkeLastPwm[0]==36 && mkeLastPwm[1]==-45 && wheels[0].tracking && wheels[1].tracking);
        assert(command("GROUND_TEST,2,HB,1",CommandPort::PiUart));
        while (ground.active() && hostMs-ground.handoffAt<600) {
          sample(50,scenario==1?0:6,scenario==2?0:6);
          assert(mkeLastPwm[0]<=36 && mkeLastPwm[1]>=-45);
        }
      }
      assert(command("GET,50,GROUND,2",CommandPort::PiUart) && strstr(rosPendingReply,",TRIM,0,"));
    }
    assert(ground.phase==GroundPhase::FAULT && rosEStop && ground.stopSent && ground.stopAck);
    const char *faults[]={"GROUND_BREAKAWAY_NO_PROGRESS","GROUND_LEFT_NO_PROGRESS","GROUND_RIGHT_NO_PROGRESS",
                          "MKE_I2C_ERROR","GROUND_LEASE_GAP"};
    assert(!strcmp(rosFault,faults[scenario]));
    assert(!ground.stopI2c[0] && !ground.stopI2c[1] && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(!command(pulse60,CommandPort::PiUart));
    int fullPowerWrites=0;
    for (size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if (p[2]!=106 && p[2]!=109) continue;
      if (p[6]==60) ++fullPowerWrites;
      if (p[6]>(p[2]==106?36:45)) {
        const uint32_t timer=(p[3]<<8)|p[4];
        assert(timer && timer<=GROUND_LEASE_MS);
        assert(Wire.packetStartedMs[i]-ground.started+timer+I2C_TIMEOUT_MS<=GROUND_PULSE_MS);
      }
    }
    assert(fullPowerWrites==2);
  }
  // All samples from ground_test_1795285613091654327_0.csv. Frozen encoder input
  // does not predict how the real wheels will respond to the sustain change.
  struct GroundReplayRow {
    uint32_t at;
    int32_t ticks[2];
    float raw[2], filtered[2];
    int16_t applied[2];
    uint32_t vinAt, vinMv;
  };
  const GroundReplayRow groundReplay[]={
    {820446,{0,0},  {0,0},               {0,0},               {50,-50},820446,12163},
    {820471,{1,0},  {.00872f,0},         {.00174f,0},         {0,0},   820473,12173},
    {820497,{6,2},  {.04191f,.01676f},   {.01003f,.00346f},   {0,0},   820499,12179},
    {820523,{8,7},  {.01676f,.04191f},   {.01142f,.01139f},   {33,-38},820525,12184},
    {820575,{10,10},{.00838f,.01257f},   {.01038f,.01180f},   {33,-39},0,0},
    {820626,{12,12},{.00855f,.00855f},   {.00976f,.01070f},   {33,-40},0,0},
    {820676,{12,14},{0,.00872f},         {.00651f,.01004f},   {33,-40},0,0},
    {820726,{12,14},{0,0},               {.00434f,.00669f},   {33,-40},0,0},
    {820777,{12,14},{0,0},               {.00287f,.00443f},   {33,-40},0,0},
    {820828,{12,14},{0,0},               {.00190f,.00294f},   {33,-40},0,0},
    {820878,{12,14},{0,0},               {.00127f,.00196f},   {0,0},   0,0},
  };
  unsigned groundSeq=1;
  const auto groundPing=[&]() {
    assert(command("GROUND_TEST,"+std::to_string(++groundSeq)+",HB,1",CommandPort::PiUart));
  };
  for (bool sustainEnabled : {false,true}) {
    fresh();hostMs=820196;groundSeq=1;
    assert(command(pulseStart,CommandPort::PiUart));
    // Consume the new allowance upfront in the comparison run to verify the old PWM trace.
    if (!sustainEnabled) ground.sustainUsed[0]=ground.sustainUsed[1]=true;
    for (const auto &sample : groundReplay) {
      hostMs=sample.at;rawL=sample.ticks[0];rawR=-sample.ticks[1];groundPing();
      if (sample.vinAt) {
        Wire.vin=sample.vinMv;
        Wire.commandLatency[112]=sample.vinAt-sample.at;
      }
      // The CSV reports both STOP writes returning 2 ms after the last encoder sample.
      if (sample.at==820878) Wire.commandLatency[111]=2;
      runRosMotorAndWatchdog();
      const auto &row=groundTrace[ground.count-1];
      assert(row.at==sample.at);
      // Older captures left ACTIVE VIN blank. v4 carries the last timestamped read forward.
      assert(row.vinAt==(sample.vinAt?sample.vinAt:820525) &&
             row.vinMv==(sample.vinAt?sample.vinMv:12184) && row.vinI2c==0);
      for (int i=0;i<2;++i) {
        assert(row.ticks[i]==sample.ticks[i] &&
               std::fabs(row.raw[i]-sample.raw[i])<.00001f &&
               std::fabs(row.filtered[i]-sample.filtered[i])<.00001f);
        if (!sustainEnabled) assert(row.applied[i]==sample.applied[i]);
      }
      assert(row.handoff==(sample.at==820523));
      if (sustainEnabled && row.handoff) {
        assert(row.applied[0]==36 && row.applied[1]==-38 && ground.sustainUsed[0] && !ground.sustainUsed[1]);
        assert(row.pwmFlags[0]==(GROUND_SUSTAIN|GROUND_AT_CAP) && !(row.pwmFlags[1]&GROUND_SUSTAIN));
      }
      if (sustainEnabled && sample.at==820575) {
        assert(row.applied[1]==-44 && (row.pwmFlags[1]&GROUND_SUSTAIN));
      }
      if (sample.at>820575) {
        for (auto flags : row.pwmFlags) assert(!(flags&GROUND_SUSTAIN));
        assert(row.requested[0]<=36 && row.requested[1]<=45);
      }
      if (sample.at==820676) {
        assert(row.noProgressMs[0]==50 && row.noProgressMs[1]==0 && !strcmp(ground.fault,"NONE"));
        if (!sustainEnabled) assert(row.pwmFlags[0]&GROUND_HELD);
      }
      if (sample.at<820878) assert(ground.active() && !rosEStop);
    }
    const auto &groundFault=groundTrace[ground.count-1];
    assert(rosEStop && ground.stopAck && ground.stopMs==820880 && !strcmp(ground.fault,"GROUND_LEFT_NO_PROGRESS"));
    assert(groundFault.noProgressMs[0]==252 && groundFault.noProgressMs[1]==202);
    assert(groundFault.pwmFlags[0]==GROUND_STALLED && !groundFault.requested[0] && !groundFault.requested[1]);
    assert(std::fabs((groundFault.ticks[0]*metresPerTick(0,.065f)+groundFault.ticks[1]*metresPerTick(1,.065f))*.5f-.00283f)<.00001f);
    int pulseWrites=0;
    for (const auto &packet : Wire.packets)
      if ((packet[2]==106 || packet[2]==109) && packet[6]==50) ++pulseWrites;
    assert(pulseWrites==2);
    command("GET,4294967295,GROUND,"+std::to_string(ground.count-1),CommandPort::PiUart);
    assert(strstr(rosPendingReply,",0,252,8,-32768,0,202,0") && rosEStop);
  }

  // A late second good sample must not qualify after the ACKed pulse lease expires.
  // A qualified sample just before expiry still needs the existing I2C transfer budget.
  for (uint32_t lastAge : {125u,120u,119u}) {
    fresh();groundSeq=1;assert(command(pulseStart,CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    const uint32_t start=ground.started;
    const uint32_t age[]={25,50,lastAge-25,lastAge};
    const int32_t ticks[]={1,2,5,8};
    for (int i=0;i<4;++i) {
      hostMs=start+age[i];rawL=ticks[i];rawR=-ticks[i];
      groundPing();runRosMotorAndWatchdog();
    }
    const auto &late=groundTrace[ground.count-1];
    assert(!late.handoff && !late.requested[0] && !late.requested[1]);
    assert(late.ticks[0]==8 && late.ticks[1]==8 && commands(106)==1 && commands(109)==1);
    if (lastAge>=120) {
      assert(ground.breaking() && !ground.pulseSamples[0] && !ground.pulseSamples[1]);
      hostMs=start+150;runRosMotorAndWatchdog();
    }
    assert(ground.phase==GroundPhase::FAULT && rosEStop && ground.stopAck);
    assert(!strcmp(ground.fault,lastAge<120?"GROUND_LEASE_GAP":"GROUND_BREAKAWAY_NO_PROGRESS"));
    assert(!command(pulseStart,CommandPort::PiUart));
    assert(commands(106)==1 && commands(109)==1);
  }

  // Replay the complete failed Phase 4.3.4 capture. The last counts are useful
  // for diagnostics, but the modeled 120ms command no longer covers them.
  fresh();hostMs=105489;groundSeq=1;Wire.vin=12080;
  assert(command(pulseStart,CommandPort::PiUart));
  const uint32_t unevenGround[][5]={
    {105739,0,0,105739,12080},{105764,1,2,105766,12085},{105790,2,6,105791,12089},
    {105815,2,9,105817,12095},{105841,3,12,105842,12098},{105867,4,14,105869,12101},
  };
  for (const auto &sample : unevenGround) {
    hostMs=sample[0];rawL=sample[1];rawR=-(int32_t)sample[2];
    Wire.vin=sample[4];Wire.commandLatency[112]=sample[3]-sample[0];
    groundPing();runRosMotorAndWatchdog();
    const auto &row=groundTrace[ground.count-1];
    assert(ground.breaking() && !row.handoff && row.at==sample[0] &&
           row.ticks[0]==(int32_t)sample[1] && row.ticks[1]==(int32_t)sample[2] &&
           row.vinAt==sample[3] && row.vinMv==sample[4]);
    assert(commands(106)==1 && commands(109)==1 && ground.pulseSamples[0]==0);
    if (sample[0]==105790) assert(ground.pulseSamples[1]==2);
    if (sample[0]==105867) assert(ground.pulseSamples[1]==0 && row.i2c[0]==-1 && row.i2c[1]==-1);
  }
  hostMs=105889;Wire.commandLatency[111]=2;runRosMotorAndWatchdog();
  assert(rosEStop && ground.stopAck && ground.stopMs==105891 &&
         !strcmp(ground.fault,"GROUND_BREAKAWAY_NO_PROGRESS"));

  // Either wheel may reach the gate later. An isolated good window on the
  // slower side must not qualify even when its total exceeds six ticks.
  for (bool leftSlow : {false,true}) for (bool interrupted : {false,true}) {
    fresh();groundSeq=1;assert(command(pulseStart,CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    const int slow[]={1,3,6,9};
    const int intermittent[]={4,5,9,10};
    for (int i=0;i<(interrupted?4:3);++i) {
      const int lead=3*(i+1), lag=interrupted?intermittent[i]:slow[i];
      hostMs+=25;rawL=leftSlow?lag:lead;rawR=-(leftSlow?lead:lag);
      groundPing();runRosMotorAndWatchdog();
      if (i<2 || interrupted) assert(ground.breaking() && commands(106)==1 && commands(109)==1);
    }
    if (interrupted) {
      hostMs=ground.started+150;runRosMotorAndWatchdog();
      assert(rosEStop && ground.stopAck && !strcmp(ground.fault,"GROUND_BREAKAWAY_NO_PROGRESS"));
      assert(commands(106)==1 && commands(109)==1);
    } else {
      assert(ground.phase==GroundPhase::ACTIVE && groundTrace[ground.count-1].handoff);
      assert(commands(106)==2 && commands(109)==2 && mkeLastPwm[0]>0 && mkeLastPwm[1]<0);
      assert(command("STOP,40",CommandPort::PiUart) && rosEStop && ground.stopAck);
    }
  }

  // Coverage is checked again after a blocking VIN read and before either PI write.
  for (bool delayedVin : {false,true}) {
    fresh();groundSeq=1;assert(command(pulseStart,CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    for (int age : {25,65,95}) {
      hostMs=ground.started+age;rawL=age==95?7:age==65?4:1;rawR=-rawL;
      if (age==95 && delayedVin) Wire.commandLatency[112]=1;
      groundPing();runRosMotorAndWatchdog();
    }
    if (delayedVin) {
      assert(rosEStop && ground.stopAck && !strcmp(ground.fault,"GROUND_LEASE_GAP"));
      assert(!groundTrace[ground.count-1].handoff && commands(106)==1 && commands(109)==1);
    } else {
      assert(ground.phase==GroundPhase::ACTIVE && groundTrace[ground.count-1].handoff);
      assert(command("STOP,40",CommandPort::PiUart) && rosEStop && ground.stopAck);
    }
  }

  for (int failedChannel : {106,109}) {
    fresh();groundSeq=1;assert(command(pulseStart,CommandPort::PiUart));
    Wire.errors[failedChannel]=4;
    hostMs+=250;runRosMotorAndWatchdog();
    assert(rosEStop && ground.stopAck && !strcmp(ground.fault,"MKE_I2C_ERROR"));
    assert(commands(106)==1 && commands(109)==(failedChannel==109));
    assert(commands(110)>=2 && commands(111)>=2);
    assert(!command(pulseStart,CommandPort::PiUart));
    assert(commands(106)==1 && commands(109)==(failedChannel==109));
  }

  for (bool withinWindow : {true,false}) {
    fresh();groundSeq=1;assert(command(pulseStart,CommandPort::PiUart));
    const auto cycle=[&](int ms,int l,int r) {
      hostMs+=ms;rawL+=l;rawR-=r;groundPing();runRosMotorAndWatchdog();
      assert(ground.active() && !rosEStop);
    };
    cycle(250,0,0);cycle(25,3,3);cycle(25,5,5);
    assert(mkeLastPwm[0]==33 && mkeLastPwm[1]==-38 && !ground.sustainUsed[0] && !ground.sustainUsed[1]);
    cycle(50,0,2);
    const auto &held=groundTrace[ground.count-1];
    assert(held.pwmFlags[0]==GROUND_HELD && held.piDeciPwm[0]>330 && held.requested[0]==33);
    assert(!ground.sustainUsed[0] && !ground.sustainUsed[1]);
    cycle(50,withinWindow?3:0,3);
    for (int i=0;i<2;++i) assert(ground.sustainUsed[i]==withinWindow);
    cycle(50,3,3);
    for (int i=0;i<2;++i) {
      assert(ground.sustainUsed[i]==withinWindow);
      assert(!(groundTrace[ground.count-1].pwmFlags[i]&GROUND_SUSTAIN));
    }
    assert(command("STOP,40",CommandPort::PiUart) && rosEStop && ground.stopAck);
  }
  // A VIN transfer can advance millis() between the PID loop and wheel step.
  for (bool wrap : {false,true}) {
    fresh();
    const uint32_t start=wrap?UINT32_MAX-2600:1000;
    hostMs=start;command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
    for (uint32_t age=50;age<=2600;age+=50) {
      hostMs=start+age;
      rawR-=age==50?11:age==100?27:29;
      command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      if (age==2600) {
        rosLastVinCheckMs=hostMs-500;
        Wire.transactionMs=1;
      }
      runRosBench();runRosMotorAndWatchdog();
      if (!bench.active || rosEStop)
        fprintf(stderr,"RIGHT progress regression: age=%u fault=%s\n",(unsigned)age,rosFault);
      assert(bench.active && !rosEStop && !strcmp(rosFault,"NONE"));
    }
    assert(bench.holding && mkeLastPwm[1]==-40 && pidDelta[1]==29);
    assert(wheels[1].progressSince==start+2600);
    Wire.transactionMs=0;
    for (uint32_t age=2650;age<=2850;age+=50) {
      hostMs=start+age;
      command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      runRosBench();runRosMotorAndWatchdog();
      if(age<2850)assert(bench.active && !rosEStop);
    }
    assert(!bench.active && rosEStop && !strcmp(rosFault,"RIGHT_WHEEL_STALL"));
    assert(stopSent && !stopError && !pTrialOverride && motorBSign==-1 && pidRightSign==-1);
  }
  // Characterize the current handoff: four startup ticks are accepted, not sustained motion.
  for(int side : {0,1}) for(int scenario : {0,1,2}) {
    fresh();rawR=-902;command("ESTOP,1,0",CommandPort::PiUart);
    const ControlSettings saved=control;
    command(side?"BENCH,22,R,45,3000,RIGHT_P_ONLY010":"BENCH,22,L,50,3000,LEFT_P_ONLY010",CommandPort::PiUart);
    for(int age : {50,100}) {
      hostMs=1000+age;
      const int ticks=scenario==0?(age==50?3:1):scenario==1?23:0;
      if(side)rawR-=ticks;else rawL+=ticks;
      runRosBench();runRosMotorAndWatchdog();
    }
    if(scenario<2) {
      assert(bench.holding && bench.holdStartMs==100 && rosMotionActive);
      // RIGHT keeps START PWM45 at handoff; LEFT retains existing offset35.
      assert(mkeLastPwm[side]==(side?-45:35));
      assert(wheels[side].output==(side?45:35));
      if (side) {
        bool sawFeedback=false, sawHandoffDrive=false;
        for (unsigned i=0;i<startTrace.count;++i) {
          const auto &entry=startTrace.rows[i];
          if (!strcmp(entry.event,"FEEDBACK"))sawFeedback=true;
          if (sawFeedback && entry.channel=='B' && entry.mode==109 &&
              entry.pwm==-45 && entry.duration==160 && entry.error==0)
            sawHandoffDrive=true;
        }
        assert(sawFeedback && sawHandoffDrive);
      }
      if(scenario==0)assert(bench.ticks==4 && wheels[side].measured<.005f);
    } else assert(!bench.holding);
    for(int age : {151,201,250,252,303,353}) {
      if(!bench.active)break;
      hostMs=1000+age;if(scenario==1 && age!=250) {if(side)rawR-=23;else rawL+=23;}
      command("GET,23,BENCH_PROFILE",CommandPort::PiUart);
      const int drives=commands(side?109:106);
      runRosBench();runRosMotorAndWatchdog();
      if(scenario==0 && age==151) {
        assert(commands(side?109:106)==drives+1);
        if(side)assert(mkeLastPwm[1]==-45); // Feedback refresh remains at the cap without an artificial handoff dip.
      }
      if(scenario==0 && age==353)assert(!bench.active && bench.elapsedMs==353);
    }
    if(scenario==1) {
      assert(bench.active && rosMotionActive && !strcmp(rosFault,"NONE"));rosStop(true);
    } else assert(!strcmp(rosFault,scenario==2?"PROFILE_NOT_STARTED":side?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL"));
    assert(rosEStop && stopSent && !stopError && !pTrialOverride && !memcmp(&saved,&control,sizeof(saved)));
    if(side && scenario==0) {
      assert(rawR==-906);
      const StartTrace frozen=startTrace;
      countR=-906;abR=0;
      // Post-STOP +4 valid transitions may return the live counter to -902; trace stays frozen.
      for(int ab : {2,3,1,0}) {hostRightAB=ab;encoderR4();}
      assert(countR==-902 && rosEStop && !memcmp(&frozen,&startTrace,sizeof(frozen)));
      const int32_t before=countR;const uint32_t invalid=encoderEdges[1].invalid;
      hostRightAB=3;encoderR5(); // Two-bit invalid transition contributes no tick.
      assert(countR==before && encoderEdges[1].invalid==invalid+1);
      command("GET,24,ENC_R_DIAG",CommandPort::PiUart);
      assert(strstr(rosPendingReply,",-902,"));
    }
  }
  countR=0;abR=hostRightAB=0;resetEncoderStats(true);
  fresh();bench.startedMs=hostMs;beginStartTrace(7,false);
  Wire.transactionMs=2;Wire.errors[110]=3;
  assert(!writeMkeChannels(0,45,160));
  assert(startTrace.rows[1].sentMs==1000 && startTrace.rows[1].sampledMs==1002 && startTrace.rows[1].error==3);
  assert(startTrace.count==2 && commands(109)==0);
  fresh();countR=0;abR=0;hostRightAB=1;encoderR5();hostRightAB=3;encoderR4();
  assert(rosEStop && countR!=0); // Manual rotation interrupts remain enabled under ESTOP.
  const auto diagPackets=Wire.packets.size();
  command("GET,8,ENC_R_DIAG",CommandPort::PiUart);
  assert(strstr(rosPendingReply,"ENC_R_DIAG,8,") && Wire.packets.size()==diagPackets && rosEStop);
  countR=0;abR=hostRightAB=0;resetEncoderStats(true);
  // Fixed RAM trace: start timing, real mapped driver bytes/errors and terminal preservation.
  for(bool pOnly : {false,true}) for(int outcome : {0,1,2}) {
    fresh();rawR=-554;command("ESTOP,1,0",CommandPort::PiUart);
    if(outcome==2)Wire.errors[109]=2;
    command(pOnly?"BENCH,22,R,45,3000,RIGHT_P_ONLY010":"BENCH,22,R,45,800",CommandPort::PiUart);
    if(bench.active) {
      const auto packets=Wire.packets.size();
      command("GET,23,START_TRACE",CommandPort::PiUart);
      assert(strstr(rosPendingReply,"TRACE_REQUIRES_STOP") && Wire.packets.size()==packets);
    }
    for(int age : {50,100,151,201,250}) {
      if(!bench.active)break;
      hostMs=1000+age;if(outcome==1 && age>=151)rawR-=20;
      command(pOnly?"GET,24,BENCH_PROFILE":"GET,24,BENCH",CommandPort::PiUart);
      runRosBench();runRosMotorAndWatchdog();
    }
    if(bench.active)rosStop(true);
    assert(startTrace.frozen && startTrace.seq==22 && startTrace.count<=START_TRACE_CAPACITY);
    bool first=true,feedback=false,fault=false;uint32_t last=0;
    for(unsigned i=0;i<startTrace.count;++i) {
      const auto &e=startTrace.rows[i];
      assert(e.ordinal==i && e.sentMs>=last && e.sampledMs>=e.sentMs);last=e.sentMs;
      if(e.channel=='B' && e.mode==109 && first) {
        assert(e.pwm==-45 && e.duration==160 && e.ageMs==(pOnly?0u:50u));
        assert(e.error==(outcome==2?2:0));first=false;
      }
      if(!strcmp(e.event,"FEEDBACK"))feedback=true;
      if(!strcmp(e.event,"FAULT"))fault=true;
    }
    assert(!first && feedback==(pOnly && outcome==1));
    assert(fault==(outcome==2 || (pOnly && outcome==0)));
    const StartTrace saved=startTrace;
    command("ESTOP,25,1",CommandPort::PiUart);command("STOP,26",CommandPort::PiUart);
    assert(!memcmp(&saved,&startTrace,sizeof(saved))); // Cleanup cannot erase cause.
    const auto packets=Wire.packets.size();
    command("GET,27,START_TRACE",CommandPort::PiUart);assert(strstr(rosPendingReply,",META,1,22,"));
    command("GET,28,START_TRACE,0",CommandPort::PiUart);assert(strstr(rosPendingReply,",ROW,0,0,22,"));
    command("GET,29,START_TRACE,999",CommandPort::PiUart);assert(strstr(rosPendingReply,"TRACE_INDEX"));
    command("GET,30,BUILD",CommandPort::PiUart);assert(strstr(rosPendingReply,"START_TRACE_V1_R_H40_CONTINUOUS_V2_RAM_PI_422,"));
    assert(Wire.packets.size()==packets && !memcmp(&saved,&startTrace,sizeof(saved)));
  }
  fresh();bench.startedMs=hostMs;beginStartTrace(100,false);
  for(int i=0;i<100;++i){++hostMs;appendStartTrace("DRIVE",hostMs,'B',109,-45,160,0,nullptr);}
  assert(startTrace.count==32 && startTrace.total==101 && startTrace.head<32);
  rosStop(true);
  const uint32_t oldest=startTrace.total-startTrace.count;
  for(unsigned i=0;i<startTrace.count;++i)
    assert(startTrace.rows[(startTrace.head+32-startTrace.count+i)%32].ordinal==oldest+i);
  command("GET,50,START_TRACE,0",CommandPort::PiUart);
  assert(strstr(rosPendingReply,",ROW,0,"));
  // RIGHT hardware trace through production PID, signed encoder mapping and I2C writes.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  const ControlSettings replaySaved=control;
  command("BENCH,2,R,45,3000,RIGHT_P_ONLY010",CommandPort::PiUart);
  for(int age : {50,100,151,201,252}) {
    hostMs=1000+age;rawR-=23;runRosBench();runRosMotorAndWatchdog();
  }
  wheels[1].measured=.08f;wheels[1].output=39;
  const int stopB=commands(111);
  const int replayTimes[]={302,353,403,454,504,555};
  const int replayTicks[]={25,26,25,26,26,20};
  for(int i=0;i<6;++i) {
    hostMs=1000+replayTimes[i];rawR-=replayTicks[i];
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
    assert(bench.active && !wheels[1].overspeedCoast && mkeLastPwm[1]<0 && mkeLastPwm[0]==0);
    assert(commands(111)==stopB && !strcmp(rosFault,"NONE"));
    if(i==2)assert(wheels[1].coastExcessMs==0);
    if(i==4)assert(wheels[1].coastExcessMs==50);
  }
  // Even without a coast cut, loss of all progress must still stop within the250ms guard.
  for(int age : {606,656,707,757,808}) {
    hostMs=1000+age;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(!bench.active && rosEStop && !strcmp(rosFault,"RIGHT_WHEEL_STALL"));
  assert(stopSent && !stopError && !pTrialOverride && !memcmp(&control,&replaySaved,sizeof(control)));
  assert(mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
  // P-only post-start progress is independent of PWM minimum and legacy startup grace.
  for(int side : {0,1}) for(int scenario : {0,1,2}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    const ControlSettings saved=control;
    command(side?"BENCH,2,R,45,3000,RIGHT_P_ONLY010":"BENCH,2,L,50,3000,LEFT_P_ONLY010",CommandPort::PiUart);
    for(int age=50;age<=200;age+=50) {
      hostMs=1000+age;if(side)rawR-=23;else rawL+=23;
      runRosBench();runRosMotorAndWatchdog();
    }
    assert(bench.holding && bench.feedbackProgressMs==1200);
    if(scenario==1) { // Genuine coast followed by zero encoder progress must never re-kick.
      hostMs=1250;if(side)rawR-=35;else rawL+=35;
      runRosBench();runRosMotorAndWatchdog();
      assert(wheels[side].overspeedCoast && mkeLastPwm[side]==0);
    }
    if(scenario==2) { // Below-MIN output and alternating ticks cannot replenish net progress.
      wheels[side].output=1;
    }
    int faultAt=0;
    for(int age=300;age<=650;age+=50) {
      hostMs=1000+age;
      if(scenario==2) {const int d=age%100?1:-1;if(side)rawR-=d;else rawL+=d;}
      command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      runRosBench();runRosMotorAndWatchdog();
      if(!bench.active) {faultAt=age;break;}
    }
    assert(faultAt && faultAt<=500 && rosEStop && stopSent && !stopError);
    assert(!strcmp(rosFault,side?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL"));
    if(scenario==1)assert(faultAt==300);
    assert(!pTrialOverride && !memcmp(&saved,&control,sizeof(saved)));
    const int drives=commands(106)+commands(107)+commands(108)+commands(109);
    for(int age=700;age<=3000;age+=50){hostMs=1000+age;runRosBench();runRosMotorAndWatchdog();}
    assert(drives==commands(106)+commands(107)+commands(108)+commands(109));
    assert(mkeLastPwm[0]==0 && mkeLastPwm[1]==0 && motorBSign==-1 && pidRightSign==-1);
  }
  // Manual ACK never drives/arms, never clears another fault, and observes both encoders.
  for(int scenario=0;scenario<31;++scenario) {
    fresh();rosFaultStop("PROFILE_NOT_STARTED");
    const auto savedControl=control;
    if(scenario==1)strcpy(rosFault,"RIGHT_OVERSPEED");
    if(scenario==2)rosEStop=false;
    if(scenario==3)bench.active=true;
    if(scenario==4)pTrialOverride=true;
    if(scenario==5)pidOutput[1]=1;
    if(scenario==6)mkeLastError=2;
    if(scenario==7)Wire.errors[110]=2;
    if(scenario==8)Wire.errors[111]=2;
    if(scenario==9)Wire.vin=0;
    if(scenario==10)Wire.errors[112]=2;
    if(scenario==11)Wire.rxLength=2;
    if(scenario==12)motion.mode=Mode::DRIVE;
    if(scenario==13)armed=true;
    if(scenario==14)usbBenchOwner=true;
    if(scenario==24)pTrialSide=1;
    if(scenario==25)rosLeftMps=.1f;
    if(scenario==26)mkeOK=false;
    if(scenario==27)mkeChannelError[1]=2;
    const std::string original=rosFault;
    assert(command("FAULT_ACK,40,PROFILE_NOT_STARTED",CommandPort::PiUart));
    if(scenario==0 || (scenario>=15 && scenario<=23) || scenario>=28) {
      assert(faultAck.active && std::string(rosFault)==original);
      hostMs+=249;serviceFaultAck();assert(faultAck.active);
      if(scenario==15)++rawL;
      if(scenario==16)--rawR;
      if(scenario==17) {abL=0;hostLeftAB=1;encoderL7();hostLeftAB=0;encoderL7();} // Net ticks cancel.
      if(scenario==18) {abR=0;hostRightAB=1;encoderR5();hostRightAB=0;encoderR5();}
      if(scenario==19)Wire.vin=13000; // Good first read, bad final read.
      if(scenario==20)hostMs+=300;
      if(scenario==21)strcpy(rosFault,"EXTERNAL_CRITICAL");
      if(scenario==22)command("ESTOP,41,1",CommandPort::PiUart);
      if(scenario==23)command("ESTOP,41,0",CommandPort::PiUart);
      if(scenario==28)stopSent=false;
      if(scenario==29) {
        command("FAULT_ACK,41,PROFILE_NOT_STARTED",CommandPort::PiUart);
        assert(faultAck.active && !strcmp(rosFault,"PROFILE_NOT_STARTED"));
        assert(strstr(rosPendingReply,"NACK,41,FAULT_ACK_BUSY"));
        ++rawL;
      }
      if(scenario==30)Wire.errors[112]=2;
      ++hostMs;serviceFaultAck();
    }
    assert(!faultAck.active && commands(106)+commands(107)+commands(108)+commands(109)==0);
    assert(!memcmp(&control,&savedControl,sizeof(control)) && prefs.writes==0);
    if(scenario==0) {
      assert(rosEStop && !strcmp(rosFault,"NONE") && stopSent && stopError==0);
      assert(strstr(rosPendingReply,"ACK,40,FAULT_ACK,PROFILE_NOT_STARTED,ESTOP_1"));
      command("FAULT_ACK,42,PROFILE_NOT_STARTED",CommandPort::PiUart);
      assert(strstr(rosPendingReply,"NACK,42,FAULT_ACK_FAULT_MISMATCH") && !strcmp(rosFault,"NONE"));
    } else {
      assert(std::string(rosFault)==(scenario==21?"EXTERNAL_CRITICAL":original));
      assert(strstr(rosPendingReply,"NACK,"));
      if(scenario==7 || scenario==8)assert(commands(110)>=2 && commands(111)>=2);
      if(scenario>=15 && scenario<=18)assert(strstr(rosPendingReply,"FAULT_ACK_ENCODER_MOVING"));
    }
  }
  for(const char *bad : {"FAULT_ACK,50,RIGHT_OVERSPEED","FAULT_ACK,50","FAULT_ACK,50,PROFILE_NOT_STARTED,extra"}) {
    fresh();rosFaultStop("PROFILE_NOT_STARTED");
    command(bad,CommandPort::PiUart);
    assert(!faultAck.active && !strcmp(rosFault,"PROFILE_NOT_STARTED") &&
           strstr(rosPendingReply,!strcmp(bad,"FAULT_ACK,50,RIGHT_OVERSPEED")?"FAULT_ACK_FAULT_MISMATCH":"FAULT_ACK_ARGUMENT"));
  }
  resetEncoderStats(false);resetEncoderStats(true);
  // Real RX fragmentation, read-only GET during observation, and millis wrap.
  for(bool wrap : {false,true}) {
    fresh();rosFaultStop("PROFILE_NOT_STARTED");
    if(wrap)hostMs=UINT32_MAX-100;
    Serial1.input="FAULT_ACK,60,PROFILE_NOT_";pollRosSerial();
    assert(!faultAck.active && rosLineUsed);
    hostMs+=20;Serial1.input="STARTED\n";pollRosSerial();
    assert(faultAck.active);
    command("GET,61,DIAG",CommandPort::PiUart);
    assert(faultAck.active && strstr(rosPendingReply,"PROFILE_NOT_STARTED"));
    rosReplyQueued=false;hostMs+=250;serviceFaultAck();
    assert(!faultAck.active && rosEStop && !strcmp(rosFault,"NONE"));
    assert(strstr(rosPendingReply,"ACK,60,FAULT_ACK,PROFILE_NOT_STARTED,ESTOP_1"));
  }
  // CMD_TIMEOUT_500MS cannot be auto-cleared by ESTOP,0; requires stationary manual FAULT_ACK.
  {
    fresh();rosFaultStop("CMD_TIMEOUT_500MS");
    command("ESTOP,68,0",CommandPort::PiUart);
    assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS") && strstr(rosPendingReply,"NACK,68,CMD_TIMEOUT_500MS"));
    rosReplyQueued=false;
    command("FAULT_ACK,69,PROFILE_NOT_STARTED",CommandPort::PiUart);
    assert(!faultAck.active && !strcmp(rosFault,"CMD_TIMEOUT_500MS") && strstr(rosPendingReply,"NACK,69,FAULT_ACK_FAULT_MISMATCH"));
    rosReplyQueued=false;
    command("FAULT_ACK,70,CMD_TIMEOUT_500MS",CommandPort::PiUart);
    assert(faultAck.active && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    hostMs+=100;++rawL;serviceFaultAck();
    assert(!faultAck.active && !strcmp(rosFault,"CMD_TIMEOUT_500MS") && strstr(rosPendingReply,"NACK,70,FAULT_ACK_ENCODER_MOVING"));
    rosReplyQueued=false;
    command("FAULT_ACK,71,CMD_TIMEOUT_500MS",CommandPort::PiUart);
    assert(faultAck.active);
    hostMs+=250;serviceFaultAck();
    assert(!faultAck.active && rosEStop && !strcmp(rosFault,"NONE"));
    assert(strstr(rosPendingReply,"ACK,71,FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1"));
  }
  // STARTUP_ESTOP does not suppress explicit STOP. Late MKE power must be re-probed.
  fresh();mkeOK=false;stopSent=false;stopError=0;Wire.probeError=2;
  command("ESTOP,1,1",CommandPort::PiUart);
  assert(rosEStop && !mkeOK && !stopSent && !strcmp(rosFault,"STARTUP_ESTOP"));
  command("GET,2,DIAG",CommandPort::PiUart);
  assert(strstr(rosPendingReply,",STARTUP_ESTOP,0,0,"));
  Wire.probeError=0;command("ESTOP,3,1",CommandPort::PiUart);
  assert(rosEStop && mkeOK && stopSent && stopError==0);
  assert(commands(110)==1 && commands(111)==1 && !strcmp(rosFault,"STARTUP_ESTOP"));
  command("GET,4,DIAG",CommandPort::PiUart);
  assert(strstr(rosPendingReply,",STARTUP_ESTOP,1,0,"));
  for(int failed : {110,111}) {
    fresh();mkeOK=false;stopSent=false;stopError=0;Wire.errors[failed]=2;
    command("ESTOP,1,1",CommandPort::PiUart);
    assert(rosEStop && stopSent && stopError==2 && commands(110)==1 && commands(111)==1);
    assert(commands(106)+commands(107)+commands(108)+commands(109)==0);
  }
  fresh();mkeOK=false;strcpy(rosFault,"RIGHT_WHEEL_STALL");
  command("ESTOP,1,1",CommandPort::PiUart);
  assert(rosEStop && stopSent && !strcmp(rosFault,"RIGHT_WHEEL_STALL"));
  // Fresh STOP evidence must replace each previous result, including zero error.
  fresh(); start(); mkeOK=false; Wire.probeError=2;
  assert(mkeLastError==0);
  for (int attempt=0;attempt<2;++attempt) {
    const int a=commands(110), b=commands(111);
    command("STOP,4",CommandPort::UsbConsole);
    assert(!stopSent && !stopError && !bench.stopConfirmed && rosEStop && !bench.active);
    assert(!strcmp(bench.state,"FAULT") && !strcmp(rosFault,"MKE_NOT_FOUND_0X40"));
    assert(strstr(usbPendingReply,"STOP_UNCONFIRMED") && commands(110)==a && commands(111)==b);
  }
  Wire.probeError=0; Wire.errors[110]=2;
  command("ESTOP,5,1",CommandPort::UsbConsole);
  assert(stopSent && stopError==2 && !bench.stopConfirmed && rosEStop);
  mkeOK=false;
  command("STOP,6",CommandPort::UsbConsole);
  assert(!stopSent && !stopError && !bench.stopConfirmed && rosEStop);
  Wire.errors[110]=0;
  command("ESTOP,7,1",CommandPort::UsbConsole);
  assert(stopSent && !stopError && bench.stopConfirmed && rosEStop);
  command("STOP,8",CommandPort::UsbConsole);
  assert(strstr(usbPendingReply,"STOP_ACK") && !strcmp(rosFault,"MKE_NOT_FOUND_0X40"));
  assert(!strcmp(bench.state,"FAULT"));
  // Shared P-only path isolates the selected wheel and restores RAM on every exit.
  for(int selected : {0,1}) for(int scenario=0;scenario<9;++scenario) {
    fresh();control.wheel[selected].minimum=30;control.wheel[selected].maximum=90;control.wheel[selected].ki=12;
    const WheelConfig before=control.wheel[selected], inactive=control.wheel[1-selected];
    const int cap=selected?45:50, ff=selected?40:35;
    command("ESTOP,1,0",CommandPort::PiUart);
    assert(command(selected?"BENCH,2,R,45,3000,RIGHT_P_ONLY010":"BENCH,2,L,50,3000,LEFT_P_ONLY010",CommandPort::PiUart));
    assert(pTrialOverride && pTrialSide==selected && control.wheel[selected].minimum==ff && control.wheel[selected].maximum==cap && control.wheel[selected].kv==0);
    for(int age=50;age<=3000 && bench.active;age+=50) {
      hostMs=1000+age;
      if(scenario!=1 && !(scenario==2 && age>=300)) {
        const int amount=scenario==3 && age==300?100:23;
        if(selected)rawR-=amount;else rawL+=amount;
      }
      if(scenario!=4)command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      if(scenario==5 && age==300)command("ESTOP,4,1",CommandPort::PiUart);
      if(scenario==6 && age==300)Wire.errors[selected?109:106]=2;
      if(scenario==7 && age==3000)Wire.errors[111]=2;
      if(scenario==8 && age==300)rosFaultStop("EXTERNAL_CRITICAL");
      runRosBench();runRosMotorAndWatchdog();
      assert(mkeLastPwm[1-selected]==0 && std::abs(mkeLastPwm[selected])<=cap);
      if(selected)assert(mkeLastPwm[1]<=0 && commands(106)==0 && commands(107)==0 && commands(108)==0);
      if(scenario==0 && age>200 && age<3000) {
        assert(rosMotionActive && !wheels[selected].overspeedCoast);
        assert(std::fabs((selected?rosRightMps:rosLeftMps)-.10f)<.00001f);
        assert((selected?rosLeftMps:rosRightMps)==0 && bench.ticks>0 && bench.lastMps>0);
      }
    }
    assert(rosEStop && !bench.active && !pTrialOverride && pTrialSide==-1 && stopSent);
    assert(stopError==(scenario==7?2:0));
    assert(control.wheel[selected].minimum==before.minimum && control.wheel[selected].maximum==before.maximum && control.wheel[selected].kv==before.kv);
    assert(control.wheel[selected].ki==before.ki && control.wheel[selected].kp==before.kp && control.wheel[selected].kd==before.kd);
    assert(control.wheel[1-selected].minimum==inactive.minimum && control.wheel[1-selected].maximum==inactive.maximum && control.wheel[1-selected].kv==inactive.kv);
    assert(control.wheel[1-selected].kp==inactive.kp && control.wheel[1-selected].ki==inactive.ki && control.wheel[1-selected].kd==inactive.kd);
    assert(prefs.writes==0 && motorBSign==-1 && pidRightSign==-1);
    if(scenario==0)assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==3000 && !strcmp(rosFault,"NONE"));
    if(scenario==1)assert(!strcmp(rosFault,"PROFILE_NOT_STARTED"));
    if(scenario==2)assert(!strcmp(rosFault,selected?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL"));
    if(scenario==3)assert(!strcmp(rosFault,selected?"RIGHT_OVERSPEED":"LEFT_OVERSPEED"));
    if(scenario==4)assert(!strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    if(scenario==5)assert(!strcmp(bench.state,"ABORTED"));
    if(scenario==6)assert(!strcmp(rosFault,"MKE_I2C_ERROR"));
    if(scenario==7)assert(!strcmp(rosFault,"MKE_STOP_I2C_ERROR"));
    if(scenario==8)assert(!strcmp(rosFault,"EXTERNAL_CRITICAL"));
  }
  for(const char *bad : {"BENCH,2,L,45,3000,RIGHT_P_ONLY010","BENCH,2,R,50,3000,RIGHT_P_ONLY010",
                        "BENCH,2,R,45,4000,RIGHT_P_ONLY010"}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(!command(bad,CommandPort::PiUart));
    assert(!pTrialOverride && !bench.active && commands(106)+commands(107)+commands(108)+commands(109)==0);
  }
  fresh();pidRightSign=1;command("ESTOP,1,0",CommandPort::PiUart);
  assert(!command("BENCH,2,R,45,3000,RIGHT_P_ONLY010",CommandPort::PiUart));
  assert(!pTrialOverride && !bench.active && pidRightSign==1); // Reject; never fix signs automatically.
  // Fixed START50/HOLD35,40 or45: firmware owns phase timing, no stop gap and no NVS writes.
  for(int hold : {35,40,45}) {
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command(hold==35?"BENCH,2,L,50,800,START_HOLD35":hold==40?"BENCH,2,L,50,800,START_HOLD40":"BENCH,2,L,50,800,START_HOLD",CommandPort::PiUart));
  for(int age=50;age<=800;age+=50) {
    hostMs=1000+age;rawL+=20;
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);runRosBench();
    if(age<100)assert(bench.pwm==50 && !bench.holding);
    if(age>=100 && age<650)assert(bench.pwm==hold && mkeLastPwm[0]==hold && bench.holding && !rosEStop);
    if(age==250)assert(commands(110)==1 && commands(109)==0); // Only preflight STOP.
    assert(mkeLastPwm[1]==0);
  }
  assert(bench.startHold && !strcmp(bench.state,"DONE") && rosEStop && bench.stopConfirmed);
  assert(bench.holdStartMs==100 && bench.samplePwm==hold && bench.sampleHold && bench.elapsedMs==650);
  assert(prefs.writes==0 && motorBSign==-1);
  command("GET,4,BENCH_PROFILE",CommandPort::PiUart);
  assert(strstr(rosPendingReply,(std::string("BENCH_PROFILE,4,DONE,HOLD,650,550,")+std::to_string(hold)+",").c_str()));
  }
  for(int hold : {35,40,45}) for(int scenario=0;scenario<6;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    command(hold==35?"BENCH,2,L,50,800,START_HOLD35":hold==40?"BENCH,2,L,50,800,START_HOLD40":"BENCH,2,L,50,800,START_HOLD",CommandPort::PiUart);
    for(int age=50;age<=800 && bench.active;age+=50) {
      hostMs=1000+age;
      if(scenario!=0 && !(scenario==1 && age>=300))rawL+=scenario==2?100:20;
      if(scenario!=3)command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      if(scenario==4 && age==650)Wire.errors[111]=2;
      if(scenario==5 && age==300)command("ESTOP,4,1",CommandPort::PiUart);
      runRosBench();
    }
    assert(rosEStop && !bench.active);
    if(scenario==0)assert(!strcmp(rosFault,"PROFILE_NOT_STARTED"));
    if(scenario==1)assert(!strcmp(rosFault,"PROFILE_HOLD_NO_PROGRESS"));
    if(scenario==2)assert(!strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));
    if(scenario==3)assert(!strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    if(scenario==4)assert(!strcmp(rosFault,"MKE_STOP_I2C_ERROR") && !bench.stopConfirmed);
    if(scenario==5)assert(!strcmp(bench.state,"ABORTED"));
    assert(prefs.writes==0 && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
  }
  for(const char *bad : {"BENCH,2,R,50,800,START_HOLD","BENCH,2,L,60,800,START_HOLD",
                        "BENCH,2,L,50,1000,START_HOLD"}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);assert(!command(bad,CommandPort::PiUart));
    assert(!bench.active && commands(106)==0 && commands(109)==0);
  }
  // STOP-command reference: same START gate, then only STOP packets for550ms.
  for(int scenario=0;scenario<5;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,L,50,800,START_STOP_REF",CommandPort::PiUart));
    int forwardAtTransition=0;
    for(int age=50;age<=650 && bench.active;age+=50) {
      hostMs=1000+age;
      if(age<=100 || (scenario==0 && age<=200))rawL+=20;
      if(scenario==1 && age==150)rawL+=100;
      if(scenario==2 && age==150)Wire.errors[110]=2;
      if(scenario!=3)command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      if(scenario==4 && age==150)command("ESTOP,4,1",CommandPort::PiUart);
      runRosBench();
      if(age==100) {
        forwardAtTransition=commands(106);
        assert(bench.holding && bench.holdPwm==0 && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
      }
      if(age>100)assert(commands(106)==forwardAtTransition);
    }
    assert(rosEStop && !bench.active && prefs.writes==0);
    if(scenario==0) {
      assert(!strcmp(bench.state,"DONE") && !strcmp(rosFault,"NONE"));
      assert(bench.elapsedMs==650 && bench.samplePwm==0 && bench.lastMps==0 && bench.stopConfirmed);
      command("GET,4,BENCH_PROFILE",CommandPort::PiUart);
      assert(strstr(rosPendingReply,"DONE,STOP_REF,650,550,0,"));
    }
    if(scenario==1)assert(!strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));
    if(scenario==2)assert(!strcmp(rosFault,"MKE_I2C_ERROR"));
    if(scenario==3)assert(!strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    if(scenario==4)assert(!strcmp(bench.state,"ABORTED"));
  }
  // A read-only profile query from the non-owner cannot keep motion alive.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  command("BENCH,2,L,50,800,START_HOLD",CommandPort::PiUart);
  assert(mkeLastPwm[0]==50 && mkeLastPwm[1]==0);
  for(int age=50;age<=500;age+=50) {
    hostMs=1000+age;rawL+=20;
    command("GET,3,BENCH_PROFILE",CommandPort::UsbConsole);runRosBench();
  }
  assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
  // Existing protocol cannot measure sustaining via a live BENCH50 -> BENCH45 handoff.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,L,50,800",CommandPort::PiUart));
  hostMs+=50;rawL+=14;runRosBench();
  assert(bench.active && bench.pwm==50 && commands(106)==1);
  assert(!command("BENCH,3,L,45,550",CommandPort::PiUart));
  assert(!bench.active && rosEStop && stopSent && stopError==0);
  assert(!strcmp(rosFault,"PROTOCOL_WHILE_ACTIVE") && commands(106)==1);
  assert(strstr(rosPendingReply,"NACK,3,BENCH_PARAMS_OR_STATE"));
  assert(prefs.writes==0 && motorBSign==-1);
  // Actual RIGHT decoder: negative/positive full cycles, invalid and unchanged AB.
  fresh();countR=0;abR=0;resetEncoderStats(true);
  hostRightAB=1;encoderR5();hostRightAB=3;encoderR4();
  hostRightAB=2;encoderR5();hostRightAB=0;encoderR4();
  assert(countR==-4 && encoderEdges[1].irq[0]==2 && encoderEdges[1].irq[1]==2 && encoderEdges[1].valid==4 && !encoderEdges[1].invalid);
  hostRightAB=2;encoderR4();hostRightAB=3;encoderR5();
  hostRightAB=1;encoderR4();hostRightAB=0;encoderR5();
  assert(countR==0 && encoderEdges[1].valid==8);
  hostRightAB=3;encoderR4();encoderR5(); // 00->11 impossible, then unchanged11.
  assert(encoderEdges[1].invalid==1 && encoderEdges[1].valid==8 && countR==0);
  hostRightAB=1;encoderR4();hostRightAB=3;encoderR4(); // Only A toggles; ticks cancel.
  assert(encoderEdges[1].irq[0]==7 && encoderEdges[1].irq[1]==5 && encoderEdges[1].valid==10 && countR==0);
  for(CommandPort port : {CommandPort::UsbConsole,CommandPort::PiUart}) {
    fresh();rosLastVelocityMs=42;
    assert(command("GET,21,ENC_R_DIAG",port));
    const char *reply=port==CommandPort::UsbConsole?usbPendingReply:rosPendingReply;
    assert(!strcmp(reply,"ENC_R_DIAG,21,7,5,10,1,1,0,1000\n"));
    assert(Wire.packets.empty() && rosEStop && !usbBenchOwner && rosLastVelocityMs==42);
    assert(!strcmp(rosFault,"STARTUP_ESTOP"));
  }
  bench.active=true;rosMotionActive=true;rosEStop=false;
  hostRightAB=2;encoderR5(); // Valid while BENCH is active; no mode gate in ISR.
  assert(countR==-1 && encoderEdges[1].valid==11);
  command("GET,22,ENC_R_DIAG",CommandPort::PiUart);
  assert(bench.active && rosMotionActive && !rosEStop && rosLastVelocityMs==42);
  assert(Wire.packets.empty() && strstr(rosPendingReply,",11,1,1,-1,1000"));
  // Every previous/current AB pair on both wheels, with one locked register read per callback.
  fresh();
  const uint8_t forwardAB[]={2,0,3,1};
  for (bool right : {false,true}) {
    resetEncoderStats(right);
    auto &previous=right?abR:abL;
    auto &inputs=right?hostRightAB:hostLeftAB;
    auto &ticks=right?countR:countL;
    ticks=0;
    const auto reads=hostEncoderReads;
    for (uint8_t from=0;from<4;++from) for (uint8_t to=0;to<4;++to) {
      previous=from;inputs=to;
      const int32_t before=ticks;
      if ((from^to)==1) {if (right) encoderR5();else encoderL7();}
      else {if (right) encoderR4();else encoderL6();}
      const int expected=forwardAB[from]==to?1:forwardAB[to]==from?-1:0;
      assert(ticks==before+expected && previous==to && !hostEncoderLocked);
    }
    assert(hostEncoderReads-reads==16 && ticks==0);
    const auto &state=encoderEdges[right];
    assert(state.irq[0]==12 && state.irq[1]==4 && state.valid==8 && state.invalid==4 && state.same==4);
    for (auto v : state.transition) assert(v==1);
    hostPcntError[right]=right?259:0;hostPcntTicks[right]=right?0:117;
    const char *selector=right?"ENC_R_AB":"ENC_L_AB";
    assert(command(std::string("GET,74,")+selector,CommandPort::PiUart));
    const std::string prefix=std::string(selector)+",74,12,4,8,4,4,0,1000,3,"+(right?"259,0,":"0,117,");
    std::string packed;
    for (int i=0;i<16;++i) packed+="00000001";
    assert(rosPendingReply==prefix+packed+"\n");
  }
  assert(command("GET,75,ENC_L_DIAG",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"ENC_L_DIAG,75,12,4,8,4,4,0,1000\n"));
  assert(Wire.packets.empty() && rosEStop && !usbBenchOwner);
  auto &wide=encoderEdges[0];
  wide.irq[0]=wide.irq[1]=wide.valid=wide.invalid=wide.same=UINT32_MAX;
  for (auto &edge : wide.transition) edge=UINT32_MAX;
  hostMs=UINT32_MAX;countL=INT32_MIN;hostPcntTicks[0]=hostPcntError[0]=INT32_MIN;
  assert(command("GET,4294967295,ENC_L_AB",CommandPort::PiUart));
  assert(strlen(rosPendingReply)==253 && rosPendingReply[252]=='\n');
  resetEncoderStats(false);countL=0;hostPcntTicks[0]=hostPcntError[0]=0;
  // Hardware-capture transport, bounded recording and exclusion from motor control.
  fresh();
  const char *capture="ENC_CAPTURE,81,START,R,100";
  assert(!command(capture,CommandPort::PiUart) && strstr(rosPendingReply,"ENC_CAPTURE_REQUIRES_STOP"));
  rosMotionActive=true;rosEStop=false;
  assert(!command(capture,CommandPort::PiUart) && rosMotionActive && !rosEStop && Wire.packets.empty());
  rosMotionActive=false;rosEStop=true;stopSent=true;stopError=4;
  assert(!command(capture,CommandPort::PiUart) && hostCaptureStarts==0);
  stopError=0;
  assert(!command("ENC_CAPTURE,81,START,R,3001",CommandPort::PiUart));
  assert(command(capture,CommandPort::UsbConsole) && !strcmp(usbPendingReply,"ENC_CAPTURE,81,ACK\n"));
  stopEncoderCaptureHardware(true); encCapture.active=false; hostCaptureStarts=0; hostCaptureStops=0;
  hostCaptureError=259;
  assert(!command(capture,CommandPort::PiUart) && strstr(rosPendingReply,"ENC_CAPTURE_HW"));
  hostCaptureError=0;countR=10;hostPcntError[1]=0;hostPcntTicks[1]=12;hostRightAB=0;
  assert(command(capture,CommandPort::PiUart) && !strcmp(rosPendingReply,"ENC_CAPTURE,81,ACK\n"));
  assert(!command("ESTOP,82,0",CommandPort::PiUart) && rosEStop && encCapture.active);
  assert(!command(capture,CommandPort::PiUart) && strstr(rosPendingReply,"ENC_CAPTURE_BUSY"));
  recordEncoderCapture(false,0,true,1); // Other side does not enter the buffer.
  recordEncoderCapture(true,0,true,UINT32_MAX);recordEncoderCapture(true,1,true,1);
  assert(!command("GET,85,ENC_CAPTURE,0",CommandPort::PiUart));
  hostMs+=100;countR+=2;hostPcntTicks[1]+=2;hostRightAB=3;
  recordEncoderCapture(true,0,false,2); // Exact deadline is outside the capture window.
  serviceEncoderCapture();
  assert(!encCapture.active && !strcmp(encCapture.state,"DONE") && hostCaptureStops==1);
  assert(command("GET,86,ENC_CAPTURE",CommandPort::PiUart));
  assert(strstr(rosPendingReply,",META,1,81,DONE,R,100,100000,80000000,0,3,2,0,10,12,12,14,0,0,0"));
  assert(command("GET,87,ENC_CAPTURE,0",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"ENC_CAPTURE,87,ROW,81,0,4294967295,0,1,1,1,1\n"));
  assert(Wire.packets.empty() && !strcmp(rosFault,"STARTUP_ESTOP"));
  assert(command("ENC_CAPTURE,88,START,L,3000",CommandPort::PiUart));
  for (unsigned i=0;i<ENC_CAPTURE_CAPACITY+1;++i) recordEncoderCapture(false,i%2,i%2,i);
  serviceEncoderCapture();
  assert(!strcmp(encCapture.state,"OVERFLOW") && encCapture.count==ENC_CAPTURE_CAPACITY && encCapture.dropped==1);
  assert(hostCaptureStops==2 && Wire.packets.empty() && rosEStop);
  assert(command("ENC_CAPTURE,89,START,L,100",CommandPort::PiUart));
  assert(command("STOP,90",CommandPort::PiUart));
  assert(!encCapture.active && !strcmp(encCapture.state,"ABORTED") && hostCaptureStops==3);
  assert(stopSent && !stopError && rosEStop && !commands(106) && !commands(109));
  // Independent PCNT edge counts use the same bounded session as the ISR/x4 snapshots.
  fresh();stopSent=true;
  assert(command("GET,91,ENC_EDGE_COUNTS",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"ENC_EDGE_COUNTS,91,1,0,NONE,0,0,0,0,0,0,0,0,0\n"));
  assert(!command("ENC_CAPTURE,92,COUNT,L,100,BOTH",CommandPort::PiUart));
  assert(!command("ENC_CAPTURE,92,COUNT,R,100,HIGH",CommandPort::PiUart));
  const auto mcpwmStarts=hostCaptureStarts, mcpwmStops=hostCaptureStops;
  auto &rightStats=encoderEdges[1];
  int trial=0;
  for (const char *mode : {"BOTH","RISE","FALL"}) {
    hostEdges[0]=5;hostEdges[1]=7;countR=0;hostPcntTicks[1]=0;
    rightStats.irq[0]=UINT32_MAX-200;rightStats.irq[1]=0;
    rightStats.valid=0;rightStats.invalid=0;rightStats.same=0;
    std::string start=std::string("ENC_CAPTURE,92,COUNT,R,100,")+mode;
    assert(command(start,CommandPort::PiUart) && encCapture.active);
    assert(hostEdgeMode==(trial==0?EncoderEdgeMode::BOTH:trial==1?EncoderEdgeMode::RISE:EncoderEdgeMode::FALL));
    assert(!command("GET,93,ENC_EDGE_COUNTS",CommandPort::PiUart));
    assert(!command("ESTOP,94,0",CommandPort::PiUart) && rosEStop);
    recordEncoderCapture(true,0,true,5);
    rightStats.irq[0]=rightStats.irq[0]+407;rightStats.irq[1]=384;
    rightStats.valid=441;rightStats.invalid=139;rightStats.same=211;
    hostEdges[0]+=420;hostEdges[1]+=390;countR=-399;hostPcntTicks[1]=-341;
    if (trial==2) hostEdgeReadError[1]=259;
    hostMs+=100;serviceEncoderCapture();
    assert(!encCapture.active && encCapture.count==0 && !strcmp(encCapture.state,"DONE"));
    assert(command("GET,95,ENC_CAPTURE",CommandPort::PiUart));
    assert(strstr(rosPendingReply,",DONE,R,100,100000,0,") && strstr(rosPendingReply,",0,-399,0,-341,0,0,0"));
    assert(command("GET,96,ENC_EDGE_COUNTS",CommandPort::PiUart));
    const auto expected=std::string("ENC_EDGE_COUNTS,96,1,92,")+mode+",407,384,441,139,211,420,390,0,"+
      (trial==2?"259\n":"0\n");
    assert(rosPendingReply==expected);
    ++trial;
  }
  assert(hostEdgeStarts==3 && hostEdgeStops==3 && hostCaptureStarts==mcpwmStarts && hostCaptureStops==mcpwmStops);
  assert(rosEStop && Wire.packets.empty());
  hostEdgeReadError[1]=0;resetEncoderStats(true);countR=0;hostPcntTicks[1]=0;
  // Idle rejection is a NACK, not a fault, and retains the last rejection diagnostics.
  fresh(); Serial1.input="BENCH,33,L,999,800\n";pollRosSerial();
  assert(rosEStop && !strcmp(rosFault,"STARTUP_ESTOP"));
  assert(strstr(rosPendingReply,"NACK,33,BENCH_PARAMS_OR_STATE"));
  assert(lastRejectSeq==33);
  command("GET,34,DIAG",CommandPort::PiUart);
  assert(strstr(rosPendingReply,"DIAG,34,33,BENCH_PARAMS_OR_STATE"));
  fresh();rosMotionActive=true;rosEStop=false;strcpy(rosFault,"NONE");
  command("GET,2,UNKNOWN",CommandPort::PiUart);
  assert(rosMotionActive && !rosEStop && !strcmp(rosFault,"NONE"));
  assert(strstr(rosPendingReply,"NACK,2,GET_SELECTOR"));
  // Multiple queued responses are retained in order; overload/blocked TX are observable.
  fresh();commandPort=CommandPort::PiUart;rosReplyQueued=false;
  queueRosReply("ONE\n");queueRosReply("TWO\n");queueRosReply("THREE\n");
  assert(!strcmp(rosPendingReply,"ONE\n") && piBacklog.count==2);
  promoteReply(piBacklog,rosPendingReply,rosReplyQueued);assert(!strcmp(rosPendingReply,"TWO\n"));
  hostMs+=500;uint32_t previous=replyTimeouts;checkReplyTimeout(CommandPort::PiUart);
  assert(replyTimeouts==previous+1 && !strcmp(rosFault,"STARTUP_ESTOP"));
  fresh();commandPort=CommandPort::PiUart;rosReplyQueued=false;queueRosReply("WAIT\n");
  rosMotionActive=true;rosEStop=false;hostMs+=500;checkReplyTimeout(CommandPort::PiUart);
  assert(rosEStop && !strcmp(rosFault,"TX_TIMEOUT"));
  fresh();commandPort=CommandPort::UsbConsole;usbReplyQueued=false;Serial.output.clear();
  queueRosReply("FIRST-LONG\n");queueRosReply("SECOND\n");queueRosReply("THIRD\n");
  for(int n=0;n<30;++n) serviceUsbTx();
  assert(!usbReplyQueued && Serial.output=="FIRST-LONG\nSECOND\nTHIRD\n");
  fresh();commandPort=CommandPort::PiUart;rosReplyQueued=false;
  previous=replyDrops;
  for(int n=0;n<12;++n)queueRosReply("REPLY\n");
  assert(replyDrops==previous+3 && !strcmp(rosFault,"STARTUP_ESTOP"));
  // Logical BENCH LEFT/RIGHT: same speed window, sign normalization and two-channel STOP.
  for(int side=0;side<2;++side) for(int errorChannel : {-1,110,111}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command(side?"BENCH,2,R,60,800":"BENCH,2,L,60,800",CommandPort::PiUart));
    if(errorChannel>=0)Wire.errors[errorChannel]=2;
    hostMs+=50;if(side)rawR-=75;else rawL+=75;
    runRosBench();
    assert(rosEStop && !bench.active && !strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));
    assert(bench.benchDelta==75 && bench.benchDtMs==50 && bench.lastMps>.30f);
    assert(bench.benchFilteredMps<bench.lastMps && bench.ticks==75);
    assert(commands(110)>=2 && commands(111)>=2 && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
    assert(stopSent && stopError==(errorChannel<0?0:2));
    assert(bench.stopConfirmed==(errorChannel<0));
    const int drives=commands(106)+commands(107)+commands(108)+commands(109);
    hostMs+=50;runRosBench();
    assert(drives==commands(106)+commands(107)+commands(108)+commands(109));
    command("GET,3,BENCH_TRACE",CommandPort::PiUart);
    assert(strstr(rosPendingReply,"0.30000,BENCH_SPEED_OR_DIRECTION,0,0,1,"));
    command("ESTOP,4,1",CommandPort::PiUart);
    assert(!strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION") && motorBSign==-1);
  }
  for(int side=0;side<2;++side) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    command(side?"BENCH,2,R,60,800":"BENCH,2,L,60,800",CommandPort::PiUart);
    for(int age=50;age<=800;age+=50) {
      hostMs=1000+age;if(side)rawR-=14;else rawL+=14;
      command("GET,3,BENCH",CommandPort::PiUart);runRosBench();
    }
    assert(rosEStop && bench.stopConfirmed && !strcmp(bench.state,"DONE"));
    assert(!strcmp(rosFault,"NONE") && motorBSign==-1);
  }
  // Reproduce late MKE power: fresh VIN succeeds but the cached boot probe is false.
  fresh();mkeOK=false;command("GET,1,VIN",CommandPort::PiUart);
  assert(!mkeOK && strstr(rosPendingReply,"12.000,1,0"));
  Serial1.input="ESTOP,2,0\n";pollRosSerial();
  assert(mkeOK && !rosEStop && !strcmp(rosFault,"NONE") && !rosMotionActive);
  assert(commands(106)+commands(107)+commands(108)+commands(109)==0);
  assert(command("BENCH,3,L,60,800",CommandPort::PiUart));
  for(int age=50;age<=800;age+=50) {
    hostMs=1000+age;rawL+=8;command("GET,4,BENCH",CommandPort::PiUart);runRosBench();
  }
  assert(rosEStop && !bench.active && !strcmp(bench.state,"DONE"));
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  command("BENCH,2,R,60,800",CommandPort::PiUart);
  hostMs+=50;runRosBench();hostMs+=450;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
  fresh();take();command("BENCH,1,L,60,800");
  hostMs+=400;command("GET,2,BENCH",CommandPort::PiUart); // Non-owner cannot refresh the lease.
  hostMs+=100;runRosBench();assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
  for(int scenario=0;scenario<5;++scenario) {
    fresh();
    const char *expected=nullptr;
    if(scenario==0) {mkeOK=false;Wire.probeError=2;expected="MKE_NOT_FOUND_0X40";}
    if(scenario==1) {Wire.errors[111]=2;expected="MKE_STOP_I2C_ERROR";}
    if(scenario==2) {Wire.errors[112]=2;expected="MKE_I2C_ERROR";}
    if(scenario==3) {Wire.vin=7000;expected="MOTOR_VIN_OUT_OF_RANGE";}
    if(scenario==4) {strcpy(rosFault,"RIGHT_WHEEL_STALL");expected="RIGHT_WHEEL_STALL";}
    Serial1.input="ESTOP,1,0\n";pollRosSerial();
    assert(rosEStop && !strcmp(rosFault,expected) && !rosMotionActive);
    assert(commands(106)+commands(107)+commands(108)+commands(109)==0);
    Wire=TwoWire{};Serial1.input="ESTOP,2,0\n";pollRosSerial();
    assert(rosEStop && !strcmp(rosFault,expected));
  }
  // GET VIN performs a fresh read even at startup/E-stop, without changing control state.
  for (CommandPort port : {CommandPort::UsbConsole, CommandPort::PiUart}) {
    for (uint32_t mv : {0u, 7999u, 8000u, 12000u, 12900u, 12901u}) {
      fresh(); rosVin=9.0f; mkeLastError=3; rosLastVelocityMs=42;
      Wire.vin=mv; mkeOK=false; // A stale boot probe must not suppress the fresh read.
      assert(command("GET,17,VIN",port));
      const char *reply=port==CommandPort::UsbConsole?usbPendingReply:rosPendingReply;
      char expected[64];
      snprintf(expected,sizeof(expected),"VIN,17,%.3f,%d,0\n",mv/1000.0,
               (int)(mv>=8000 && mv<=12900));
      assert(!strcmp(reply,expected));
      assert(Wire.packets.size()==1 && Wire.packets[0]==
             std::vector<uint8_t>({0x40,5,112,0,0,0,0}));
      assert(Wire.estopOnLastVin && rosEStop && !rosMotionActive && !bench.active);
      assert(!usbBenchOwner && !mkeOK && motorBSign==-1);
      assert(rosVin==9.0f && mkeLastError==3 && rosLastVelocityMs==42);
      assert(!strcmp(rosFault,"STARTUP_ESTOP"));
    }
  }
  for (int error : {2,5}) {
    fresh(); rosVin=12.0f;
    if(error==2) Wire.errors[112]=2; else Wire.rxLength=3;
    assert(command("GET,18,VIN"));
    assert(!strcmp(usbPendingReply,error==2?"VIN,18,0.000,0,2\n":"VIN,18,0.000,0,5\n"));
    assert(rosVin==12.0f && rosEStop && !rosMotionActive && Wire.packets.size()==1);
    Wire.errors[112]=0; Wire.rxLength=4; Wire.vin=11500;
    command("GET,19,VIN"); assert(!strcmp(usbPendingReply,"VIN,19,11.500,1,0\n"));
  }
  fresh(); assert(!command("GET,20,VIN,EXTRA") && Wire.packets.empty());
  // Reported startup denial: no MKE ACK, not evidence that Pi is connected.
  fresh();mkeOK=false;Wire.probeError=2;
  command("USB,1,STATUS");assert(strstr(usbPendingReply,"MKE_0,MOTION_0,BENCH_0"));
  command("USB,2,TAKE");
  assert(!usbBenchOwner && rosEStop && !strcmp(rosFault,"STARTUP_ESTOP"));
  assert(strstr(usbPendingReply,"REJECT_DRIVER,MKE_NOT_FOUND_0X40"));
  assert(commands(106)+commands(107)+commands(108)+commands(109)==0);
  // Explicit TAKE recovers a late-powered module, but only STOP commands are issued.
  Wire.probeError=0;command("USB,3,TAKE");
  assert(usbBenchOwner && mkeOK && rosEStop && !rosMotionActive && !bench.active);
  assert(strstr(usbPendingReply,"TAKEN") && commands(110)==1 && commands(111)==1);
  assert(commands(106)+commands(107)+commands(108)+commands(109)==0);
  fresh();Wire.errors[111]=2;command("USB,1,TAKE");
  assert(!usbBenchOwner && rosEStop && strstr(usbPendingReply,"REJECT_DRIVER,STOP_I2C_ERROR"));
  assert(!strcmp(rosFault,"MKE_STOP_I2C_ERROR"));
  Wire.errors[111]=0;command("USB,2,TAKE");
  assert(!usbBenchOwner && strstr(usbPendingReply,"REJECT_FAULT,MKE_STOP_I2C_ERROR"));
  fresh();rosEStop=false;command("USB,1,TAKE");assert(!usbBenchOwner && strstr(usbPendingReply,"REJECT_ESTOP"));
  fresh();rosMotionActive=true;command("USB,1,TAKE");assert(!usbBenchOwner && strstr(usbPendingReply,"REJECT_PI_ACTIVE"));
  fresh();bench.active=true;command("USB,1,TAKE");assert(!usbBenchOwner && strstr(usbPendingReply,"REJECT_BUSY"));
  // Reproduce the reported IDLE/STARTUP_ESTOP/VIN0 with a partial Pi line.
  fresh(); take(); rosLineUsed = 1;
  assert(command("MOTOR_DIAG,2,B,CW,55,400"));
  assert(strstr(usbPendingReply, "MOTOR_DIAG_REJECTED,REJECT_PI_ACTIVE,UART_PARTIAL_LINE"));
  assert(rosEStop && !bench.active && rosVin == 0 && !strcmp(rosFault,"STARTUP_ESTOP"));
  assert(commands(112) == 0 && commands(108)+commands(109) == 0);
  fresh(); start("CW",55,400);
  for (int age = 50; age <= 400; age += 50) {
    hostMs = 1000 + age; command("GET,3,MOTOR_DIAG"); runRosBench();
  }
  assertStopped("DONE", "NONE");
  for (int scenario = 0; scenario < 13; ++scenario) {
    fresh(); take();
    const char *expected = nullptr;
    switch (scenario) {
      case 0: usbBenchOwner = false; expected = "REJECT_OWNER,USB_TAKE_REQUIRED"; break;
      case 1: rosEStop = false; expected = "REJECT_ESTOP,LATCH_REQUIRED"; break;
      case 2: rosMotionActive = true; expected = "REJECT_PI_ACTIVE,ROS_MOTION"; break;
      case 3: bench.active = true; expected = "REJECT_BUSY,BENCH_ACTIVE"; break;
      case 4: mkeOK = false; expected = "REJECT_DRIVER,MKE_NOT_READY"; break;
      case 5: strcpy(rosFault,"CMD_TIMEOUT_500MS"); expected = "REJECT_FAULT,CMD_TIMEOUT_500MS"; break;
      case 6: lastPiMotorRequestMs = hostMs-499; expected = "REJECT_PI_ACTIVE,PI_RECENT_MOTOR_COMMAND"; break;
      case 7: Serial1.input = "V"; expected = "REJECT_PI_ACTIVE,UART_PARTIAL_LINE"; break;
      case 8: rosLineUsed = 1; expected = "REJECT_PI_ACTIVE,UART_PARTIAL_LINE"; break;
      case 9: rosDiscardLine = true; expected = "REJECT_PI_ACTIVE,UART_DISCARDING_LINE"; break;
      case 10: Wire.vin = 7000; expected = "REJECT_VIN,VIN_OUT_OF_RANGE"; break;
      case 11: Wire.errors[110] = 2; expected = "REJECT_DRIVER,STOP_I2C_ERROR"; break;
      case 12: Wire.errors[112] = 2; expected = "REJECT_DRIVER,VIN_I2C_ERROR"; break;
    }
    assert(command("MOTOR_DIAG,2,B,CW,55,400"));
    assert(strstr(usbPendingReply, expected));
    assert(commands(108)+commands(109) == 0);
    if (scenario != 1) assert(rosEStop);
    if (scenario < 10) assert(commands(112) == 0);
    if (scenario == 10) assert(rosVin == 7.0f && Wire.estopOnLastVin);
  }
  // Exactly500ms of Pi quiescence is allowed; no automatic waiting/retry by the tool.
  fresh(); lastPiMotorRequestMs = hostMs-500; start("CW",55,400);
  fresh(); take(); Wire.errors[108] = 2;
  assert(command("MOTOR_DIAG,2,B,CW,55,400"));
  assert(strstr(usbPendingReply,"REJECT_DRIVER,RUN_I2C_ERROR"));
  assertStopped("FAULT","MKE_I2C_ERROR");
  // All requested PWM/direction combinations: exactly ONE B run packet, duration800.
  for (int pwm : {55,70,85}) for (const char *dir : {"CW","CCW"}) {
    fresh(); start(dir, pwm);
    assert(commands(110) >= 1 && commands(111) >= 1);
    auto packet = Wire.packets.back();
    assert(packet == std::vector<uint8_t>({0x40,5,(uint8_t)(!strcmp(dir,"CW")?108:109),
                                         3,32,0,(uint8_t)pwm}));
    for (int age = 50; age <= 800; age += 50) {
      hostMs = 1000 + age; rawR += !strcmp(dir,"CW") ? 14 : -14;
      if (age % 100 == 0) assert(command("GET,3,MOTOR_DIAG"));
      runRosBench(); runRosMotorAndWatchdog();
      assert(commands(108) + commands(109) == 1);
    }
    assertStopped("DONE", "NONE");
    assert(bench.ticks == (!strcmp(dir,"CW") ? 224 : -224));
    assert(bench.elapsedMs == 800 && motorBSign == -1);
    assert(command("GET,4,MOTOR_DIAG"));
    assert(strstr(usbPendingReply, ",STOP_ACK,1,NONE"));
  }
  for (const char *bad : {"MOTOR_DIAG,1,B,CW,90,800", "MOTOR_DIAG,1,B,CW,55,801",
       "MOTOR_DIAG,1,A,CW,55,800", "MOTOR_DIAG,1,B,FORWARD,55,800",
       "MOTOR_DIAG,1,B,CW,55,0", "MOTOR_DIAG,1,B,CW,55,800,extra"}) {
    fresh(); take(); assert(command(bad));
    assert(!bench.active && rosEStop && commands(108)+commands(109) == 0);
    assert(strstr(usbPendingReply,"MOTOR_DIAG_REJECTED,REJECT_ARGUMENTS,"));
  }
  fresh(); assert(command("MOTOR_DIAG,1,B,CW,55,800")); assert(!bench.active);
  fresh(); assert(command("MOTOR_DIAG,1,B,CW,55,800", CommandPort::PiUart)); assert(!bench.active);
  fresh(); start(); assert(command("MOTOR_DIAG,3,B,CCW,85,800"));
  assert(commands(108)+commands(109) == 1); // rejected while already active
  hostMs += 500; runRosBench(); assertStopped("FAULT", "MOTOR_DIAG_USB_TIMEOUT");
  fresh(); start(); hostMs += 800; runRosBench(); // stalled main loop cannot report success
  assertStopped("FAULT", "MOTOR_DIAG_USB_TIMEOUT");
  fresh(); start(); hostMs += 50; rawR = 70; runRosBench();
  assertStopped("FAULT", "MOTOR_DIAG_OVERSPEED");
  fresh(); start(); Wire.vin = 7000; hostMs += 50; runRosBench();
  assertStopped("FAULT", "MOTOR_VIN_OUT_OF_RANGE");
  fresh(); take(); Wire.vin = 13000; assert(command("MOTOR_DIAG,1,B,CW,55,800"));
  assert(rosEStop && !bench.active && commands(108)+commands(109) == 0);
  fresh(); start(); Wire.errors[112] = 2; hostMs += 50; runRosBench();
  assertStopped("FAULT", "MKE_I2C_ERROR"); assert(bench.i2cError == 2);
  fresh(); start(); Wire.rxLength = 3; hostMs += 50; runRosBench();
  assertStopped("FAULT", "MKE_I2C_ERROR"); assert(bench.i2cError == 5);
  fresh(); start(); Wire.errors[111] = 2;
  for (int age = 50; age <= 800; age += 50) {
    hostMs = 1000 + age; assert(command("GET,3,MOTOR_DIAG")); runRosBench();
  }
  assert(rosEStop && !bench.active && !bench.stopConfirmed && bench.i2cError == 2);
  assert(!strcmp(bench.state,"FAULT") && !strcmp(rosFault,"MKE_STOP_I2C_ERROR"));
  for (const char *stop : {"STOP,1", "ESTOP,1,1", "USB,1,RELEASE"}) {
    fresh(); start(); hostMs += 100; rawR = -17; assert(command(stop));
    assertStopped("ABORTED", "NONE"); assert(bench.ticks == -17 && bench.elapsedMs == 100);
  }
  fresh(); take(); Wire.errors[110] = 2;
  assert(command("USB,1,RELEASE"));
  assert(usbBenchOwner && !strcmp(rosFault, "MKE_STOP_I2C_ERROR"));
  assert(strstr(usbPendingReply, "DENIED_STOP_ERROR,RELEASE_FAILED") != nullptr);
  Wire.errors.clear();
  for (const char *pi : {"VEL,1,.06,.06", "BENCH,1,L,70,800", "ESTOP,1,0"}) {
    fresh(); start(); assert(command(pi, CommandPort::PiUart));
    assertStopped("FAULT", "MOTOR_DIAG_PI_CONFLICT");
  }
  fresh(); assert(!command("VEL,1,.06,.06", CommandPort::PiUart)); take();
  assert(command("MOTOR_DIAG,1,B,CW,55,800")); assert(!bench.active);
  fresh(); start(); hostMs += 450;
  assert(command("GET,1,MOTOR_DIAG", CommandPort::PiUart));
  hostMs += 50; runRosBench(); assertStopped("FAULT", "MOTOR_DIAG_USB_TIMEOUT");
  // The old wheel BENCH retains refresh160ms and the B sign inversion.
  fresh(); take(); assert(command("BENCH,1,R,70,800"));
  for (int age : {50,100}) { hostMs = 1000 + age; runRosBench(); }
  assert(!bench.directB && commands(108) == 0 && commands(109) == 2);

  // Unplugged RX noise is neither a motor command nor an indefinite ownership lock.
  fresh(); Serial1.input = "xyz?"; Serial1.input += char(0xff); Serial1.input += char(0); Serial1.input += "\n";
  pollRosSerial(); assert(rosLineUsed == 0 && !rosDiscardLine && rosEStop);
  assert(!strcmp(rosFault,"STARTUP_ESTOP")); take();
  Serial1.input = "?xx\n"; assert(command("MOTOR_DIAG,2,B,CW,55,400")); assert(bench.active);
  fresh(); take(); Serial1.input = "V"; pollRosSerial(); assert(rosLineUsed == 1);
  hostMs += 99; command("MOTOR_DIAG,2,B,CW,55,400"); assert(!bench.active);
  assert(strstr(usbPendingReply,"UART_PARTIAL_LINE"));
  hostMs += 1; command("MOTOR_DIAG,3,B,CW,55,400"); assert(bench.active);
  assert(commands(108)+commands(109) == 1);
  // Even a plausible fragment drip-fed faster than100ms expires after250ms total.
  fresh(); take(); Serial1.input = "VEL,"; pollRosSerial();
  for (int age : {90,180,249}) { hostMs = 1000+age; Serial1.input = "1"; pollRosSerial(); }
  assert(rosLineUsed > 0); hostMs = 1250;
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(bench.active);
  // An expired discard state also recovers after an idle gap.
  fresh(); take(); rosDiscardLine = true; hostMs += 100;
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(bench.active && !rosDiscardLine);
  // Discarded partial payload cannot be interpreted as a new velocity command.
  fresh(); take(); Serial1.input = "VEL,1,"; pollRosSerial(); hostMs += 100; pollRosSerial();
  Serial1.input = ".06,.06\n"; pollRosSerial(); assert(!lastPiMotorRequestMs && rosLineUsed == 0);
  // Queued real Pi commands are parsed before the USB request, never flushed away.
  fresh(); take(); Serial1.input = "VEL,1,.06,.06\n";
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(!bench.active && rosEStop);
  assert(strstr(usbPendingReply,"PI_RECENT_MOTOR_COMMAND"));
  fresh(); take(); Serial1.input = "GET,3,TEL\n";
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(bench.active);
  assert(strstr(usbPendingReply,"USB,2,MOTOR_DIAG_ACCEPTED"));
  assert(strstr(rosPendingReply,"TEL,3,"));
  fresh(); take(); Serial1.input = "ESTOP,1,0\n";
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(!bench.active && rosEStop);
  assert(strstr(usbPendingReply,"PI_RECENT_MOTOR_COMMAND"));
  // During a USB diagnostic a correctly fragmented Pi VEL still stops immediately.
  fresh(); start(); Serial1.input = "VEL,1,"; pollRosSerial(); hostMs += 20;
  Serial1.input = ".06,.06\n"; pollRosSerial(); assertStopped("FAULT","MOTOR_DIAG_PI_CONFLICT");
  fresh(); start(); Serial1.input = "ESTOP,1,1\n"; pollRosSerial(); assertStopped("ABORTED","NONE");
  fresh(); start(); Serial1.input = "STOP,1\n"; pollRosSerial(); assertStopped("ABORTED","NONE");
  fresh(); start(); Serial1.input = "?!"; Serial1.input += char(0xff); Serial1.input += "\n";
  pollRosSerial(); assert(bench.active && !rosEStop && !strcmp(rosFault,"NONE"));
  // RX flooding stays bounded and blocks starting until all queued bytes are examined.
  fresh(); take(); Serial1.input = std::string(300,'x');
  command("MOTOR_DIAG,2,B,CW,55,400"); assert(!bench.active && Serial1.available() == 44);
  assert(strstr(usbPendingReply,"UART_PENDING_BYTES"));
  command("MOTOR_DIAG,3,B,CW,55,400"); assert(bench.active);
  // Connected ROS operation remains fail-closed on malformed/expired UART frames.
  fresh(); command("ESTOP,1,0",CommandPort::PiUart);
  command("VEL,2,.06,.06",CommandPort::PiUart);
  Serial1.input = "???\n"; pollRosSerial();
  assert(rosEStop && !rosMotionActive && !strcmp(rosFault,"PROTOCOL_WHILE_ACTIVE"));
  // A batch that arms ROS must switch to strict parsing within that same poll.
  fresh(); Serial1.input = "ESTOP,1,0\nVEL,2,.06,.06\n???\n"; pollRosSerial();
  assert(rosEStop && !rosMotionActive && !strcmp(rosFault,"PROTOCOL_WHILE_ACTIVE"));
  fresh(); start(); Serial1.input = "VEL," + std::string(100,'1'); pollRosSerial();
  assertStopped("FAULT","UART_LINE_OVERFLOW");
  fresh(); command("ESTOP,1,0",CommandPort::PiUart);
  command("VEL,2,.06,.06",CommandPort::PiUart);
  Serial1.input = "VEL,3,"; pollRosSerial(); hostMs += 100; pollRosSerial();
  assert(rosEStop && !rosMotionActive && !strcmp(rosFault,"UART_PARTIAL_TIMEOUT"));
  // Both forward and reverse starts must fault on real loss of encoder progress.
  for (bool right : {false,true}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const ControlSettings saved=control;
    const auto nvsWrites=prefs.writes;
    const char *vel=right?"VEL,2,0,-.08":"VEL,2,.08,0";
    const std::string fault=right?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL";
    assert(command(vel,CommandPort::PiUart));
    runRosMotorAndWatchdog();
    for (unsigned age=50; age<=ROS2_STALL_MS+1500 && !rosEStop; age+=50) {
      hostMs=1000+age;
      assert(command(vel,CommandPort::PiUart));
      runRosMotorAndWatchdog();
    }
    assert(rosEStop && !rosMotionActive && fault==rosFault && stopSent && !stopError);
    const int drive=right?108:106;
    const auto drives=commands(drive);
    assert(drives>0 && !commands(right?109:107));
    const std::string ack="FAULT_ACK,3,"+fault;
    assert(command(ack,CommandPort::PiUart) && faultAck.active);
    hostMs+=100;
    ++rawL; // Both encoders must stay quiet, including the inactive wheel.
    serviceFaultAck();
    assert(!faultAck.active && fault==rosFault && strstr(rosPendingReply,"FAULT_ACK_ENCODER_MOVING"));
    rosReplyQueued=false;
    assert(command(ack,CommandPort::PiUart) && faultAck.active);
    hostMs+=250;
    serviceFaultAck();
    assert(!faultAck.active && rosEStop && !strcmp(rosFault,"NONE"));
    const std::string reply="ACK,3,FAULT_ACK,"+fault+",ESTOP_1";
    assert(strstr(rosPendingReply,reply.c_str()) && commands(drive)==drives);
    assert(stopSent && !stopError && !memcmp(&saved,&control,sizeof(saved)) && prefs.writes==nvsWrites);
  }
  // One signed encoder count near the coast threshold must not stop ordinary VEL.
  for (bool turnLeft : {false,true}) {
    for (bool largeExcess : {false,true}) {
      fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
      assert(command(turnLeft?"VEL,2,-.075,.075":"VEL,2,.075,-.075",CommandPort::PiUart));
      runRosMotorAndWatchdog();
      for (int ticks : {18,19,largeExcess?21:19,19}) {
        hostMs+=50;
        rawL+=(turnLeft?-1:1)*ticks*encLSign*pidLeftSign;
        rawR+=(turnLeft?1:-1)*ticks*encRSign*pidRightSign;
        runRosMotorAndWatchdog();
        const bool expectCoast=(largeExcess && hostMs>=1150) || hostMs>=1200;
        assert(wheels[0].overspeedCoast==expectCoast && wheels[1].overspeedCoast==expectCoast);
        if (!largeExcess && hostMs==1200)
          assert(wheels[0].decision==WheelDecision::ENTER_PERSISTENT);
        assert(rosMotionActive && !rosEStop && motorBSign==-1);
        if (expectCoast) assert(mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
        else assert((mkeLastPwm[0]<0)==turnLeft && (mkeLastPwm[1]<0)==turnLeft &&
                    mkeLastPwm[0] && mkeLastPwm[1]);
      }
      assert(command("STOP,3",CommandPort::PiUart) && stopSent && !stopError);
    }
  }
  // Replay a breakaway burst and its decay through normal signed VEL and MKE writes.
  for (int direction : {-1,1}) {
    for (int recoveryTicks : {0,1,12}) {
      fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
      const char *vel=direction>0?"VEL,2,.08,.08":"VEL,2,-.08,-.08";
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      const auto sample=[&](int ticks) {
        hostMs+=51;
        assert(command(vel,CommandPort::PiUart));
        rawL+=direction*ticks*encLSign*pidLeftSign;
        rawR+=direction*ticks*encRSign*pidRightSign;
        runRosMotorAndWatchdog();
      };
      for (int i=0;i<9;++i) sample(0);
      const int before=std::abs(mkeLastPwm[0]);
      assert(before>=53 && before<=56 && mkeLastPwm[0]==direction*before && mkeLastPwm[1]==-direction*before);
      sample(32); // .13674 m/s, recorded RIGHT coast trigger.
      assert(wheels[0].overspeedCoast && wheels[1].overspeedCoast && !mkeLastPwm[0] && !mkeLastPwm[1]);
      const auto &entry=velTrace[9];
      assert(entry.at==hostMs && velTraceTotal==10);
      for (const auto &w : entry.wheel)
        assert(w.decision==WheelDecision::ENTER_RAW && w.coast && w.requested==0 && w.applied==0 && w.i2c==0);
      sample(28); // .11965 m/s, still above the coast entry threshold.
      assert(wheels[0].overspeedCoast && wheels[1].overspeedCoast && !mkeLastPwm[0] && !mkeLastPwm[1]);
      sample(recoveryTicks);
      const int after=std::abs(mkeLastPwm[0]);
      if (recoveryTicks==12) {
        assert(!wheels[0].overspeedCoast && !wheels[1].overspeedCoast && after>0 && after<=6);
        assert(mkeLastPwm[0]==direction*after && mkeLastPwm[1]==-direction*after);
        assert(velTrace[11].wheel[0].decision==WheelDecision::EXIT_ROLLING &&
               velTrace[11].wheel[1].applied==-direction*after);
      } else assert(after<=6 && std::abs(mkeLastPwm[1])<=6);
      assert(command("STOP,3",CommandPort::PiUart));
      assert(stopSent && !stopError && !mkeLastPwm[0] && !mkeLastPwm[1]);
      assert(command("ESTOP,4,1",CommandPort::PiUart) && rosEStop && stopSent);
      assert(command("GET,5,VEL_TRACE,9",CommandPort::PiUart));
      assert(strstr(rosPendingReply,"VEL_TRACE,5,ROW,1,9,") && strstr(rosPendingReply,",1,ENTER_RAW,"));
    }
  }
  // Both wheels retain the last breakaway effort at the PI handoff, using the real VEL path.
  for (int scenario : {0,1}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const char *vel="VEL,2,.08,0";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    for (int i=0;i<3;++i) {
      hostMs+=50;
      if (i==1) rawL+=scenario?0:3;
      if (i==2 && scenario) rawL+=12;
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      assert(!wheels[0].tracking && !wheels[1].tracking);
    }
    for (int i=0;i<(int)(ROS2_STALL_MS/50)+30 && !rosEStop;++i) {
      hostMs+=50;
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      assert(!wheels[0].tracking && !wheels[1].tracking);
    }
    assert(rosEStop && stopSent && !stopError && !strcmp(rosFault,"LEFT_WHEEL_STALL"));
  }
  for (int direction : {-1,1}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const char *vel=direction>0?"VEL,2,.08,.08":"VEL,2,-.08,-.08";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    const int leftTicks[]={0,0,0,0,0,0,1,2,10,24};
    const int rightTicks[]={0,0,0,0,0,1,3,4,12,22};
    for (int i=0;i<10;++i) {
      const auto pwmBefore=std::abs(mkeLastPwm[0]);
      hostMs+=i==5?50:51;
      rawL+=direction*leftTicks[i]; rawR-=direction*rightTicks[i];
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      if (i<8) assert(!wheels[0].tracking && !wheels[1].tracking);
      if (i==8) {
        assert(wheels[0].tracking && wheels[1].tracking);
        assert(wheels[0].decision==WheelDecision::PI_HANDOFF && wheels[1].decision==WheelDecision::PI_HANDOFF);
        assert(mkeLastPwm[0]==direction*pwmBefore && mkeLastPwm[1]==-direction*pwmBefore);
        assert(wheels[0].integral==0 && wheels[1].integral==0);
      }
      if (i==9) assert(wheels[0].overspeedCoast && wheels[1].overspeedCoast && !mkeLastPwm[0] && !mkeLastPwm[1]);
    }
    assert(command("STOP,3",CommandPort::PiUart));
    assert(stopSent && !stopError && !wheels[0].tracking && !wheels[1].tracking);
  }
  // Recovery retains PI when rolling, or clears its offset after two near-stop samples.
  for (int direction : {-1,1}) for (bool moving : {false,true}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const char *vel=direction>0?"VEL,2,.08,0":"VEL,2,-.08,0";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    const auto sample=[&](int ticks, const char *target) {
      hostMs+=50; rawL+=direction*ticks;
      assert(command(target,CommandPort::PiUart));runRosMotorAndWatchdog();
    };
    for (int i=0;i<9;++i) sample(0,vel);
    sample(13,vel);sample(13,vel);
    const float handoffPwm=std::fabs(wheels[0].output);
    for (int i=0;i<12;++i) sample(13,vel);
    assert(wheels[0].tracking && wheels[0].integral>0 && std::fabs(wheels[0].output)>handoffPwm);
    const auto driveSince=wheels[0].driveSince;
    const auto offset=wheels[0].trackingFfOffset;
    sample(32,vel);
    assert(wheels[0].overspeedCoast && !mkeLastPwm[0] && wheels[0].integral==0);
    if (moving) {
      sample(10,vel);
      assert(wheels[0].tracking && !wheels[0].recovering && !wheels[0].overspeedCoast &&
             wheels[0].decision==WheelDecision::EXIT_ROLLING && wheels[0].trackingFfOffset==offset);
      assert(mkeLastPwm[0]==6*direction && wheels[0].driveSince==driveSince);
      sample(8, direction>0?"VEL,3,-.08,0":"VEL,3,.08,0");
      assert(wheels[0].reversing && !wheels[0].tracking && !wheels[0].recovering && !mkeLastPwm[0]);
    } else {
      const auto lastProgress=wheels[0].progressSince;
      sample(0,vel);
      assert(wheels[0].recovering && wheels[0].decision==WheelDecision::RECOVERY_WAIT && !mkeLastPwm[0]);
      bool confirmedOnce=false;
      for (int i=0;i<12 && wheels[0].recovering;++i) {
        sample(0,vel);
        assert(wheels[0].driveSince==driveSince && wheels[0].progressSince==lastProgress);
        if (wheels[0].nearStopSamples==1) {
          confirmedOnce=true;
          assert(wheels[0].recovering && !mkeLastPwm[0]);
        }
      }
      assert(confirmedOnce && !wheels[0].tracking && !wheels[0].recovering && wheels[0].trackingFfOffset==0 &&
             wheels[0].decision==WheelDecision::RECOVERY_STARTUP && mkeLastPwm[0]==6*direction);
      sample(0,vel);
      assert(mkeLastPwm[0]==12*direction && !wheels[0].tracking);
      while (hostMs-lastProgress<=ROS2_STALL_MS+50 && !rosEStop) sample(0,vel);
      assert(rosEStop && hostMs-lastProgress==ROS2_STALL_MS+50 && !strcmp(rosFault,"LEFT_WHEEL_STALL"));
    }
    assert(command("STOP,4",CommandPort::PiUart) && stopSent && !stopError);
  }
  // Opt-in signed wheel output, estimated feed-forward, leases, final STOP and RAM isolation.
  for (int centi : {8,10}) for (int scenario=0;scenario<6;++scenario) {
    fresh();
    const auto saved=control;const auto nvsWrites=prefs.writes;
    const char *armCmd=centi==8?"ESTOP,1,0,PI08":"ESTOP,1,0,PI10";
    const char *vel=centi==8?"VEL,2,.08,.08":"VEL,2,.10,.10";
    assert(command(armCmd,CommandPort::PiUart) && ramPi.enabled && !rosEStop);
    assert(command("GET,3,RAM_PI_TRACE",CommandPort::PiUart) && strstr(rosPendingReply,",META,READY,"));
    if(scenario==1) {
      hostMs+=500;runRosMotorAndWatchdog();
      assert(rosEStop && !ramPi.enabled && !strcmp(ramPi.fault,"CMD_TIMEOUT_500MS") && !commands(106));
      continue;
    }
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    const auto began=rosMotionStartMs;
    bool tracked=false;
    bool handoff[2]={};
    while (ramPi.enabled && hostMs-began<5150) {
      hostMs+=50;
      if (hostMs-began>=450) {rawL+=centi==8?17:23;rawR-=centi==8?19:23;}
      const float prior[]={wheels[0].output,wheels[1].output};
      if(scenario==2 && hostMs-began==150) Wire.errors[106]=2;
      if(scenario==3 && hostMs-began==150) command("VEL,4,-.08,-.08",CommandPort::PiUart);
      if(scenario==4 && hostMs-began==200) command("ESTOP,4,1",CommandPort::PiUart);
      if(scenario==5 && hostMs-began==4950) Wire.errors[111]=2;
      if(ramPi.enabled) assert(command(vel,CommandPort::PiUart));
      runRosMotorAndWatchdog();
      if (ramPi.enabled) for (int i=0;i<2;++i) if (wheels[i].decision==WheelDecision::PI_HANDOFF) {
        handoff[i]=true;
        assert(std::abs(mkeLastPwm[i])>0 && std::fabs(wheels[i].output)<=std::fabs(prior[i]));
        assert(std::fabs(wheels[i].output-prior[i])<=6.01f && std::fabs(wheels[i].integral)<=RAM_PI_CAP[i]);
      }
      if(ramPi.enabled && hostMs-began>=800) {
        tracked=true;
        assert(wheels[0].tracking && wheels[1].tracking && mkeLastPwm[0]>0 && mkeLastPwm[1]<0);
        for(int i=0;i<2;++i) {
          const float estimate=centi==8?(i?36:33):RAM_PI_FF_SLOPE[i]*centi*.01f;
          assert(std::abs(wheels[i].feedforwardPwm-estimate)<.01f);
        }
      }
    }
    const char *faults[]={"NONE","CMD_TIMEOUT_500MS","MKE_I2C_ERROR","RAM_PI_TARGET","NONE","MKE_STOP_I2C_ERROR"};
    assert(rosEStop && !ramPi.enabled && !rosMotionActive && !strcmp(ramPi.fault,faults[scenario]));
    assert(ramPi.stopAck==(scenario!=5) && ramPi.done==(scenario==0 || scenario==5));
    assert(!memcmp(&saved,&control,sizeof(saved)) && nvsWrites==prefs.writes && motorBSign==-1);
    if(scenario==0) {
      assert(tracked && handoff[0] && handoff[1] && ramPi.stopMs-began==4950 && velTraceTotal==98);
      const auto &l=velTrace[97].wheel[0], &r=velTrace[97].wheel[1];
      if (centi==8) assert(l.filtered>=.072f && r.filtered<=.088f && std::abs(r.filtered-l.filtered)<.01f);
      assert(command("GET,5,RAM_PI_TRACE,97",CommandPort::PiUart));
      assert(strstr(rosPendingReply,",ROW,1,97,") && strstr(rosPendingReply,",FEEDBACK,"));
    }
    const int stoppedDrives=commands(106)+commands(109);
    assert(!command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(commands(106)+commands(109)==stoppedDrives);
    for(size_t n=0;n<Wire.packets.size();++n) {
      const auto &p=Wire.packets[n];
      if(p.size()!=7 || (p[2]!=106 && p[2]!=109)) continue;
      assert(p[6]<=RAM_PI_CAP[p[2]==109]);
      assert(Wire.packetStartedMs[n]-began+256u*p[3]+p[4]+I2C_TIMEOUT_MS<=RAM_PI_MS);
    }
  }
  // Test the actual PI actuator envelope under cap saturation and pre-coast unloading.
  for (int i=0;i<2;++i) {
    WheelConfig trial;trial.maximum=trial.minimum=RAM_PI_CAP[i];
    WheelControl wheel;wheel.coastQuantum=.00436f;
    for (uint32_t now=50;now<=1000;now+=50) {
      wheel.step(trial,.08f,0,0,.05f,now,100,120,true,RAM_PI_FF_08_ESTIMATE[i]);
      assert(wheel.integral==0 && wheel.output<=trial.maximum);
    }
    assert(wheel.output==trial.maximum);
    wheel.tracking=true;wheel.reference=.08f;wheel.output=40;wheel.integral=9;wheel.measured=.074f;
    const float out=wheel.step(trial,.08f,.089f,20,.05f,1050,100,120,true,RAM_PI_FF_08_ESTIMATE[i]);
    assert(!wheel.overspeedCoast && out>=34 && out<40 && wheel.integral<9);
  }
  // Replay reported timestamps/raw speeds as fixed inputs; unreported windows only bridge the state machine.
  // A high recorded encoder sample must still cause coast, even though the new PWM would change a real plant.
  for (int i=0;i<2;++i) {
    WheelConfig trial;trial.maximum=trial.minimum=RAM_PI_CAP[i];
    WheelControl wheel;
    const float ff=RAM_PI_FF_SLOPE[i]*.10f;
    wheel.direction=1;wheel.reference=.10f;wheel.output=trial.maximum;wheel.forwardSamples=1;
    wheel.measured=.040f;wheel.trialPreviousRaw=.040f;wheel.driveSince=100;wheel.progressSince=400;
    uint32_t last=i?453:402;
    const auto sample=[&](uint32_t now,float raw,int ticks) {
      const float dt=(now-last)*.001f;last=now;
      wheel.coastQuantum=PI_F*.065f/937/dt;
      return wheel.step(trial,.10f,raw,ticks,dt,now,100,120,true,ff);
    };
    const float handoff=sample(i?504:453,i?.0812f:.0785f,i?19:18);
    assert(wheel.decision==WheelDecision::PI_HANDOFF && handoff>0 && handoff<trial.maximum);
    assert(trial.maximum-handoff<=6.13f);
    assert(sample(i?555:504,i?.1453f:.1282f,i?34:30)==0 && wheel.decision==WheelDecision::ENTER_RAW);
    if (i) {sample(605,.10f,23);sample(655,.088f,20);}
    else sample(555,.092f,21);
    const float assisted=sample(i?705:605,.052f,12);
    assert(wheel.decision==WheelDecision::EXIT_ROLLING && assisted>6 && assisted<=ff && wheel.trialRollingAssists==1);
    if (i) continue;
    sample(656,.0174f,4);
    for (uint32_t at : {706u,756u,806u,856u,907u}) sample(at,0,0);
    assert(wheel.decision==WheelDecision::RESTART_BEGIN && wheel.trialRestartMs==907);
    for (uint32_t at : {958u,1009u,1060u}) sample(at,0,0);
    assert(sample(1110,.1308f,30)==0 && wheel.decision==WheelDecision::ENTER_RAW);
  }
  // Feed signed, quantized encoder samples through the RAM PI VEL/timed I2C path.
  fresh();assert(command("ESTOP,1,0,PI10",CommandPort::PiUart));
  const char *pi42Vel="VEL,2,.10,.10";
  assert(command(pi42Vel,CommandPort::PiUart));runRosMotorAndWatchdog();
  const auto pi42Sample=[&](int ticks) {
    hostMs+=50;rawL+=ticks;rawR-=ticks;
    assert(command(pi42Vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(ramPi.enabled && !rosEStop && !mkeLastError);
  };
  for (int i=0;i<9;++i) pi42Sample(0);
  for (int i=0;i<22;++i) pi42Sample(21); // 0.0915 m/s: below target.
  const float below[2]={wheels[0].output,wheels[1].output};
  for (int ticks : {23,25,26,26,27,27,27,25,0,23,23}) {
    pi42Sample(ticks); // Includes >110% for >100ms, and a single empty sample.
    for (int i=0;i<2;++i) {
      assert(wheels[i].tracking && !wheels[i].overspeedCoast && !wheels[i].trialRestartUsed);
      assert(mkeLastPwm[i]*(i?motorBSign:motorASign)>0);
      if (ticks==27) assert(wheels[i].output<below[i]);
    }
  }
  for (int cycle=0;cycle<3;++cycle) {
    for (int i=0;i<4;++i) {
      pi42Sample(31); // Sustained 0.135 m/s must hold protective coast.
      for (const auto &wheel : wheels) {
        assert(wheel.output==0 && wheel.overspeedCoast);
        assert(wheel.decision==(i?WheelDecision::COAST_HOLD:WheelDecision::ENTER_RAW));
      }
    }
    pi42Sample(1); // An isolated tick cannot authorize the rolling assist.
    for (const auto &wheel : wheels) assert(wheel.output==0 && wheel.trialRollingAssists==cycle);
    pi42Sample(12);
    for (const auto &wheel : wheels) {
      assert(wheel.decision==WheelDecision::EXIT_ROLLING && (cycle<2 ? wheel.output>6 : wheel.output==6));
      assert(wheel.trialRollingAssists==std::min(cycle+1,2));
    }
    for (int i=0;i<4;++i) pi42Sample(23);
    for (const auto &wheel : wheels) assert(wheel.trialRollingAssists==std::min(cycle+1,2) && !wheel.trialRestartUsed);
  }
  pi42Sample(23);
  for (const auto &wheel : wheels) assert(wheel.trialRollingAssists==0);
  assert(command("ESTOP,3,1",CommandPort::PiUart) && rosEStop && ramPi.stopAck);
  assert(!mkeLastPwm[0] && !mkeLastPwm[1] && !ramPi.enabled);

  // Hardware CSV both_pi_ram_10_1795280102089345806_0: normalized L/R encoder deltas,
  // replayed with the original ESP32 times. Frozen inputs cannot predict the response to trimmed PWM.
  const int pi421Samples[][3]={
    {74526,0,0},{74577,0,0},{74627,0,0},{74677,0,0},{74727,0,0},{74778,0,0},{74829,0,0},
    {74879,2,0},{74929,11,0},{74979,23,4},{75030,32,19},{75081,28,33},{75131,17,32},{75181,13,18},
    {75231,19,5},{75282,24,-1},{75333,27,0},{75383,29,0},{75433,23,0},{75483,12,0},{75535,4,0},
    {75586,0,1},{75637,0,3},{75687,0,22},{75737,0,34},{75787,0,32},{75838,2,20},{75889,10,6},
    {75939,23,0},{75989,31,0},{76039,29,0},
  };
  for (bool coast : {true,false}) {
    fresh();const auto saved=control;const auto writes=prefs.writes;
    hostMs=pi421Samples[0][0]-51;
    assert(command("ESTOP,1,0,PI10",CommandPort::PiUart));
    assert(command(pi42Vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    for (const auto &row : pi421Samples) {
      hostMs=row[0];rawL+=row[1];
      const int rightTicks=!coast && hostMs==75737?22:row[2];
      rawR-=rightTicks;
      const int priorAWrites=commands(106), priorBWrites=commands(109);
      command(pi42Vel,CommandPort::PiUart);runRosMotorAndWatchdog();
      if (hostMs==75131 || hostMs==75181 || hostMs==75483) {
        const int side=hostMs==75181;
        const auto &w=wheels[side];
        const float raw=hostMs==75131?.07410f:side?.07846f:.05230f;
        assert(std::fabs(pidRawMps[side]-raw)<.00001f);
        assert(w.decision==WheelDecision::EXIT_ROLLING && w.output>30 &&
               w.output<=RAM_PI_FF_SLOPE[side]*.10f+.00001f);
        assert(w.trialRollingAssists==(hostMs==75483?2:1));
      }
      if (hostMs==75282) assert(wheels[0].trialRollingStableMs==101);
      if (hostMs==75333) assert(wheels[0].trialRollingStableMs==0);
      if (hostMs==75535) assert(wheels[1].trialRestarting && wheels[1].trialRestartMs==hostMs);
      if (hostMs==75687) {
        assert(std::fabs(pidRawMps[1]-.09589f)<.00001f && pidDelta[1]==22);
        assert(wheels[1].trialRestarting && wheels[1].trialRestartTrimmed && wheels[1].forwardSamples==1);
        assert(wheels[1].output>0 && wheels[1].output<=RAM_PI_FF_SLOPE[1]*.10f+.00001f);
        assert(mkeLastPwm[1]==-37 && velTrace[(velTraceTotal-1)%VEL_TRACE_CAPACITY].wheel[1].i2c==0);
      }
      if (!coast && hostMs==75737) { // Counterfactual: a second in-range encoder sample.
        assert(wheels[1].decision==WheelDecision::PI_HANDOFF && wheels[1].tracking && !wheels[1].trialRestarting);
        assert(mkeLastPwm[1]<0 && mkeLastPwm[1]>=-37);
        assert(command("STOP,3",CommandPort::PiUart) && !strcmp(rosFault,"NONE"));
        break;
      }
      if (hostMs>=75737) {
        assert(rosEStop && !strcmp(rosFault,"RIGHT_RESTART_OVERSPEED"));
        assert(commands(106)==priorAWrites && commands(109)==priorBWrites);
        const auto &r=velTrace[(velTraceTotal-1)%VEL_TRACE_CAPACITY].wheel[1];
        assert(r.decision==WheelDecision::ENTER_RAW && r.restarting && r.requested==0 && r.ticks==34);
        assert(std::fabs(r.raw-.14819f)<.00001f && ramPi.stopMs==75737);
      }
    }
    assert(rosEStop && !ramPi.enabled && ramPi.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(!memcmp(&saved,&control,sizeof(saved)) && writes==prefs.writes && motorBSign==-1);
    if (coast) {
      command("FAULT_ACK,4,RIGHT_RESTART_OVERSPEED",CommandPort::PiUart);
      assert(rosEStop && !faultAck.active && !strcmp(rosFault,"RIGHT_RESTART_OVERSPEED"));
    }
  }

  // Freeze the actual L/R encoder deltas from both_pi_ram_10_1795281223739623678_0.
  // The same recorded speeds cannot predict the physical response to the changed PWM.
  const int pi422Samples[][3]={
    {15820,0,0},{15871,0,0},{15921,0,0},{15971,0,0},{16021,0,0},{16072,2,0},{16123,5,1},
    {16173,12,0},{16223,19,1},{16273,25,13},{16324,27,23},{16375,28,27},{16425,28,29},{16475,25,22},
    {16525,25,8},{16576,25,0},{16627,24,0},{16677,23,0},{16727,23,0},{16777,23,0},{16829,24,0},
    {16880,24,2},{16931,23,16},{16981,23,24},{17031,23,21},{17081,22,17},{17132,23,16},{17183,23,14},
    {17233,21,12},{17283,22,11},{17333,22,9},{17384,22,11},{17435,21,10},{17485,21,11},{17535,21,10},
    {17585,21,10},{17636,22,11},{17687,22,11},{17737,21,11},{17787,21,11},{17837,21,13},{17889,21,13},
    {17940,22,13},{17991,21,14},{18041,21,14},{18091,21,13},{18141,21,14},{18192,22,13},{18243,21,14},
    {18293,21,14},{18343,21,15},{18393,21,15},{18444,21,16},{18495,20,16},{18545,21,15},{18595,20,16},
    {18645,21,16},{18696,21,17},{18747,22,17},{18797,22,15},{18847,22,17},{18897,21,16},{18949,23,17},
    {19000,23,17},{19051,22,18},{19101,22,17},{19151,22,19},{19201,22,18},{19252,22,18},{19303,23,18},
    {19353,22,17},{19403,22,18},{19453,21,17},{19504,22,18},{19555,21,18},{19605,21,18},{19655,22,16},
    {19705,22,18},{19756,23,17},{19807,23,17},{19857,22,16},{19907,22,16},{19957,22,16},{20009,22,16},
    {20060,23,16},{20111,22,16},{20161,22,18},{20211,23,18},{20261,22,18},{20312,23,18},{20363,22,18},
    {20413,21,19},{20463,22,18},{20513,21,17},{20564,22,18},{20614,22,18},{20665,22,18},{20716,22,19},
  };
  fresh();hostMs=15769;
  assert(command("ESTOP,1,0,PI10",CommandPort::PiUart));
  assert(command(pi42Vel,CommandPort::PiUart));runRosMotorAndWatchdog();
  const auto pi422Sample=[&](uint32_t at,int left,int right) {
    hostMs=at;rawL+=left;rawR-=right;
    assert(command(pi42Vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(ramPi.enabled && !rosEStop);
  };
  const float quantum=PI_F*.065f/937/.05f;
  const float rightFf=RAM_PI_FF_SLOPE[1]*.10f;
  WheelControl unmodifiedRight, newHandoff;
  WheelConfig rightTrial=control.wheel[1];rightTrial.maximum=RAM_PI_CAP[1];
  uint32_t handoffRow=0;
  for (const auto &row : pi422Samples) {
    const float dt=(row[0]-hostMs)*.001f;
    pi422Sample(row[0],row[1],row[2]);
    if (hostMs==16931) {
      assert(std::fabs(pidRawMps[1]-.06837f)<.00001f && mkeLastPwm[1]==-37);
      assert(wheels[1].trialRestartTrimmed && wheels[1].trialRestarting && wheels[1].forwardSamples==1);
      unmodifiedRight=wheels[1];
    }
    if (hostMs>16931) {
      unmodifiedRight.coastQuantum=PI_F*.065f/937/dt;
      unmodifiedRight.step(rightTrial,.10f,pidRawMps[1],row[2],dt,hostMs,100,120,true,rightFf);
    }
    if (hostMs==16981) {
      assert(std::lround(unmodifiedRight.output)==31 && unmodifiedRight.integral < -5.9f);
      assert(std::fabs(pidRawMps[1]-.10461f)<.00001f && mkeLastPwm[1]==-37);
      assert(wheels[1].decision==WheelDecision::PI_HANDOFF && !wheels[1].overspeedCoast);
      assert(std::fabs(wheels[1].output-rightFf)<.12f && std::fabs(wheels[1].integral)<.12f);
      assert(wheels[1].trackingFfOffset==0 && wheels[1].output<=wheels[1].upperPwm);
      assert(std::fabs(wheels[0].output-32.503f)<.01f); // LEFT stays on its recorded tracking output.
      handoffRow=velTraceTotal-1;
      newHandoff=wheels[1];
    }
    if (hostMs==19756 || hostMs==20716) {
      assert(std::fabs(unmodifiedRight.output-(hostMs==19756?36.059f:36.669f))<.014f);
      assert(std::fabs(pidRawMps[1]-(hostMs==19756?.07264f:.08119f))<.00001f);
      assert(wheels[1].tracking && !wheels[1].overspeedCoast && wheels[1].output>rightFf);
    }
  }
  hostMs=20766;runRosMotorAndWatchdog();
  assert(ramPi.done && !ramPi.enabled && !mkeLastPwm[0] && !mkeLastPwm[1]);
  assert(command("STOP,3",CommandPort::PiUart) && rosEStop && ramPi.stopAck && !strcmp(rosFault,"NONE"));
  command("GET,4,RAM_PI_TRACE",CommandPort::PiUart);
  assert(strstr(rosPendingReply,",NONE,4\n"));
  ramPi.run=velTraceRun=UINT32_MAX;
  velTrace[handoffRow].at=UINT32_MAX;
  const std::string handoffGet="GET,4294967295,RAM_PI_TRACE,"+std::to_string(handoffRow);
  assert(command(handoffGet,CommandPort::PiUart));
  const char *limits=",309,368\n";
  assert(strstr(rosPendingReply,limits) && std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==38);

  // Separate closed-loop plant; encoder ticks depend on the last PWM here.
  float speed=.10461f,fractionalTicks=0,tailMean=0;
  for (int i=0;i<80;++i) {
    const float equilibrium=std::max(0.0f,.075f+.01f*(newHandoff.output-37));
    speed+=(equilibrium-speed)*.25f;
    fractionalTicks+=speed/quantum;
    const int ticks=(int)fractionalTicks;fractionalTicks-=ticks;
    const float prior=newHandoff.output;
    newHandoff.coastQuantum=quantum;
    newHandoff.step(rightTrial,.1f,ticks*quantum,ticks,.05f,17031+i*50,100,120,true,rightFf,true);
    assert(newHandoff.tracking && !newHandoff.overspeedCoast && newHandoff.output>0);
    assert(std::fabs(newHandoff.output-prior)<=6.001f && speed<=.125f);
    if (i>=60) tailMean+=speed/20;
  }
  assert(tailMean>=.090f && tailMean<=.110f);
  assert(newHandoff.step(rightTrial,.1f,31*quantum,31,.05f,21031,100,120,true,rightFf,true)==0);
  assert(newHandoff.decision==WheelDecision::ENTER_RAW);

  // Wrong-direction encoder and missing heartbeat while the trial is moving both stop both channels.
  for (bool watchdog : {false,true}) {
    fresh();assert(command("ESTOP,1,0,PI08",CommandPort::PiUart));
    assert(command("VEL,2,.08,.08",CommandPort::PiUart));runRosMotorAndWatchdog();
    for (int i=0;i<20 && !rosEStop;++i) {
      hostMs+=50;rawL+=12;rawR+=watchdog?-12:12;
      if (!watchdog) assert(command("VEL,2,.08,.08",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    }
    assert(!ramPi.enabled && rosEStop && ramPi.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(!strcmp(ramPi.fault,watchdog?"CMD_TIMEOUT_500MS":"RIGHT_ENCODER_SIGN"));
  }
  // RAM PI recovery: brief overspeed trims without STOP, genuine coast can exit rolling,
  // and each wheel gets at most one restart without extending the original stall budget.
  for (int centi : {8,10}) for (int scenario=0;scenario<10;++scenario) {
    fresh();
    assert(command(centi==8?"ESTOP,1,0,PI08":"ESTOP,1,0,PI10",CommandPort::PiUart));
    const char *vel=centi==8?"VEL,2,.08,.08":"VEL,2,.10,.10";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    const int steady=centi==8?18:23;
    int restarts=0;
    const auto sample=[&](int left,int right) {
      hostMs+=50;rawL+=left;rawR-=right;
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      if (velTraceTotal && velTrace[(velTraceTotal-1)%VEL_TRACE_CAPACITY].wheel[1].decision==WheelDecision::RESTART_BEGIN)
        ++restarts;
    };
    for (int i=0;i<9;++i) sample(0,0);
    for (int i=0;i<24;++i) sample(steady,steady);
    assert(wheels[1].tracking && mkeLastPwm[1]<0);
    const auto before=std::fabs(wheels[1].output);
    sample(steady,steady+2);
    assert(wheels[1].tracking && !wheels[1].overspeedCoast && mkeLastPwm[1]<0 && std::fabs(wheels[1].output)<before);
    if (scenario>=2) {
      sample(steady,30);
      assert(wheels[1].overspeedCoast && !mkeLastPwm[1]);
      if (scenario==2) {
        sample(steady,10);
        assert(wheels[1].decision==WheelDecision::EXIT_ROLLING && wheels[1].tracking && !restarts);
      }
    }
    // An already-aged original progress window must win over a timely second sample.
    if (scenario==9) wheels[1].progressSince=hostMs-451;
    const uint32_t lastProgress=wheels[1].progressSince, driveSince=wheels[1].driveSince;
    for (int i=0;i<12 && !restarts;++i) sample(steady,0);
    const uint32_t restartAt=hostMs;
    assert(restarts==1 && !wheels[1].tracking && wheels[1].trialRestarting);
    assert(wheels[1].driveSince==driveSince && wheels[1].progressSince==lastProgress);
    int peak=0;
    for (int i=0;i<10 && ramPi.enabled && !wheels[1].tracking;++i) {
      const int prev=std::abs(mkeLastPwm[1]);
      const int ticks=scenario==0 && i>=4?steady:scenario==2 && (i%2)?1:
        scenario==8?(i==6?13:i==9?40:0):
        scenario>=4 && i==9?13:scenario>=4 && i==8?(scenario==6?1:13):0;
      if (scenario==8 && (i==7 || i==8)) {hostMs+=50;continue;}
      if (i==9 && scenario==5) ++hostMs;
      if (i==9 && scenario==7) {
        rosLastVinCheckMs=hostMs-450;
        Wire.commandLatency[112]=1;
      }
      sample(steady,ticks);
      const int pwm=std::abs(mkeLastPwm[1]);peak=std::max(peak,pwm);
      assert(pwm<=60 && pwm<=prev+6);
    }
    assert(peak>0 && (scenario==8 || peak>=48));
    const bool handedOff=scenario==0 || scenario==4;
    if (handedOff) {
      assert(wheels[1].tracking && !wheels[1].trialRestarting && ramPi.enabled);
      assert(wheels[1].decision==WheelDecision::PI_HANDOFF);
      if (scenario==4) assert(hostMs-restartAt==500);
      for (int i=0;i<10 && ramPi.enabled;++i) sample(steady,0);
    } else {
      assert(hostMs-restartAt==((scenario==5 || scenario==7)?501:500));
      assert(scenario==9?hostMs-lastProgress==1201:hostMs-lastProgress<=1200);
    }
    assert(restarts==1 && rosEStop && ramPi.stopAck && !strcmp(ramPi.fault,"RIGHT_WHEEL_STALL"));
    const std::string get="GET,5,RAM_PI_TRACE,"+std::to_string(velTraceTotal-1);
    assert(command(get,CommandPort::PiUart));
    assert(strstr(rosPendingReply,handedOff?",RESTART_EXHAUSTED,":",RESTART_TIMEOUT,"));
  }
  static_assert(ramPiRawAlert(.20f)==RamPiRawAlert::NONE,"warning is strictly above .20");
  static_assert(ramPiRawAlert(.30f)==RamPiRawAlert::LIMIT,"limit is inclusive");
  // Exercise encoder-derived speeds through the UART, controller trace and STOP writer.
  for (int ticks : {21,34,36,50,70,71,73,-73,300,10001}) {
    fresh();const auto saved=control;const auto writes=prefs.writes;
    assert(command("ESTOP,1,0,PI08",CommandPort::PiUart));
    assert(command("VEL,2,.08,.08",CommandPort::PiUart));runRosMotorAndWatchdog();
    hostMs+=51;runRosMotorAndWatchdog();
    const int driveA=commands(106), driveB=commands(109);
    hostMs+=51;rawR-=ticks;runRosMotorAndWatchdog();
    const auto &row=velTrace[1].wheel[1];
    assert(row.ticks==(ticks==10001?-ticks:ticks) && row.priorPwm<0);
    const bool invalid=ticks>=300, limit=std::abs(ticks)>=71 && !invalid;
    if (invalid || limit) {
      assert(rosEStop && !ramPi.enabled && !strcmp(ramPi.fault,invalid?"ENCODER_RATE_IMPLAUSIBLE":"RAM_PI_RAW_OVERSPEED"));
      assert(row.rawAlert==(invalid?RamPiRawAlert::INVALID:RamPiRawAlert::LIMIT));
      assert(row.i2c==-1 && commands(106)==driveA && commands(109)==driveB);
      assert(stopSent && ramPi.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
    } else {
      assert(ramPi.enabled && !rosEStop && !strcmp(rosFault,"NONE"));
      assert(row.rawAlert==(ticks>=50?RamPiRawAlert::WARN:RamPiRawAlert::NONE));
    }
    assert(!memcmp(&saved,&control,sizeof(saved)) && writes==prefs.writes && motorBSign==-1);
  }
  for (int scenario : {0,1,2,3}) {
    fresh();assert(command("ESTOP,1,0,PI08",CommandPort::PiUart));
    const char *vel="VEL,2,.08,.08";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    if (scenario==0) {
      for (int i=0;i<15 && ramPi.enabled;++i) {
        hostMs+=50;rawR-=48;
        assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      }
    } else {
      if (scenario==2)wheelDiameterM=NAN;
      if (scenario==3)wheelDiameterM=INFINITY;
      hostMs+=scenario==1?201:50;runRosMotorAndWatchdog();
    }
    assert(rosEStop && ramPi.stopAck && !strcmp(ramPi.fault,scenario==0?"RIGHT_OVERSPEED":"PID_TIMING_OR_CALIBRATION"));
    wheelDiameterM=.065f;
  }
  // A bilateral production VEL must not renew B when the preceding A write fails.
  for (uint8_t aError : {0, 2, 5}) {
    fresh();
    assert(command("ESTOP,1,0",CommandPort::PiUart) && !rosEStop);
    assert(command("VEL,2,.10,.10",CommandPort::PiUart));
    runRosMotorAndWatchdog(); // Prime encoders before the first output sample.
    Wire.packets.clear(); Wire.errors[106]=aError;
    hostMs+=50; runRosMotorAndWatchdog();
    assert(commands(106)==1 && commands(108)==0);
    if (aError) {
      assert(commands(109)==0 && commands(110)==1 && commands(111)==1);
      assert(rosEStop && !rosMotionActive && !strcmp(rosFault,"MKE_I2C_ERROR"));
      assert(stopSent && stopError==0 && mkeLastError==aError);
      assert(velTrace[0].wheel[0].i2c==aError && velTrace[0].wheel[1].i2c==-1);
      assert(!command("VEL,3,.10,.10",CommandPort::PiUart));
    } else {
      assert(commands(109)==1 && rosMotionActive && !rosEStop);
    }
  }
  // Capture is bounded and cannot be downloaded while moving. STOP preserves the last run.
  fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
  assert(command("VEL,2,.08,0",CommandPort::PiUart));runRosMotorAndWatchdog();
  assert(!command("GET,3,VEL_TRACE",CommandPort::PiUart));
  assert(rosMotionActive && !rosEStop && strstr(rosPendingReply,"TRACE_REQUIRES_STOP"));
  rosReplyQueued=false;
  for (uint32_t i=0;i<VEL_TRACE_CAPACITY+2;++i) {
    hostMs+=50;rawL+=10;
    assert(command("VEL,2,.08,0",CommandPort::PiUart));runRosMotorAndWatchdog();
  }
  assert(velTraceTotal==130 && rosMotionActive && !rosEStop);
  assert(command("ESTOP,4,1",CommandPort::PiUart));
  const auto writesBeforeRead=Wire.packets.size();
  assert(command("GET,5,VEL_TRACE",CommandPort::PiUart) && strstr(rosPendingReply,"VEL_TRACE,5,META,1,1,130,128"));
  rosReplyQueued=false;
  assert(command("GET,6,VEL_TRACE,0",CommandPort::PiUart));
  assert(strstr(rosPendingReply,"VEL_TRACE,6,ROW,1,2,1150,") && strstr(rosPendingReply,"ZERO_TARGET"));
  rosReplyQueued=false;
  assert(!command("GET,7,VEL_TRACE,128",CommandPort::PiUart) && strstr(rosPendingReply,"TRACE_INDEX"));
  assert(Wire.packets.size()==writesBeforeRead && velTraceTotal==130 && rosEStop);
  // The independent filtered overspeed latch remains active while coast holds PWM at zero.
  fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
  assert(command("VEL,2,0,-.08",CommandPort::PiUart));runRosMotorAndWatchdog();
  for (unsigned i=0;i<12 && !rosEStop;++i) {
    hostMs+=50;rawR+=50;
    assert(command("VEL,2,0,-.08",CommandPort::PiUart));runRosMotorAndWatchdog();
  }
  assert(rosEStop && stopSent && !stopError && !strcmp(rosFault,"RIGHT_OVERSPEED"));
  assert(velTrace[velTraceTotal-1].wheel[1].coast && velTrace[velTraceTotal-1].wheel[1].i2c==-1);
  // Expiration uses unsigned elapsed time across millis wrap.
  for(bool vinBlocks : {false,true}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command("VEL,2,.10,.10",CommandPort::PiUart));
    rosLastVinCheckMs=hostMs;runRosMotorAndWatchdog();
    for(unsigned age : {50,100,150,200,250,300,350,440}) {
      hostMs=1000+age;runRosMotorAndWatchdog();
    }
    hostMs=1490;Wire.transactionMs=15;
    if(vinBlocks)rosLastVinCheckMs=0;
    const int driveA=commands(106), driveB=commands(109);
    runRosMotorAndWatchdog();
    assert(commands(106)==driveA+(vinBlocks?0:1) && commands(109)==driveB);
    assert(rosEStop && !rosMotionActive && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    assert(stopSent && !stopError);
  }
  fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
  hostMs=0;assert(command("VEL,2,.10,.10",CommandPort::PiUart));
  rosLastVinCheckMs=0;runRosMotorAndWatchdog();
  hostMs=50;runRosMotorAndWatchdog();
  assert(rosMotionActive && !rosEStop && commands(106)==1 && commands(109)==1);
  fresh(); take(); hostMs = UINT32_MAX-50; Serial1.input = "V"; pollRosSerial();
  hostMs += 100; pollRosSerial(); assert(rosLineUsed == 0);
  // USB PID_TEST drives exactly one wheel through the unchanged production PID runner.
  for (const char *side : {"LEFT","RIGHT"}) {
    fresh(); take();
    assert(command(std::string("PID_TEST,1,")+side));
    assert(bench.active && bench.closedLoop && !bench.directB && rosMotionActive && !rosEStop);
    const int index = !strcmp(side,"LEFT") ? 0 : 1;
    assert(Wire.estopOnLastVin && commands(106)+commands(107)+commands(108)+commands(109) == 0);
    assert((index == 0 ? rosLeftMps : rosRightMps) == USB_PID_TARGET_MPS);
    assert((index == 0 ? rosRightMps : rosLeftMps) == 0);
    for (int age = 50; age <= 3000; age += 50) {
      hostMs = 1000+age;
      if (index == 0) rawL += 14; else rawR -= 14;
      if (age % 100 == 0) command("GET,2,PID_TEST");
      runRosBench(); runRosMotorAndWatchdog();
      assert(pidOutput[1-index] == 0);
      assert(pidOutput[index] >= 0 && pidOutput[index] <= 90);
      if (age < 3000) assert(!rosEStop);
    }
    assert(rosEStop && !rosMotionActive && !bench.active && bench.stopConfirmed);
    assert(!strcmp(bench.state,"DONE") && !strcmp(rosFault,"NONE"));
    assert(std::fabs(bench.lastMps-.06102f) < .002f && bench.ticks == 840);
    assert(bench.lastDelta == 14 && bench.pwm >= 0 && bench.elapsedMs == 3000);
    assert(commands(index == 0 ? 106 : 109) > 0);
    assert(commands(index == 0 ? 108 : 106) == 0 && commands(107) == 0 && motorBSign == -1);
    command("GET,3,PID_TEST");
    assert(strstr(usbPendingReply,side) && strstr(usbPendingReply,",STOP_ACK,1,NONE"));
    assert(pidOutput[0] == 0 && pidOutput[1] == 0); // final last_pwm is preserved separately
  }
  for (const char *side : {"LEFT","RIGHT"}) {
    fresh(); take(); command(std::string("PID_TEST,1,")+side);
    hostMs += 500; runRosBench(); runRosMotorAndWatchdog();
    assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    fresh(); take(); command(std::string("PID_TEST,1,")+side);
    for (int age = 50; age <= 3000 && !rosEStop; age += 50) {
      hostMs = 1000+age; if(age%100 == 0) command("GET,2,PID_TEST");
      runRosBench(); runRosMotorAndWatchdog();
    }
    assert(rosEStop && !strcmp(rosFault,!strcmp(side,"LEFT")?"LEFT_WHEEL_STALL":"RIGHT_WHEEL_STALL"));
    assert(bench.elapsedMs >= 2000 && bench.elapsedMs < 3000);
    fresh(); take(); command(std::string("PID_TEST,1,")+side);
    for (int age = 50; age < 1000 && !rosEStop; age += 50) {
      hostMs = 1000+age; if(!strcmp(side,"LEFT")) rawL+=60; else rawR-=60;
      if(age%100 == 0) command("GET,2,PID_TEST");
      runRosBench(); runRosMotorAndWatchdog();
    }
    assert(rosEStop && !strcmp(rosFault,!strcmp(side,"LEFT")?"LEFT_OVERSPEED":"RIGHT_OVERSPEED"));
  }
  for (const char *stop : {"STOP,2","ESTOP,2,1","USB,2,RELEASE"}) {
    fresh(); take(); command("PID_TEST,1,LEFT"); hostMs+=100; rawL+=28;
    runRosBench(); runRosMotorAndWatchdog(); command(stop);
    assert(rosEStop && !bench.active && !rosMotionActive && !strcmp(bench.state,"ABORTED"));
    assert(bench.ticks == 28 && bench.stopConfirmed);
  }
  for (const char *pi : {"VEL,1,.06,.06","ESTOP,1,0","BENCH,1,L,70,800"}) {
    fresh(); take(); command("PID_TEST,1,RIGHT"); command(pi,CommandPort::PiUart);
    assert(rosEStop && !bench.active && !strcmp(rosFault,"PID_TEST_PI_CONFLICT"));
  }
  fresh(); command("PID_TEST,1,LEFT"); assert(!bench.active);
  assert(strstr(usbPendingReply,"PID_TEST_REJECTED,REJECT_OWNER"));
  fresh(); take(); command("PID_TEST,1,BOTH"); assert(!bench.active);
  assert(strstr(usbPendingReply,"PID_TEST_REJECTED,REJECT_ARGUMENTS"));
  fresh(); take(); Wire.vin=7000; command("PID_TEST,1,LEFT"); assert(!bench.active && rosEStop);
  assert(strstr(usbPendingReply,"PID_TEST_REJECTED,REJECT_VIN"));
  fresh(); take(); Serial1.input="VEL,1,.06,.06\n"; command("PID_TEST,1,LEFT"); assert(!bench.active);
  assert(strstr(usbPendingReply,"PID_TEST_REJECTED,REJECT_PI_ACTIVE"));
  fresh(); take(); command("PID_TEST,1,LEFT");
  command("PID_TEST,2,RIGHT"); assert(bench.side == 0 && rosRightMps == 0);
  hostMs += 500; command("GET,3,PID_TEST",CommandPort::PiUart); runRosBench();
  assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS")); // Pi cannot feed USB heartbeat
  fresh(); take(); command("PID_TEST,1,LEFT"); Wire.errors[112]=2;
  for(int age=50;age<=500 && !rosEStop;age+=50) {
    hostMs=1000+age;command("GET,3,PID_TEST");runRosBench();runRosMotorAndWatchdog();
  }
  assert(rosEStop && bench.i2cError == 2 && !strcmp(rosFault,"MKE_I2C_ERROR"));
  fresh(); take(); command("PID_TEST,1,RIGHT"); Wire.errors[111]=2; command("STOP,2");
  assert(rosEStop && !bench.active && !bench.stopConfirmed && bench.i2cError == 2);
  assert(!strcmp(bench.state,"FAULT") && !strcmp(rosFault,"MKE_STOP_I2C_ERROR"));
  fresh(); command("PID_TEST,1,LEFT",CommandPort::PiUart); assert(!bench.active && rosEStop);
  // Dynamic targets remain one-wheel-only and persist in the final status after STOP.
  for(const char *side : {"LEFT","RIGHT"}) {
    for(auto target : std::vector<std::pair<const char*,int>>{{"0.10",23},{"0.15",34},{"0.20",46}}) {
      fresh(); take(); command(std::string("PID_TEST,1,")+side+","+target.first);
      assert(bench.active && bench.targetMps == strtof(target.first,nullptr));
      const int index = !strcmp(side,"LEFT") ? 0 : 1;
      assert((index == 0 ? rosLeftMps : rosRightMps) == bench.targetMps);
      for(int age=50;age<=3000;age+=50) {
        hostMs=1000+age; if(index == 0)rawL+=target.second;else rawR-=target.second;
        if(age%100 == 0)command("GET,2,PID_TEST");
        runRosBench();runRosMotorAndWatchdog();
        assert(pidOutput[1-index] == 0 && !strcmp(rosFault,"NONE"));
      }
      assert(rosEStop && !strcmp(bench.state,"DONE") && bench.stopConfirmed);
      command("GET,3,PID_TEST");
      char needle[24];snprintf(needle,sizeof(needle),",%.4f,",bench.targetMps);
      assert(strstr(usbPendingReply,needle));
      assert(commands(index == 0 ? 108 : 106) == 0 && motorBSign == -1);
    }
  }
  for(const char *invalid : {"0","-0.1","0.005","0.20001","0.35","nan","inf","-inf","abc"}) {
    fresh(); take(); command(std::string("PID_TEST,1,LEFT,")+invalid);
    assert(!bench.active && rosEStop && strstr(usbPendingReply,"REJECT_ARGUMENTS,TARGET"));
    assert(commands(106)+commands(107)+commands(108)+commands(109) == 0);
  }
  // A sustained reported~0.296m/s speed still trips the original overspeed latch.
  fresh();take();command("PID_TEST,1,LEFT,0.06");
  for(int age=50;age<1000&&!rosEStop;age+=50) {
    hostMs=1000+age;
    if(age>=300)rawL+=68;
    if(age%100 == 0)command("GET,2,PID_TEST");
    runRosBench();runRosMotorAndWatchdog();
    if(age>=300)assert(pidOutput[0] == 0);
  }
  assert(rosEStop && !strcmp(rosFault,"LEFT_OVERSPEED"));
  // Every allowed encoder-sign combination preserves nonzero signed raw deltas.
  for(int encoderSign : {-1,1}) for(int pidSign : {-1,1}) for(int rawDirection : {-1,1}) {
    fresh(); encRSign=encoderSign;pidRightSign=pidSign;rawR=-10000;
    take();command("PID_TEST,1,RIGHT,0.15");
    for(int age=50;age<=3000&&!rosEStop;age+=50) {
      hostMs=1000+age;rawR+=rawDirection*34;
      if(age%100 == 0)command("GET,2,PID_TEST");
      runRosBench();runRosMotorAndWatchdog();
    }
    command("GET,3,PID_TRACE");
    assert(bench.rawR<0 && bench.sourceDelta==rawDirection*34);
    assert(bench.encoderDelta==rawDirection*34*encoderSign);
    assert(bench.lastDelta==rawDirection*34*encoderSign*pidSign);
    assert(bench.sourceMps*rawDirection>0 && bench.rawMps*rawDirection*encoderSign*pidSign>0);
    assert(bench.sentPwm[0]==0 && bench.sentPwm[1]<=0 && motorBSign==-1);
    const bool normalizedForward=rawDirection*encoderSign*pidSign>0;
    assert(!strcmp(rosFault,normalizedForward?"NONE":"RIGHT_ENCODER_SIGN"));
    assert(strcmp(rosFault,"RIGHT_WHEEL_STALL"));
    assert(std::count(usbPendingReply,usbPendingReply+strlen(usbPendingReply),',')==23);
  }
  // Reported zero-RIGHT/stall can be reproduced by feedback appearing on LEFT only.
  fresh();take();command("PID_TEST,1,RIGHT,0.15");
  for(int age=50;age<=3000&&!rosEStop;age+=50) {
    hostMs=1000+age;rawL+=34;
    if(age%100 == 0)command("GET,2,PID_TEST");
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(!strcmp(rosFault,"RIGHT_WHEEL_STALL"));
  assert(bench.rawL>0 && bench.rawR==0 && bench.sourceDelta==0 && bench.rawMps==0);
  assert(bench.sentPwm[0]==0 && bench.sentPwm[1]==-90 && bench.pwm==90);
  command("GET,3,PID_TRACE");
  assert(strstr(usbPendingReply,",90,0,-90,1,-1,-1,"));
  // Negative counter wrap still yields raw-34 -> encoder-34 -> PID+34.
  fresh();rawR=INT32_MIN+10;take();command("PID_TEST,1,RIGHT,0.15");
  runRosBench();runRosMotorAndWatchdog();hostMs+=50;
  rawR=(int32_t)((uint32_t)rawR-34);runRosBench();runRosMotorAndWatchdog();
  command("GET,2,PID_TRACE");
  assert(bench.sourceDelta==-34 && bench.encoderDelta==-34 && bench.lastDelta==34);
  assert(bench.rawTotal==-34 && bench.rawR>0 && bench.sentPwm[1]==-bench.pwm);
  // Trace cannot keep a timed USB PID test alive.
  hostMs+=500;command("GET,3,PID_TRACE");runRosBench();
  assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
  fresh();take();command("PID_TEST,1,RIGHT,0.15");runRosBench();runRosMotorAndWatchdog();
  Wire.errors[109]=2;hostMs+=50;runRosBench();runRosMotorAndWatchdog();
  assert(rosEStop && !strcmp(rosFault,"MKE_I2C_ERROR"));
  assert(bench.sentPwm[1]<0 && bench.sentError[1]==2);
  // Raised capability never raises the default or silently permits a higher BENCH.
  fresh(); take(); assert(control.wheel[0].maximum==90 && control.wheel[1].maximum==90);
  assert(!command("BENCH,1,L,91,400") && !bench.active);
  assert(writeMkeChannels(255,255,160));
  assert(mkeLastPwm[0]==90 && mkeLastPwm[1]==-90);
  for (const char *side : {"L","R"}) {
    fresh(); take();
    const int i=!strcmp(side,"L")?0:1;
    control.wheel[i].maximum=210;
    assert(!command(std::string("BENCH,1,")+side+",211,400"));
    assert(command(std::string("BENCH,1,")+side+",210,400"));
    hostMs+=50;runRosBench();
    assert(mkeLastPwm[i]==(i?-210:210) && mkeLastPwm[1-i]==0);
    hostMs+=400;runRosBench();
    assert(rosEStop && !bench.active && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
  }
  fresh();control.wheel[0].maximum=210;control.wheel[1].maximum=120;
  assert(writeMkeChannels(255,255,160));
  assert(mkeLastPwm[0]==210 && mkeLastPwm[1]==-120);
  fresh();
  assert(configureRos("L_MAXPWM","210"));
  assert(prefs.raised);
  assert(control.wheel[0].maximum==210 && control.wheel[1].maximum==90);
  assert(control.wheel[0].kp==65 && control.wheel[0].ki==35 && control.wheel[0].kd==0);
  assert(configureRos("R_MAXPWM","120") && control.wheel[1].maximum==120);
  assert(!configureRos("L_MAXPWM","211") && !configureRos("L_MAXPWM","255"));
  assert(!configureRos("L_MAXPWM","69") && !configureRos("L_MAXPWM","nan"));
  rosEStop=false;assert(!configureRos("L_MAXPWM","200"));rosEStop=true;
  rosMotionActive=true;assert(!configureRos("L_MAXPWM","200"));rosMotionActive=false;
  prefs.fail=true;assert(!configureRos("L_MAXPWM","200"));
  assert(control.wheel[0].maximum==210 && control.wheel[1].maximum==120);
  assert(motorBSign==-1 && encLSign==1 && encRSign==1 && pidLeftSign==1 && pidRightSign==-1);
  ControlSettings old;
  assert(loadableControl(old,false));old.wheel[0].maximum=210;
  assert(!loadableControl(old,false) && loadableControl(old,true));
  old.wheel[0].maximum=211;assert(!loadableControl(old,true));
  fresh();prefs.failBool=true;
  assert(!configureRos("L_MAXPWM","210") && control.wheel[0].maximum==90 && !prefs.raised);
  prefs.failBool=false;assert(configureRos("L_MAXPWM","210"));
  prefs.failBool=true;assert(configureRos("L_MAXPWM","200") && control.wheel[0].maximum==200);
  // RIGHT START60 -> HOLD45 is a separate, explicitly gated bench profile.
  // The legacy 3-tick RIGHT_P_ONLY010 transition remains unaffected.
  for(const char *invalid : {"BENCH,2,L,60,800,RIGHT_START60_HOLD45",
                              "BENCH,2,R,50,800,RIGHT_START60_HOLD45",
                              "BENCH,2,R,60,3000,RIGHT_START60_HOLD45"}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(!command(invalid,CommandPort::PiUart));
    assert(!bench.active && commands(109)==0);
  }
  fresh();control.wheel[1].maximum=50;command("ESTOP,1,0",CommandPort::PiUart);
  assert(!command("BENCH,2,R,60,800,RIGHT_START60_HOLD45",CommandPort::PiUart));
  assert(!bench.active && commands(109)==0);
  for(int scenario : {0,1,2,3}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,800,RIGHT_START60_HOLD45",CommandPort::PiUart));
    assert(bench.active && bench.qualifiedStart && bench.startHold && !bench.pOnly);
    assert(bench.pwm==60 && bench.holdPwm==45 && mkeLastPwm[1]==-60);
    const int ages[]={50,100,150,200};
    const int deltas[]={0,5,18,24};
    for(int i=0;i<4 && bench.active;++i) {
      hostMs=1000+ages[i];
      const int delta=scenario==1?(i==1?5:i==2?18:0):scenario==2?(i==1?75:0):deltas[i];
      rawR-=delta;
      command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      runRosBench();
      if (scenario==0 || scenario==3) {
        if(ages[i]<200)assert(!bench.holding);
      }
    }
    if(scenario==1) {
      hostMs=1250;rawR-=4;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      runRosBench();
      assert(rosEStop && !bench.active && !strcmp(rosFault,"PROFILE_NOT_STARTED"));
    } else if(scenario==2) {
      assert(rosEStop && !bench.active && !strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));
    } else {
      assert(bench.active && bench.holding && bench.holdStartMs==200);
      assert(bench.pwm==45 && mkeLastPwm[1]==-45 && mkeLastPwm[0]==0);
      bool holdEvent=false;
      for(unsigned i=0;i<startTrace.count;++i)if(!strcmp(startTrace.rows[i].event,"HOLD"))holdEvent=true;
      assert(holdEvent);
      if(scenario==3) {
        hostMs=1250;runRosBench();
        assert(rosEStop && !bench.active && !strcmp(rosFault,"PROFILE_HOLD_NO_PROGRESS"));
      } else {
        for(int age=250;age<=750;age+=50) {
          hostMs=1000+age;rawR-=8;
          command("GET,3,BENCH_PROFILE",CommandPort::PiUart);runRosBench();
        }
        assert(rosEStop && !bench.active && !strcmp(bench.state,"DONE"));
        assert(!strcmp(rosFault,"NONE") && bench.stopConfirmed);
      }
    }
    assert(stopSent && !stopError && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
    assert(motorBSign==-1 && pidRightSign==-1);
  }
  for(const char *invalid : {"BENCH,2,L,60,800,RIGHT_START60_HOLD39",
                             "BENCH,2,R,59,800,RIGHT_START60_HOLD39",
                             "BENCH,2,R,60,801,RIGHT_START60_HOLD39"}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(!command(invalid,CommandPort::PiUart) && commands(109)==0);
  }
  for(int scenario=0;scenario<7;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,800,RIGHT_START60_HOLD39",CommandPort::PiUart));
    assert(bench.active && !bench.holding && !bench.pOnly && mkeLastPwm[1]==-60);
    const char *faults[]={"NONE","PROFILE_NOT_STARTED","PROFILE_HOLD_NO_PROGRESS",
      "BENCH_SPEED_OR_DIRECTION","CMD_TIMEOUT_500MS","MKE_STOP_I2C_ERROR","MKE_I2C_ERROR"};
    for(int age=50;age<=800 && bench.active;age+=50) {
      hostMs=1000+age;
      // Three independent 8-tick samples at 150, 200 and 250ms.
      int delta=age>=150?8:0;
      if(scenario==1)delta=(age==150 || age==250)?12:0;
      if(scenario==2 && age==300)delta=0;
      if(scenario==3 && age==50)delta=75;
      rawR-=delta;
      if(scenario!=4)command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      if(scenario==5 && age==800)Wire.errors[111]=2;
      if(scenario==6 && age==250)Wire.errors[109]=2;
      const size_t first=Wire.packets.size();
      runRosBench();
      for(size_t i=first;i<Wire.packets.size();++i) {
        const auto &packet=Wire.packets[i];
        if(packet.size()!=7 || packet[2]!=109)continue;
        const int duration=256*packet[3]+packet[4];
        assert(duration>0 && age+duration<=(age<250?250:800));
        assert(packet[6]==(age<250?60:39));
      }
      if(age<250)assert(!bench.holding);
      if(age==250 && bench.active)
        assert(bench.holding && bench.holdStartMs==250 && mkeLastPwm[1]==-39);
      if((scenario==0 || scenario==5) && age<800)assert(bench.active);
    }
    assert(rosEStop && !bench.active && !rosMotionActive && !strcmp(rosFault,faults[scenario]));
    assert(stopSent && stopError==(scenario==5?2:0) && bench.stopConfirmed==(scenario!=5));
    assert(!strcmp(bench.state,scenario==0?"DONE":"FAULT"));
    if(scenario==0) {
      assert(bench.elapsedMs==800 && bench.elapsedMs-bench.holdStartMs==550);
      // START_TRACE ends at handoff. Check the actual mock Wire packets for HOLD.
      unsigned tracedHoldWrites=0;
      for(const auto &row:startTrace.rows)
        if(row.channel=='B' && row.mode==109 && row.pwm==-39)++tracedHoldWrites;
      assert(tracedHoldWrites==1);
      unsigned holdWrites=0;
      for(size_t i=0;i<Wire.packets.size();++i) {
        const auto &p=Wire.packets[i];
        if(p.size()!=7 || p[2]!=109 || p[6]!=39)continue;
        const uint32_t age=Wire.packetStartedMs[i]-bench.startedMs;
        const uint32_t duration=256u*p[3]+p[4];
        assert(age==250+50*holdWrites++);
        assert(duration==std::min(160u,800-age-I2C_TIMEOUT_MS));
        if(age<750)assert(duration>50); // Next nominal refresh precedes expiry.
      }
      assert(holdWrites==11);
      assert(bench.hold39.bOk==11 && bench.hold39.maxGapMs==50 && !bench.hold39.gapOverrunMs);
      assert(bench.hold39.minTimerMs==25 && bench.hold39.lastTimerMs==25 && bench.hold39.lastOkMs==1750);
      command("GET,17,HOLD39_DIAG",CommandPort::PiUart);
      assert(!strcmp(rosPendingReply,"HOLD39_DIAG,17,2,11,0,0,50,0,25,25,1750,1750,0,1800,1800,0,1800,1800,0\n"));
    }
    if(scenario==5)assert(bench.hold39.stopError[1]==2 && bench.hold39.bOk==11);
    if(scenario==6)assert(!bench.hold39.bOk && bench.hold39.bFailures==1 && bench.hold39.lastTimerMs==160);
    assert(commands(106)+commands(107)+commands(108)==0 && mkeLastPwm[0]==0);
    assert(motorBSign==-1 && pidRightSign==-1);
  }
  // A delayed refresh can outlive the preceding timer even with positive encoder ticks.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,800,RIGHT_START60_HOLD39",CommandPort::PiUart));
  for(int age : {50,100,150,200,250}) {
    hostMs=1000+age;rawR-=age>=150?8:0;runRosBench();
  }
  assert(bench.holding && bench.hold39.bOk==1);
  command("GET,3,HOLD39_DIAG",CommandPort::PiUart);
  assert(strstr(rosPendingReply,"TRACE_REQUIRES_STOP") && bench.active);
  hostMs=1425;rawR-=8;Wire.transactionMs=3;runRosBench();
  assert(bench.hold39.bOk==2 && bench.hold39.maxWriteMs==3);
  assert(bench.hold39.lastOkMs-bench.hold39.lastOkSendMs==3);
  assert(bench.hold39.maxGapMs>=181 && bench.hold39.gapOverrunMs==bench.hold39.maxGapMs-160);
  hostMs=1450;command("ESTOP,4,1",CommandPort::PiUart);
  assert(bench.hold39.stopSendMs[0]==1450 && bench.hold39.stopReturnMs[0]==1453);
  assert(bench.hold39.stopSendMs[1]==1453 && bench.hold39.stopReturnMs[1]==1456);
  hostMs=1460;command("ESTOP,5,1",CommandPort::PiUart);
  assert(bench.hold39.stopReturnMs[1]==1456 && bench.stopConfirmed);
  // Long profiles share timed renewals, the packet encoder and safety paths.
  for(int pwm : {35,38,39}) for(int scenario=0;scenario<11;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    const auto saved=control;const auto writes=prefs.writes;
    const bool left=pwm==35;
    const int selected=left?0:1, start=left?50:60, drive=left?106:109;
    const std::string profile=(left?"LEFT_START50_HOLD":"RIGHT_START60_HOLD")+std::to_string(pwm)+"_LONG";
    const std::string selector=left?"BENCH_PROFILE_L35_LONG":pwm==38?"BENCH_PROFILE_LONG38":"BENCH_PROFILE_LONG";
    const std::string benchCommand=left?"BENCH,2,L,50,":"BENCH,2,R,60,";
    assert(!command(benchCommand+"800,"+profile,CommandPort::PiUart));
    if (left) {
      assert(!command("BENCH,2,R,50,1825,"+profile,CommandPort::PiUart));
      assert(!command("BENCH,2,L,60,1825,"+profile,CommandPort::PiUart));
    }
    assert(command(benchCommand+"1825,"+profile,CommandPort::PiUart));
    assert(!mkeLastPwm[1-selected] && mkeLastPwm[selected]==(left?start:-start));
    for(int age : {50,100,150,200,250}) {
      hostMs=1000+age;
      if(left) rawL+=age==250?8:0;
      else rawR-=age>=150?8:0;
      if(scenario==9 && age==100) {
        command("ESTOP,4,1",CommandPort::PiUart);
        break;
      }
      runRosBench();
    }
    if(scenario!=9)assert(bench.holding && bench.holdStartMs==250 && mkeLastPwm[selected]==(left?pwm:-pwm));
    for(int age=300;age<=1750 && bench.active;age+=50) {
      if(scenario==4 && age<400)continue;
      const int actual=(scenario==6 && age==1750)?1752:(scenario==8 && age==1750)?1825:age;
      hostMs=1000+actual;
      const int step=scenario==3 && age==300?0:scenario==5 && age==300?90:8;
      if (left) rawL+=step;
      else rawR-=step;
      if(scenario!=1)command("GET,3,"+selector,CommandPort::PiUart);
      else if(age==450) {
        command(pwm==38?"GET,3,BENCH_PROFILE_LONG":"GET,3,BENCH_PROFILE_LONG38",CommandPort::PiUart);
        assert(strstr(rosPendingReply,",3,IDLE,"));
      }
      if(scenario==2 && age==300)Wire.errors[drive]=2;
      if(scenario==7 && age==1750)Wire.errors[110+selected]=2;
      if(scenario==4 && age==400)Wire.transactionMs=4;
      if(scenario==6 && age==1750)Wire.transactionMs=20;
      if(scenario==10 && age==300)command("ESTOP,4,1",CommandPort::PiUart);
      runRosBench();
    }
    const char *faults[]={"NONE","CMD_TIMEOUT_500MS","MKE_I2C_ERROR","PROFILE_HOLD_NO_PROGRESS",
      "PROFILE_HOLD_TIMER_GAP","BENCH_SPEED_OR_DIRECTION","NONE","MKE_STOP_I2C_ERROR",
      "PROFILE_HOLD_DEADLINE","NONE","NONE"};
    assert(rosEStop && !bench.active && !strcmp(rosFault,faults[scenario]));
    assert(stopSent && bench.stopConfirmed==(scenario!=7));
    assert(commands(107)+commands(108)+commands(left?109:106)==0);
    assert(prefs.writes==writes && !memcmp(&saved,&control,sizeof(saved)) && motorBSign==-1 && pidRightSign==-1);
    if(scenario==0 || scenario==6) {
      assert(!strcmp(bench.state,"DONE") && bench.hold39.bOk>20);
      assert(bench.sampleAt>bench.sampleCoverageUntil && bench.coverageUntil==1725);
      command("GET,4,"+selector,CommandPort::PiUart);
      assert(strstr(rosPendingReply,(selector+",4,DONE,HOLD").c_str()));
    }
    if(scenario==4)assert(bench.hold39.bOk==1 && commands(drive)==6);
    if(scenario==9 || scenario==10)assert(!strcmp(bench.state,"ABORTED"));
    for(size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if(p.size()!=7 || p[2]!=drive || p[6]==start)continue;
      assert(p[6]==pwm);
      const unsigned timer=256u*p[3]+p[4];
      assert(timer>0 && Wire.packetStartedMs[i]-bench.startedMs+timer+I2C_TIMEOUT_MS<=1750);
    }
  }
  // SysId uses the long timed path, with separate qualified START and fixed HOLD duties.
  for (bool right : {false,true}) for (int scenario=0;scenario<7;++scenario) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const auto nvsWrites=prefs.writes;const auto saved=control;
    const int active=right?109:106, pwm=right?36:33, cap=right?60:50;
    const std::string prefix=right?"BENCH,2,R,":"BENCH,2,L,";
    const auto request=[&](int start,int hold) {
      return command(prefix+std::to_string(start)+",1825,SYSID_HOLD,"+std::to_string(hold),CommandPort::PiUart);
    };
    assert(!request(cap+1,pwm) && !request(pwm,pwm+1) && !request(pwm+1,pwm));
    if (scenario==1 || scenario==2) {
      assert(command(prefix+std::to_string(pwm)+",250,SYSID_START,"+std::to_string(pwm),CommandPort::PiUart));
    } else assert(request(cap,pwm));
    for (int age=50;age<=1750 && bench.active;age+=50) {
      hostMs=1000+age;
      const int ticks=scenario==2?0:scenario==3 && age==300?70:8;
      if (right) rawR-=ticks;else rawL+=ticks;
      if (scenario==4 && age==300) {if (right) rawL+=6;else rawR+=6;}
      if (scenario==5 && age==300) Wire.errors[active]=2;
      assert(command(scenario==6?"GET,3,BENCH_PROFILE_LONG":"GET,3,BENCH_SYSID",CommandPort::PiUart));runRosBench();
      assert(!commands(right?106:109));
    }
    const char *faults[]={"NONE","NONE","PROFILE_NOT_STARTED","BENCH_SPEED_OR_DIRECTION",
                         "SYSID_OTHER_WHEEL_MOVED","MKE_I2C_ERROR","CMD_TIMEOUT_500MS"};
    assert(rosEStop && stopSent && bench.stopConfirmed && !strcmp(rosFault,faults[scenario]));
    if (scenario==0) {
      assert(!strcmp(bench.state,"DONE") && bench.longHold && bench.holdPwm==pwm && bench.hold39.bOk>20);
      assert(command("GET,5,BENCH_SYSID",CommandPort::PiUart) && strstr(rosPendingReply,",DONE,HOLD,"));
    }
    if (scenario==1) {
      assert(!strcmp(bench.state,"DONE") && !bench.holding && bench.elapsedMs==200);
      assert(command("GET,5,BENCH_SYSID",CommandPort::PiUart) && strstr(rosPendingReply,",DONE,START,"));
    }
    assert(nvsWrites==prefs.writes && !memcmp(&saved,&control,sizeof(saved)) && motorBSign==-1);
  }
  // The 3-second profile checks lease continuity across START, HOLD and the terminal clip.
  for (bool right : {false,true}) for (int scenario=0;scenario<11;++scenario) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const auto saved=control;const auto nvsWrites=prefs.writes;
    const int drive=right?109:106, opposite=right?106:109, pwm=right?37:33, start=right?60:50;
    const std::string prefix=right?"BENCH,2,R,60,":"BENCH,2,L,50,";
    const std::string suffix=",SYSID_HOLD_3S,"+std::to_string(pwm);
    assert(!command(prefix+"1825"+suffix,CommandPort::PiUart));
    assert(command(prefix+"3325"+suffix,CommandPort::PiUart));
    const uint32_t started=bench.startedMs;
    for (int age=50;age<=3150 && bench.active;age+=50) {
      if (scenario==5 && age>=200 && age<350) continue;
      const int actual=age==3150 && scenario==6?3176:age==3150 && scenario==8?3325:age;
      hostMs=started+actual;
      const int ticks=(scenario==2 && age==200) || (scenario==9 && age<150)?0:8;
      if (right) rawR-=ticks; else rawL+=ticks;
      assert(command(scenario==1?"GET,3,BENCH_SYSID":"GET,3,BENCH_SYSID_3S",CommandPort::PiUart));
      if (scenario==3 && age==200) Wire.errors[drive]=2;
      if (scenario==10 && age==200) Wire.commandLatency[drive]=26;
      if (scenario==4 && age==3150) Wire.errors[right?111:110]=2;
      if (scenario==7 && age==200) command("ESTOP,4,1",CommandPort::PiUart);
      runRosBench();
    }
    const char *faults[]={"NONE","CMD_TIMEOUT_500MS","PROFILE_HOLD_NO_PROGRESS","MKE_I2C_ERROR",
      "MKE_STOP_I2C_ERROR","PROFILE_HOLD_TIMER_GAP","PROFILE_HOLD_DEADLINE","NONE","PROFILE_HOLD_DEADLINE",
      "PROFILE_HOLD_TIMER_GAP","PROFILE_HOLD_TIMER_GAP"};
    assert(!bench.active && rosEStop && !strcmp(rosFault,faults[scenario]));
    assert(stopSent && bench.stopConfirmed==(scenario!=4) && !commands(opposite));
    assert(prefs.writes==nvsWrites && !memcmp(&saved,&control,sizeof(saved)) && motorBSign==-1);
    if (scenario==0) {
      assert(!strcmp(bench.state,"DONE") && bench.holdStartMs==150 && bench.elapsedMs==3150);
      assert(bench.coverageUntil==3125 && bench.hold39.bOk>=58);
      assert(command("GET,5,BENCH_SYSID_3S",CommandPort::PiUart) && strstr(rosPendingReply,",DONE,HOLD,"));
    }
    if (scenario==5) assert(bench.hold39.bOk==1 && commands(drive)==4);
    if (scenario==9) assert(bench.hold39.bOk==0 && commands(drive)==5);
    if (scenario==7) assert(!strcmp(bench.state,"ABORTED"));
    uint32_t expiry=0;
    for (size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if (p.size()!=7 || p[2]!=drive) continue;
      const uint32_t sent=Wire.packetStartedMs[i]-started;
      const uint32_t timer=256u*p[3]+p[4];
      assert(timer>0 && timer<=160 && (!expiry || sent+I2C_TIMEOUT_MS<=expiry));
      assert((p[6]==start || p[6]==pwm) && sent+timer+I2C_TIMEOUT_MS<=(p[6]==start?250u:3150u));
      expiry=sent+timer;
    }
  }
  // Exercise the terminal STOP check at the boundary, including millis wrap.
  for (int scenario=0;scenario<5;++scenario) {
    fresh();
    strcpy(rosFault,scenario==4?"RIGHT_WHEEL_STALL":"NONE");
    rosEStop=false;
    bench.active=bench.longHold=true;bench.side=1;bench.state="DONE";
    bench.startedMs=UINT32_MAX-1000;
    hostMs=bench.startedMs+((scenario==1 || scenario==4)?1822u:1821u);
    Wire.transactionMs=2;
    if(scenario==2 || scenario==3)Wire.errors[111]=scenario==2?2:5;
    rosStop(true);
    const char *faults[]={"NONE","PROFILE_STOP_DEADLINE","MKE_STOP_I2C_ERROR",
      "MKE_STOP_I2C_ERROR","RIGHT_WHEEL_STALL"};
    assert(rosEStop && !bench.active && !strcmp(rosFault,faults[scenario]));
    assert(!strcmp(bench.state,scenario==0?"DONE":"FAULT") && commands(110)==1 && commands(111)==1);
    assert(bench.stopConfirmed==(scenario!=2 && scenario!=3));
    for(uint32_t delay : {0u,3000u}) {
      hostMs+=delay;
      const int a=commands(110), b=commands(111);
      command("ESTOP,3,1",CommandPort::PiUart);
      assert(commands(110)==a+1 && commands(111)==b+1 && rosEStop);
      assert(!strcmp(rosFault,faults[scenario]));
    }
    if(scenario==0) {
      command("GET,4,DIAG",CommandPort::PiUart);
      assert(strstr(rosPendingReply,",1,0,0,NONE,1,0,"));
      assert(command("ESTOP,5,0",CommandPort::PiUart) && !rosEStop);
      assert(command("BENCH,6,R,60,1825,RIGHT_PWM3839_CONTROL010",CommandPort::PiUart));
      assert(bench.active && !strcmp(rosFault,"NONE"));
      // A repeated STOP must also keep reporting a fresh write failure.
      command("ESTOP,7,1",CommandPort::PiUart);
      Wire.errors[111]=2;
      command("ESTOP,8,1",CommandPort::PiUart);
      assert(!bench.stopConfirmed && !strcmp(rosFault,"MKE_STOP_I2C_ERROR"));
    }
  }
  for(int scenario=0;scenario<16;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,1825,RIGHT_PWM3839_CONTROL010",CommandPort::PiUart));
    for(int age : {50,100,150,200,250}) {
      if ((scenario<13 && age>200) || (scenario==13 && age>150))break;
      hostMs=1000+age+(scenario>=13 && age<250?1:0);
      const int delta=scenario>=13?(age==50?9:age==100?27:scenario==13?41:0):
        scenario==4?90:scenario==11?35:age>=(scenario==12?150:100)?8:0;
      rawR-=delta;
      if(scenario==15 && age==100)Wire.errors[109]=2;
      runRosBench();
      if(scenario>=13 && bench.active && age<=100) {
        assert(!bench.holding && mkeLastPwm[1]==(age==50?-60:-38));
        assert(bench.startPositiveSamples==(age==50?1:2) && commands(111)==1);
      }
      if(!bench.active)break;
    }
    if(scenario>=13) {
      if (scenario==13) {
        assert(bench.holding && bench.holdStartMs==151 && bench.ticks==77);
        assert(bench.samplePwm==38 && mkeLastPwm[1]==-38 && commands(111)==1);
        command("ESTOP,4,1",CommandPort::PiUart);
      } else {
        assert(!bench.holding && !bench.active);
        assert(!strcmp(rosFault,scenario==14?"PROFILE_NOT_STARTED":"MKE_I2C_ERROR"));
      }
      for(size_t i=0;i<Wire.packets.size();++i) {
        const auto &p=Wire.packets[i];
        if(p.size()==7 && p[2]==109 && Wire.packetStartedMs[i]>=1101)assert(p[6]==38);
      }
      assert(rosEStop && bench.stopConfirmed);
      continue;
    }
    if(scenario==11) {
      assert(bench.holding && bench.benchFilteredMps>.105f && mkeLastPwm[1]==-38);
      command("ESTOP,4,1",CommandPort::PiUart);
      assert(rosEStop && bench.stopConfirmed);
      continue;
    }
    if(scenario==12) {
      assert(!bench.holding);
      hostMs=1250;rawR-=8;
      const int writes=commands(109);runRosBench();
      assert(rosEStop && !bench.active && bench.stopConfirmed && commands(109)==writes);
      assert(!strcmp(rosFault,"PROFILE_HOLD_TIMER_GAP"));
      continue;
    }
    if(scenario!=4)assert(bench.holding && mkeLastPwm[1]==-38 && !pTrialOverride);
    for(int age=250;age<=1700 && bench.active;age+=50) {
      if(scenario==7 && age<400)continue;
      hostMs=1000+((scenario==8 && age==1700)?1825:(scenario==9 && age==1700)?1703:age);
      rawR-=scenario==2?0:scenario==3?1:age<=350?20:age<=500?32:23;
      if(scenario!=1)command("GET,3,BENCH_PWM3839",CommandPort::PiUart);
      if(scenario==5 && age==250)Wire.errors[109]=2;
      if(scenario==6 && age==250)Wire.errors[110]=2;
      if(scenario==10 && age==1700)Wire.errors[111]=2;
      runRosBench();
      if(scenario==0 && age<1700) {
        const bool highCommand=age>=350 && age<500;
        assert(bench.active && mkeLastPwm[0]==0 && mkeLastPwm[1]==(highCommand?-39:-38));
        if (age==450)assert(bench.benchFilteredMps>PWM_CONTROL_HIGH && bench.controlSwitches==1);
      }
    }
    const char *faults[]={"NONE","CMD_TIMEOUT_500MS","PROFILE_HOLD_NO_PROGRESS","RIGHT_WHEEL_STALL",
      "BENCH_SPEED_OR_DIRECTION","MKE_I2C_ERROR","MKE_I2C_ERROR","PROFILE_HOLD_TIMER_GAP",
      "PROFILE_HOLD_DEADLINE","NONE","MKE_STOP_I2C_ERROR"};
    assert(!bench.active && rosEStop && !strcmp(rosFault,faults[scenario]));
    assert(stopSent && bench.stopConfirmed==(scenario!=6 && scenario!=10) && Wire.timeoutMs==I2C_TIMEOUT_MS);
    if(scenario==0 || scenario==9) {
      assert(!strcmp(bench.state,"DONE") && bench.controlSwitches==2);
      command("GET,4,BENCH_PWM3839",CommandPort::PiUart);
      assert(strstr(rosPendingReply,"BENCH_PWM3839,4,DONE,HOLD"));
      assert(std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==27);
    }
    if(scenario==6 || scenario==7)assert(bench.hold39.bOk==1 && commands(109)==5);
    for(size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if(p.size()!=7 || p[2]!=109)continue;
      assert(p[6]==60 || p[6]==38 || p[6]==39);
      const unsigned duration=256u*p[3]+p[4];
      assert(duration>0 && Wire.packetStartedMs[i]-bench.startedMs+duration+10<=(p[6]==60?250:1700));
    }
  }
  for(int scenario=0;scenario<13;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,1825,RIGHT_START60_TRIM38_FIRST",CommandPort::PiUart));
    const int initialBStops=commands(111);
    hostMs=1000+(scenario==6?101:51);
    rawR-=scenario==2?-9:scenario==3?0:9;
    if(scenario==4)Wire.errors[109]=2;
    runRosBench();
    if(bench.active) {
      assert(bench.startTrimmed && !bench.holding && bench.startPositiveSamples==1);
      assert(bench.samplePwm==60 && mkeLastPwm[1]==-38 && commands(111)==initialBStops);
      hostMs=scenario==7?1221:1101;rawR-=scenario==1?0:8;
      if(scenario==5)command("ESTOP,3,1",CommandPort::PiUart);
      runRosBench();
    }
    if(bench.active) {
      assert(!bench.holding && bench.startPositiveSamples==2);
      hostMs=1151;rawR-=8;runRosBench();
      assert(bench.holding && bench.holdStartMs==151 && bench.ticks==25);
      assert(bench.samplePwm==38 && mkeLastPwm[1]==-38 && commands(111)==initialBStops);
      if(scenario==0) {
        const size_t packets=Wire.packets.size();
        command("GET,7,TRIM38_DIAG",CommandPort::PiUart);
        assert(strstr(rosPendingReply,"TRACE_REQUIRES_STOP") && Wire.packets.size()==packets);
      }
      if(scenario==8)command("STOP,4",CommandPort::PiUart);
      for(int age=201;age<=1651 && bench.active;age+=50) {
        if(scenario==12 && age>751 && age<901)continue;
        hostMs=1000+((scenario==11 && age==901)?908:(scenario==12 && age==901)?918:age);
        if(!((scenario==11 || scenario==12) && age==901))rawR-=20;
        if(scenario==10 && age==901)Wire.errors[109]=2;
        if(scenario!=9)command("GET,3,BENCH_TRIM38_FIRST",CommandPort::PiUart);
        runRosBench();
      }
    }
    const char *faults[]={"NONE","PROFILE_NOT_STARTED","BENCH_SPEED_OR_DIRECTION",
      "PROFILE_NOT_STARTED","MKE_I2C_ERROR","NONE","PROFILE_NOT_STARTED","PROFILE_HOLD_TIMER_GAP","NONE",
      "CMD_TIMEOUT_500MS","MKE_I2C_ERROR","PROFILE_HOLD_NO_PROGRESS","PROFILE_HOLD_NO_PROGRESS"};
    assert(!bench.active && !strcmp(rosFault,faults[scenario]) && bench.stopConfirmed);
    assert(rosEStop==(scenario!=8) && !bench.controlSwitches);
    if(scenario==0) {
      assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==1651);
      assert(commands(111)==initialBStops+1);
      assert(bench.hold39.bOk>=15 && bench.coverageUntil-bench.hold39.lastOkTimerMs>=851);
      assert(bench.hold39.maxGapMs==50 && bench.hold39.gapOverrunMs==0);
    }
    if(scenario==10)assert(bench.hold39.bOk>=15 && bench.hold39.bFailures==1);
    if(scenario==11 || scenario==12) {
      assert(bench.benchDelta==0 && bench.hold39.bOk>1 && !bench.hold39.bFailures);
      assert((bench.sampleAt<bench.sampleCoverageUntil)==(scenario==11));
    }
    if(scenario==0 || scenario>=10) {
      const size_t packets=Wire.packets.size();
      command("GET,8,TRIM38_DIAG",CommandPort::PiUart);
      assert(strstr(rosPendingReply,"TRIM38_DIAG,8,2,") && Wire.packets.size()==packets);
    }
    bool trimmed=false;
    unsigned holdExpiry=0;
    for(size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if(p.size()!=7 || p[2]!=109)continue;
      if(p[6]==38)trimmed=true;
      else assert(p[6]==60 && !trimmed);
      const unsigned timer=256u*p[3]+p[4];
      const unsigned age=Wire.packetStartedMs[i]-bench.startedMs;
      assert(timer>0 && age+timer+PWM_CONTROL_B_I2C_MS<=(age<151?250:1651));
      if(scenario==0 && age>=151) {
        if(holdExpiry)assert(age<=holdExpiry);
        holdExpiry=age+timer;
      }
    }
    if(scenario==0)assert(holdExpiry>=151+700);
  }
  // LEFT uses the same trim gate but renews the timed lease on A, never B.
  const char *leftTrimFaults[]={"NONE","PROFILE_NOT_STARTED","BENCH_SPEED_OR_DIRECTION",
    "PROFILE_NOT_STARTED","MKE_I2C_ERROR","MKE_I2C_ERROR","PROFILE_HOLD_TIMER_GAP",
    "CMD_TIMEOUT_500MS","PROFILE_HOLD_NO_PROGRESS","NONE","BENCH_SPEED_OR_DIRECTION"};
  for(int scenario=0;scenario<11;++scenario) {
    fresh(); assert(command("ESTOP,1,0",CommandPort::PiUart));
    const uint32_t started=scenario==0?UINT32_MAX-80:1000;
    hostMs=started;
    const size_t writes=prefs.writes;
    assert(!command("BENCH,2,R,60,1825,LEFT_START60_TRIM38_FIRST",CommandPort::PiUart));
    assert(!command("BENCH,2,L,50,1825,LEFT_START60_TRIM38_FIRST",CommandPort::PiUart));
    assert(command("GET,2,BENCH_L60_TRIM38_FIRST",CommandPort::PiUart));
    assert(strstr(rosPendingReply,"BENCH_L60_TRIM38_FIRST,2,IDLE,"));
    // A configured LEFT encoder sign is applied to the raw counter as on the production path.
    if(scenario==0)encLSign=-1;
    assert(command("BENCH,2,L,60,1825,LEFT_START60_TRIM38_FIRST",CommandPort::PiUart));
    assert(bench.active && mkeLastPwm[0]==60 && mkeLastPwm[1]==0 && motorBSign==-1);
    const int stopA=commands(110);
    for(unsigned age=50;age<=1650 && bench.active;age+=50) {
      hostMs=started+age;
      if(age==450 && scenario==6)hostMs+=110; // Previously issued 160 ms lease cannot be renewed.
      const int delta=age==50?(scenario==1?6:scenario==2?-9:9):scenario==3?3:
        age<=150?8:age==450 && scenario==8?0:age==450 && scenario==10?80:23;
      rawL+=delta*encLSign;
      if(scenario==4 && age==450)Wire.errors[106]=2;
      if(scenario==5 && age==450)Wire.errors[111]=2;
      const int driveCount=commands(106);
      const uint32_t heartbeat=rosLastVelocityMs;
      if(scenario!=7)assert(command("GET,3,BENCH_L60_TRIM38_FIRST",CommandPort::PiUart));
      else {
        assert(command("GET,3,BENCH_TRIM38_FIRST",CommandPort::PiUart));
        assert(strstr(rosPendingReply,",IDLE,") && rosLastVelocityMs==heartbeat);
      }
      if(scenario==9 && age==450)assert(command("ESTOP,4,1",CommandPort::PiUart));
      runRosBench();
      if(age==450 && (scenario==5 || scenario==6 || scenario==8 || scenario==9 || scenario==10))
        assert(commands(106)==driveCount);
      if(bench.active && age==50)assert(mkeLastPwm[0]==38 && bench.startTrimmed && !bench.holding);
      if(bench.active && age==100)assert(bench.startPositiveSamples==2 && !bench.holding);
      if(bench.active && age==150 && scenario!=3)
        assert(bench.holding && bench.ticks==25 && bench.holdStartMs==150);
    }
    assert(!bench.active && rosEStop && !strcmp(rosFault,leftTrimFaults[scenario]));
    assert(stopSent && bench.stopConfirmed==(scenario!=5) && Wire.timeoutMs==I2C_TIMEOUT_MS);
    assert(prefs.writes==writes && commands(110)==stopA+1 && commands(107)==0 && commands(108)==0 && commands(109)==0);
    assert(startTrace.frozen && startTrace.count<START_TRACE_CAPACITY);
    assert(command("GET,5,START_TRACE",CommandPort::PiUart) && strstr(rosPendingReply,",BENCH_LEFT,"));
    assert(command("GET,6,START_TRACE,2",CommandPort::PiUart));
    assert(strstr(rosPendingReply,",A,106,60,160,0,"));
    const auto frozen=startTrace;
    assert(command("ESTOP,7,1",CommandPort::PiUart));
    assert(!memcmp(&frozen,&startTrace,sizeof(frozen)));
    if(scenario==0) {
      assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==1650);
      assert(bench.hold39.bOk>=15 && bench.hold39.maxGapMs==50 && bench.hold39.gapOverrunMs==0);
      unsigned expiry=0;
      for(size_t i=0;i<Wire.packets.size();++i) {
        const auto &p=Wire.packets[i];
        if(p.size()!=7 || p[2]!=106)continue;
        const unsigned age=Wire.packetStartedMs[i]-bench.startedMs;
        const unsigned timer=256u*p[3]+p[4];
        assert(p[6]==(age==0?60:38) && timer>0);
        if(expiry)assert(age<=expiry);
        expiry=age+timer;
        assert(expiry+PWM_CONTROL_B_I2C_MS<=(age<150?250:1650));
      }
      assert(expiry>=150+700);
    }
  }
  // Real ISR counters wrap in both directions; signed arithmetic must never overflow.
  abL=abR=0;countL=INT32_MAX;countR=INT32_MIN;
  hostLeftAB=2;hostRightAB=1;encoderL6();encoderR5();
  assert(countL==INT32_MIN && countR==INT32_MAX);
  // Both opt-ins use VEL for motion and heartbeat, with a bounded shared PID run.
  for(bool right : {false,true}) for(int scenario=0;scenario<21;++scenario) {
    const char *coast=right?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST";
    const char *other=right?"LEFT_UNCOMMANDED_MOTION":"RIGHT_UNCOMMANDED_MOTION";
    const char *faults[]={"NONE","PROFILE_NOT_STARTED",coast,
      right?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL","CMD_TIMEOUT_500MS","CMD_TIMEOUT_500MS","MKE_I2C_ERROR",
      "MKE_I2C_ERROR",right?"RIGHT_OVERSPEED":"LEFT_OVERSPEED","NONE","PROTOCOL_WHILE_ACTIVE","PROFILE_HOLD_TIMER_GAP",
      coast,"NONE",other,other,"NONE","NONE",coast,coast,coast};
    const int cap=right?45:36, ff=right?38:33, motorSign=right?-1:1, drive=right?109:106;
    const std::string setup=right?"BENCH,2,R,60,3000,RIGHT_VEL_TRIAL010,":"BENCH,2,L,60,3000,LEFT_VEL_TRIAL010,";
    const char *vel=right?"VEL,3,0,.10":"VEL,3,.10,0";
    const char *status=right?"GET,5,RIGHT_PI_TRIAL":"GET,5,LEFT_PI_TRIAL";
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const auto leftBefore=control.wheel[0], rightBefore=control.wheel[1];
    const auto writes=prefs.writes;
    assert(!command(setup+"65,35,"+std::to_string(cap+1),CommandPort::PiUart));
    if(right) {
      const int previousSign=pidRightSign;
      pidRightSign=1;
      assert(!command(setup+"65,35,38",CommandPort::PiUart));
      pidRightSign=previousSign;
      assert(!command("BENCH,2,L,60,3000,RIGHT_VEL_TRIAL010,65,35,38",CommandPort::PiUart));
    }
    for(const char *invalid : {"65,0,33","101,35,33","65,61,33","65,35,19","65,35,33,1"}) {
      assert(!command(setup+invalid,CommandPort::PiUart));
      assert(!bench.active && !pTrialOverride && commands(drive)==0 && prefs.writes==writes);
    }
    const bool saturated=scenario==13;
    const std::string params=saturated?"100,60,"+std::to_string(cap):"65,35,"+std::to_string(ff);
    assert(command(setup+params,CommandPort::PiUart));
    assert(control.wheel[right].kp==(saturated?100:65) && control.wheel[right].ki==(saturated?60:35) &&
           control.wheel[right].minimum==(saturated?cap:ff) && control.wheel[right].kd==0);
    hostMs=1050;runRosBench();runRosMotorAndWatchdog();
    assert(bench.waitingVel && commands(drive)==0 && !rosMotionActive);
    if(scenario!=4) {
      assert(command(vel,CommandPort::PiUart));
      assert(commands(drive)==0); // Actual VEL accepted before START can drive.
      runRosBench();
      assert(commands(drive)==1 && mkeLastPwm[right]==motorSign*60);
    }
    for(unsigned age=50;age<=3000 && bench.active;age+=50) {
      hostMs=1050+age;
      if(scenario==16 && age>=150)++hostMs;
      if(scenario==17 && age>=1750)hostMs+=age==1750?27:28;
      if(scenario==18 && age>=200)hostMs+=(age-150)/50;
      if(scenario==19 && age>=200)++hostMs;
      if(scenario==20 && age>=100)hostMs+=age==100?1:2;
      if(scenario==11 && age>350 && age<500)continue;
      if(scenario==11 && age==500)hostMs+=20;
      const int delta=age==50?(scenario==1?6:9):age==100?(scenario==20?26:17):
        age==150?(scenario==12?27:scenario==16 || scenario==20?26:25):
        age>=200 && scenario==3?0:age==200 && scenario==2?27:age==200 && scenario==8?80:
        ((scenario==17 && age==1800) || (scenario==18 && age>=200) || (scenario==19 && age==200))?26:saturated?16:22;
      if(right)rawR-=delta;else rawL+=delta;
      if ((scenario==14 && age==50) || (scenario==15 && age==200)) {
        if (right) rawL+=6;else rawR-=6;
      }
      if(scenario==17 && age==1800)wheels[right].measured=.102735f;
      if(scenario==19 && age==200)wheels[right].measured=.1104f;
      if(scenario==6 && age==200)Wire.errors[drive]=2;
      if(scenario==7 && age==200)Wire.errors[right?110:111]=2;
      if(scenario==9 && age==200)assert(command("VEL,4,0,0",CommandPort::PiUart));
      if(scenario==10 && age==200)assert(!command("VEL,4,.10,.10",CommandPort::PiUart));
      const auto heartbeat=rosLastVelocityMs;
      assert(command(status,CommandPort::PiUart));
      assert(std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==18);
      assert(command("GET,6,BENCH",CommandPort::PiUart));
      assert(rosLastVelocityMs==heartbeat);
      if(bench.active && scenario!=4 && (scenario!=5 || age<=150) && age<2800)
        assert(command(vel,CommandPort::PiUart));
      const int before=commands(drive);
      runRosBench();runRosMotorAndWatchdog();
      if ((scenario==7 && age==200) || (scenario==14 && age==50) || (scenario==15 && age==200))
        assert(!bench.active && commands(drive)==before);
      if(bench.active && scenario!=4 && age==50)
        assert(bench.startTrimmed && mkeLastPwm[right]==motorSign*38 && !bench.holding);
      if(bench.active && scenario!=4 && age==150)
        assert(bench.holding && rosMotionActive && rosLeftMps==(right?0:.10f) && rosRightMps==(right?.10f:0) &&
               control.wheel[right].maximum==cap && mkeLastPwm[right]==motorSign*(right?38:saturated?cap:ff));
      if(bench.active && saturated && age>150)
        assert(abs(mkeLastPwm[right])<=cap && (right?abs(mkeLastPwm[right])>=38:mkeLastPwm[right]==cap) && wheels[right].integral==0);
      if((scenario==16 && age==150) || (scenario==17 && age==1800)) {
        assert(bench.active && bench.holding && !bench.piCoasting);
        assert(fabsf(bench.lastMps-.11110f)<.00001f);
        if (scenario==17) {
          assert(bench.elapsedMs==1828 && fabsf(bench.benchFilteredMps-.10556f)<.00001f);
          assert(fabsf(wheels[right].coastQuantum-PI_F*.065f/937/.051f)<.000001f);
        }
      }
      if(scenario==18 && age==250)assert(bench.active && wheels[right].coastExcessMs>=50);
    }
    assert(!bench.active && rosEStop && !rosMotionActive && !strcmp(rosFault,faults[scenario]));
    assert(!pTrialOverride && pTrialSide==-1 && prefs.writes==writes);
    assert(!memcmp(&control.wheel[0],&leftBefore,sizeof(WheelConfig)) &&
           !memcmp(&control.wheel[1],&rightBefore,sizeof(WheelConfig)) && motorBSign==-1);
    assert(stopSent && bench.stopConfirmed==(scenario!=7) && commands(110)>0 && commands(111)>0);
    assert(commands(107)==0 && commands(108)==0 && commands(right?106:109)==0);
    if(scenario==0) {
      assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==3000);
      assert(bench.controlLeaseUntil==3000-PWM_CONTROL_B_I2C_MS);
      assert(bench.piIntegralPwm>0 && !bench.piCoasting);
    }
    if(scenario==2 || scenario==12 || scenario>=18)assert(bench.piCoasting);
    if(scenario==4)assert(commands(drive)==0);
    if(scenario==12)assert(commands(drive)==3); // Overspeed at handoff: no feedback drive.
    const int drives=commands(drive);
    assert(!command(vel,CommandPort::PiUart));
    assert(command("GET,7,PI_TRIAL_FAULT",CommandPort::PiUart));
    const auto faultFrame=std::string(",1,2,")+(right?"R,":"L,")+faults[scenario]+",";
    assert(strstr(rosPendingReply,faultFrame.c_str()));
    runRosBench();runRosMotorAndWatchdog();assert(commands(drive)==drives);
    for(size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if(p.size()!=7 || p[2]!=drive)continue;
      assert(i>0 && Wire.packets[i-1][2]==(right?110:111));
      const auto age=Wire.packetStartedMs[i]-bench.startedMs;
      const unsigned timer=256u*p[3]+p[4];
      assert(timer>0 && age+timer+PWM_CONTROL_B_I2C_MS<=(age<150?250:3000));
      assert(age==0?p[6]==60:age<150?p[6]==38:p[6]>0 && p[6]<=cap);
    }
  }
  // Normal VEL with one calibrated RAM session, never the BENCH runner.
  for(bool production : {false,true}) for(int scenario=0;scenario<(production?12:13);++scenario) {
    fresh();
    const auto leftBefore=control.wheel[0], rightBefore=control.wheel[1];
    const auto writes=prefs.writes;
    const bool left=scenario!=1, right=scenario!=0;
    const char *vel=left?(right?"VEL,4,.10,.10":"VEL,4,.10,0"):"VEL,4,0,.10";
    const char *faults[]={"NONE","NONE","NONE","LEFT_WHEEL_STALL","RIGHT_WHEEL_STALL",
      "MKE_I2C_ERROR","MKE_I2C_ERROR","CMD_TIMEOUT_500MS","PROTOCOL_WHILE_ACTIVE","NONE",
      "RIGHT_PROFILE_NOT_STARTED","MKE_STOP_I2C_ERROR","CAL_VEL_TIMER_GAP"};
    assert(!command("CAL_VEL,1",CommandPort::PiUart));
    if(production)assert(command("ESTOP,2,0,PROD",CommandPort::PiUart));
    else {
      assert(command("ESTOP,2,0",CommandPort::PiUart));
      assert(command("CAL_VEL,3",CommandPort::PiUart));
    }
    assert(calVel.state==CalVelState::READY && calVel.production==production);
    runRosMotorAndWatchdog();assert(commands(106)==0 && commands(109)==0);
    if(scenario==8)assert(!command("VEL,4,-.10,.10",CommandPort::PiUart));
    else {
      assert(command(vel,CommandPort::PiUart));
      runRosMotorAndWatchdog();
      assert(commands(106)==left && commands(109)==right && !bench.active);
      assert(mkeLastPwm[0]==(left?60:0) && mkeLastPwm[1]==(right?-60:0));
    }
    const int startStopsA=commands(110),startStopsB=commands(111);
    const unsigned finish=production?4000:3000;
    for(unsigned age=50;age<=finish && calVel.active();age+=50) {
      hostMs=1000+age;
      if(scenario==12 && age>=2800 && age<3000) {
        assert(command(vel,CommandPort::PiUart));continue;
      }
      if(left && !(scenario==3 && age>=250))rawL+=age<=150?9:22;
      if(right && !(scenario==4 && age>=250))rawR-=age==50?8:age<=150?(scenario==10?0:3):age==200?10:22;
      if(scenario==5 && age==200)Wire.errors[106]=2;
      if(scenario==6 && age==200)Wire.errors[109]=2;
      if(scenario==11 && age==finish)Wire.errors[111]=2;
      if((scenario==9 && age==200) || (production && age==finish))
        assert(command("STOP,5",CommandPort::PiUart));
      const auto heartbeat=rosLastVelocityMs;
      assert(command("GET,6,CAL_VEL",CommandPort::PiUart));
      assert(std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==23);
      assert(rosLastVelocityMs==heartbeat);
      if(calVel.active() && age<(production?finish:2800) && (scenario!=7 || age<=150))
        assert(command(vel,CommandPort::PiUart));
      const int beforeB=commands(109);
      runRosMotorAndWatchdog();
      if(scenario==5 && age==200)assert(commands(109)==beforeB);
      if(calVel.active()) {
        if(left)assert(commands(110)==startStopsA);
        if(right)assert(commands(111)==startStopsB);
        if(age==150) {
          if(left)assert(calVel.wheel[0].stage==CalWheelStage::FEEDBACK && mkeLastPwm[0]==33);
          if(right)assert(calVel.wheel[1].stage==CalWheelStage::TRIM && mkeLastPwm[1]==-38);
        }
        if(age==200 && right)assert(calVel.wheel[1].stage==CalWheelStage::FEEDBACK && mkeLastPwm[1]==-38);
        if(age==250 && right)assert(wheels[1].coastQuantum>0);
      }
      if(production && scenario<3 && age==3050)assert(calVel.active());
    }
    assert(rosEStop && !rosMotionActive && !calVel.armed() && !strcmp(rosFault,faults[scenario]));
    assert(stopSent && calVel.stopAck==(scenario!=11) && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
    assert(scenario==8 || (commands(110)>startStopsA && commands(111)>startStopsB));
    assert(!memcmp(&control.wheel[0],&leftBefore,sizeof(WheelConfig)) &&
           !memcmp(&control.wheel[1],&rightBefore,sizeof(WheelConfig)) && prefs.writes==writes && motorBSign==-1);
    if(scenario<3) {
      assert(calVel.state==(production?CalVelState::ABORTED:CalVelState::DONE));
      assert(calVel.sampleMs==(production?3950:3000));
    }
    if(scenario==9)assert(calVel.state==CalVelState::ABORTED);
    const int drives=commands(106)+commands(109);
    assert(!command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(commands(106)+commands(109)==drives);
    for(size_t i=0;i<Wire.packets.size();++i) {
      const auto &p=Wire.packets[i];
      if(p.size()!=7 || (p[2]!=106 && p[2]!=109))continue;
      const bool isRight=p[2]==109;
      const auto age=Wire.packetStartedMs[i]-calVel.startedMs;
      const unsigned timer=256u*p[3]+p[4];
      const bool starting=age<(isRight?200:150);
      assert(timer>0 && timer<=ROS2_MKE_RUN_MS);
      if(starting || !production)assert(age+timer+PWM_CONTROL_B_I2C_MS<=(starting?250:3000));
      if(production && scenario==7 && age>150)assert(age+timer+PWM_CONTROL_B_I2C_MS<=650);
      assert(starting?(p[6]==(age==0?60:38)):p[6]<=(isRight?45:36));
    }
  }
  // Reproduce both wheels from both_vel010_ram_1795407727041461409_0.csv.
  // Recorded encoder inputs are fixed; replay does not predict the motor response to another PWM.
  {
    struct RecordedWheel { int delta, pwm; float raw, filtered, integral; };
    const struct { uint32_t ms; RecordedWheel wheel[2]; } trace[]={
      {55,{{11,38,0.04610f,0.01577f,0.00000f},{11,38,0.04701f,0.01588f,0.00000f}}},
      {106,{{22,38,0.09401f,0.04220f,0.00000f},{22,38,0.09401f,0.04227f,0.00000f}}},
      {156,{{25,33,0.10897f,0.06445f,0.00000f},{20,38,0.08717f,0.05723f,0.00000f}}},
      {207,{{26,32,0.11110f,0.08021f,0.00000f},{22,40,0.09401f,0.06966f,0.05416f}}},
      {258,{{24,32,0.10256f,0.08776f,0.00000f},{24,38,0.10256f,0.08077f,0.05416f}}},
      {308,{{23,32,0.10025f,0.09192f,0.00000f},{24,38,0.10461f,0.08871f,0.05416f}}},
      {359,{{22,33,0.09401f,0.09263f,0.01316f},{24,38,0.10256f,0.09339f,0.05416f}}},
      {410,{{22,33,0.09401f,0.09309f,0.02549f},{25,38,0.10683f,0.09793f,0.05416f}}},
      {460,{{22,33,0.09589f,0.09403f,0.03594f},{24,38,0.10461f,0.10016f,0.05389f}}},
      {511,{{22,33,0.09401f,0.09402f,0.04661f},{25,38,0.10683f,0.10241f,0.04959f}}},
      {562,{{23,33,0.09828f,0.09546f,0.05472f},{25,38,0.10683f,0.10390f,0.04262f}}},
      {612,{{23,33,0.10025f,0.09706f,0.05472f},{25,37,0.10897f,0.10559f,0.03284f}}},
      {663,{{22,33,0.09401f,0.09603f,0.06181f},{26,37,0.11110f,0.10745f,0.01954f}}},
      {714,{{24,33,0.10256f,0.09823f,0.06181f},{26,37,0.11110f,0.10869f,0.00403f}}},
      {764,{{22,33,0.09589f,0.09745f,0.06627f},{25,37,0.10897f,0.10878f,-0.01133f}}},
      {815,{{22,33,0.09401f,0.09629f,0.07289f},{25,37,0.10683f,0.10812f,-0.02583f}}},
      {866,{{23,33,0.09828f,0.09696f,0.07831f},{26,37,0.11110f,0.10913f,-0.04212f}}},
      {916,{{22,33,0.09589f,0.09661f,0.08425f},{24,37,0.10461f,0.10762f,-0.05546f}}},
      {967,{{22,33,0.09401f,0.09573f,0.09187f},{26,37,0.11110f,0.10880f,-0.07116f}}},
      {1018,{{22,33,0.09401f,0.09515f,0.10053f},{25,37,0.10683f,0.10813f,-0.08568f}}},
      {1068,{{21,34,0.09153f,0.09394f,0.11113f},{25,37,0.10897f,0.10841f,-0.10040f}}},
      {1119,{{22,34,0.09401f,0.09397f,0.12190f},{24,37,0.10256f,0.10643f,-0.11188f}}},
      {1170,{{22,34,0.09401f,0.09398f,0.13265f},{24,37,0.10256f,0.10512f,-0.12103f}}},
      {1220,{{22,33,0.09589f,0.09462f,0.14207f},{24,37,0.10461f,0.10495f,-0.12969f}}},
      {1271,{{23,33,0.09828f,0.09586f,0.14946f},{23,37,0.09828f,0.10270f,-0.13451f}}},
      {1321,{{22,33,0.09589f,0.09587f,0.15670f},{23,37,0.10025f,0.10188f,-0.13781f}}},
      {1372,{{22,33,0.09401f,0.09524f,0.16519f},{23,37,0.09828f,0.10067f,-0.13900f}}},
      {1422,{{21,34,0.09153f,0.09400f,0.17569f},{23,37,0.10025f,0.10053f,-0.13992f}}},
      {1473,{{22,34,0.09401f,0.09401f,0.18638f},{22,38,0.09401f,0.09833f,-0.13694f}}},
      {1523,{{22,34,0.09589f,0.09463f,0.19577f},{23,38,0.10025f,0.09897f,-0.13694f}}},
      {1574,{{23,33,0.09828f,0.09587f,0.20315f},{23,38,0.09828f,0.09874f,-0.13468f}}},
      {1624,{{22,33,0.09589f,0.09587f,0.21037f},{23,38,0.10025f,0.09924f,-0.13468f}}},
      {1675,{{22,34,0.09401f,0.09525f,0.21886f},{24,38,0.10256f,0.10036f,-0.13533f}}},
      {1725,{{23,33,0.10025f,0.09691f,0.21886f},{23,38,0.10025f,0.10032f,-0.13589f}}},
      {1776,{{22,33,0.09401f,0.09593f,0.22612f},{23,38,0.09828f,0.09963f,-0.13524f}}},
      {1826,{{22,33,0.09589f,0.09592f,0.23326f},{23,38,0.10025f,0.09984f,-0.13524f}}},
      {1877,{{22,34,0.09401f,0.09527f,0.24170f},{23,38,0.09828f,0.09931f,-0.13402f}}},
      {1927,{{22,34,0.09589f,0.09548f,0.24961f},{23,38,0.10025f,0.09963f,-0.13402f}}},
      {1978,{{22,34,0.09401f,0.09498f,0.25856f},{22,38,0.09401f,0.09773f,-0.12996f}}},
      {2028,{{23,33,0.10025f,0.09674f,0.25856f},{23,38,0.10025f,0.09857f,-0.12996f}}},
      {2079,{{23,33,0.09828f,0.09726f,0.26345f},{23,38,0.09828f,0.09847f,-0.12724f}}},
      {2129,{{22,33,0.09589f,0.09680f,0.26904f},{24,38,0.10461f,0.10052f,-0.12814f}}},
      {2180,{{22,34,0.09401f,0.09586f,0.27643f},{24,38,0.10256f,0.10121f,-0.13030f}}},
      {2230,{{22,34,0.09589f,0.09587f,0.28366f},{24,38,0.10461f,0.10234f,-0.13439f}}},
      {2281,{{23,34,0.09828f,0.09669f,0.28958f},{26,37,0.11110f,0.10530f,-0.14385f}}},
      {2332,{{23,33,0.09828f,0.09723f,0.29453f},{24,37,0.10256f,0.10437f,-0.15166f}}},
      {2382,{{22,34,0.09589f,0.09678f,0.30016f},{25,37,0.10897f,0.10590f,-0.16199f}}},
      {2433,{{23,33,0.09828f,0.09729f,0.30500f},{25,37,0.10683f,0.10622f,-0.17309f}}},
      {2483,{{23,33,0.10025f,0.09828f,0.30500f},{24,37,0.10461f,0.10568f,-0.18303f}}},
      {2534,{{23,33,0.09828f,0.09828f,0.30808f},{26,37,0.11110f,0.10751f,-0.19644f}}},
      {2584,{{23,33,0.10025f,0.09894f,0.30808f},{24,37,0.10461f,0.10654f,-0.20789f}}},
      {2635,{{23,33,0.09828f,0.09872f,0.31037f},{26,37,0.11110f,0.10808f,-0.22232f}}},
      {2685,{{23,33,0.10025f,0.09923f,0.31037f},{26,37,0.11333f,0.10983f,-0.23953f}}},
      {2736,{{24,33,.10256f,.10035f,.30974f},{26,37,.11110f,.11026f,0}}},
    };
    fresh();
    const auto savedL=control.wheel[0],savedR=control.wheel[1];
    const auto writes=prefs.writes;
    assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command("CAL_VEL,2",CommandPort::PiUart));
    assert(command("VEL,3,.10,.10",CommandPort::PiUart));
    const auto began=calVel.startedMs;
    hostMs=began+2;
    Wire.commandLatency[106]=Wire.commandLatency[109]=1;
    Wire.vin=12352;
    rosLastVinCheckMs=hostMs;
    runRosMotorAndWatchdog();
    assert(calVel.wheel[0].lastSampleMs==began+3 && calVel.wheel[1].lastSampleMs==began+4);
    for (const auto &row:trace) {
      hostMs=began+row.ms;
      rawL+=row.wheel[0].delta;
      rawR-=row.wheel[1].delta;
      assert(command("VEL,4,.10,.10",CommandPort::PiUart));
      const int driveA=commands(106),driveB=commands(109);
      if (row.ms==2736) {
        auto last=wheels[1];
        const auto dt=(hostMs-calVel.wheel[1].lastSampleMs)*.001f;
        const auto tick=PI_F*.065f/937/dt;
        last.coastQuantum=tick;
        assert(last.coastExcessMs==50 && last.coastRawAbove);
        assert(last.step(control.wheel[1],.10f,tick*26,26,dt,hostMs,control.filterMs,control.slew)==0);
        assert(last.decision==WheelDecision::ENTER_FILTERED && last.coastExcessMs>=100);
      }
      runRosMotorAndWatchdog();
      assert(calVel.sampleMs==row.ms);
      for (int side=0;side<2;++side) {
        const auto &expected=row.wheel[side];
        const auto &actual=calVel.wheel[side];
        assert(actual.delta==expected.delta && actual.pwm==expected.pwm);
        assert(fabsf(actual.raw-expected.raw)<.000006f);
        assert(fabsf(actual.filtered-expected.filtered)<.000006f);
        assert(fabsf(actual.integral-expected.integral)<.000006f);
      }
      if (row.ms>=2281 && row.ms<2736) {
        const float requested=wheels[1].output;
        assert(requested>=36.5f && requested<37.5f && mkeLastPwm[1]==-37);
        if (row.ms==2534 || row.ms==2685)
          assert(fabsf(requested-(row.ms==2534?37.08185f:36.89433f))<.00005f);
      }
      if (row.ms<2736) {
        assert(calVel.active() && !calVel.wheel[0].coast && !calVel.wheel[1].coast);
      } else {
        assert(commands(106)==driveA && commands(109)==driveB);
        assert(!strcmp(calVel.rootFault,"RIGHT_VEL_TRIAL_COAST") && calVel.faultMs==began+row.ms);
      }
    }
    assert(rosEStop && calVel.state==CalVelState::FAULT && calVel.stopAck);
    assert(!mkeLastPwm[0] && !mkeLastPwm[1] && commands(110) && commands(111));
    assert(!memcmp(&control.wheel[0],&savedL,sizeof(savedL)) && !memcmp(&control.wheel[1],&savedR,sizeof(savedR)));
    assert(prefs.writes==writes && motorBSign==-1 && pidRightSign==-1);
  }
  // Exercise isolated quantization, raw persistence and the filtered guard on either wheel.
  for (int side : {0,1}) for (int scenario : {0,1,2}) {
    fresh();
    assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command("CAL_VEL,2",CommandPort::PiUart));
    assert(command("VEL,3,.10,.10",CommandPort::PiUart));
    runRosMotorAndWatchdog();
    const auto sample=[&](uint32_t age,int l,int r) {
      hostMs=calVel.startedMs+age;rawL+=l;rawR-=r;
      assert(command("VEL,4,.10,.10",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    for (uint32_t age=50;age<=150;age+=50) sample(age,9,9);
    for (uint32_t age=200;age<=750;age+=50) sample(age,23,23);
    for (const auto &wheel:calVel.wheel) assert(wheel.stage==CalWheelStage::FEEDBACK);
    assert(!wheels[side].coastRawAbove);
    if (scenario==2) wheels[side].measured=.10995f; // Isolate the filtered guard before raw can dwell.
    const int beforeLeft=commands(106),beforeRight=commands(109);
    sample(801,side==0?26:23,side==1?26:23);
    if (scenario!=2) {
      assert(calVel.active() && wheels[side].coastRawAbove && wheels[side].coastExcessMs==0);
      if (scenario==0) {
        sample(851,23,23);
        assert(calVel.active() && !wheels[side].coastRawAbove && wheels[side].coastExcessMs==0);
        assert(command("STOP,5",CommandPort::PiUart));
        assert(calVel.stopAck && !strcmp(calVel.rootFault,"NONE") && rosEStop);
        continue;
      }
      sample(851,side==0?26:23,side==1?26:23);
      assert(calVel.active() && wheels[side].coastExcessMs==50);
      sample(901,side==0?26:23,side==1?26:23);
      assert(calVel.wheel[side].filtered<.110f);
    } else {
      assert(calVel.wheel[side].filtered>.110f);
      assert(commands(106)==beforeLeft && commands(109)==beforeRight);
    }
    assert(!strcmp(calVel.rootFault,side?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST"));
    assert(rosEStop && calVel.stopAck && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(control.wheel[0].maximum==90 && control.wheel[1].maximum==90);
  }
  // A bridge restart writes STOP and ESTOP; a stale VEL cannot unlock the firmware.
  for(bool faulted : {false,true}) {
    fresh();assert(command("ESTOP,1,0,PROD",CommandPort::PiUart));
    assert(command("VEL,2,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(calVel.active() && commands(109)==1);
    if(faulted) {hostMs+=500;runRosMotorAndWatchdog();}
    assert(command("STOP,1",CommandPort::PiUart));
    assert(command("ESTOP,2,1",CommandPort::PiUart));
    assert(!command("VEL,3,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(commands(109)==1 && rosEStop && !calVel.armed() && calVel.stopAck);
    assert(control.wheel[0].maximum==90 && control.wheel[1].maximum==90);
    if(faulted) {
      command("ESTOP,4,0,PROD",CommandPort::PiUart);
      assert(rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
    }
  }
  fresh();assert(command("ESTOP,1,0,PROD",CommandPort::PiUart));
  assert(command("VEL,2,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
  hostMs+=50;rawL+=9;rawR-=9;runRosMotorAndWatchdog();
  const int driveBeforeEstop=commands(106)+commands(109);
  assert(command("ESTOP,3,1",CommandPort::PiUart));
  assert(rosEStop && calVel.stopAck && calVel.state==CalVelState::ABORTED);
  assert(control.wheel[0].maximum==90 && control.wheel[1].maximum==90);
  assert(!command("VEL,4,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
  assert(commands(106)+commands(109)==driveBeforeEstop);
  // Sequential I2C narrows the old common first window for B. Sample from each ACK.
  for(int scenario=0;scenario<3;++scenario) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command("CAL_VEL,2",CommandPort::PiUart));
    assert(command("VEL,3,.10,.10",CommandPort::PiUart));
    rosLastVinCheckMs=hostMs;
    Wire.transactionMs=scenario==2?11:8;
    runRosMotorAndWatchdog();
    Wire.transactionMs=0;
    if(scenario==2) {
      assert(rosEStop && !calVel.armed() && commands(109)==0 && calVel.stopAck);
      assert(!strcmp(calVel.rootFault,"CAL_VEL_TIMER_GAP"));
      continue;
    }
    assert(calVel.history[0].at==1000 && calVel.history[0].ack==1008 && calVel.history[0].pwm==60);
    assert(calVel.history[1].at==1008 && calVel.history[1].ack==1016 && calVel.history[1].pwm==-60);
    assert(calVel.history[1].timer==160 && calVel.history[1].error==0);
    hostMs=1050;rawL=8;rawR=-6;runRosMotorAndWatchdog();
    assert(calVel.active() && calVel.traceCount==2 && commands(109)==1);
    hostMs=1066;rawL=10;rawR=scenario==0?-8:-6;
    runRosMotorAndWatchdog();
    assert(calVel.history[2].delta==10 && calVel.history[3].at==1066 && calVel.history[3].delta==-rawR);
    assert(fabsf(calVel.history[3].raw-(-rawR*PI_F*.065f/937/.05f))<.00001f);
    if(scenario==0) {
      assert(calVel.active() && calVel.wheel[1].stage==CalWheelStage::TRIM && mkeLastPwm[1]==-38);
      assert(command("STOP,4",CommandPort::PiUart));
    } else {
      assert(rosEStop && calVel.stopAck && !strcmp(calVel.rootFault,"RIGHT_PROFILE_NOT_STARTED"));
      assert(!command("VEL,4,.10,.10",CommandPort::PiUart));
      assert(strstr(rosPendingReply,"ESTOP_ACTIVE"));
      const auto count=calVel.traceCount;
      assert(command("ESTOP,5,1",CommandPort::PiUart));
      assert(command("GET,6,CAL_TRACE",CommandPort::PiUart));
      assert(strstr(rosPendingReply,",META,2,") && strstr(rosPendingReply,",RIGHT_PROFILE_NOT_STARTED,1066,1"));
      assert(command("GET,7,CAL_TRACE,3",CommandPort::PiUart));
      assert(strstr(rosPendingReply,",SAMPLE,R,START,1066,0,66,6,"));
      assert(calVel.traceCount==count && commands(109)==1);
    }
  }
  // Replay the measured BOTH trace with the two actual sample windows (52/51 ms first).
  for(bool heartbeat : {false,true}) for(int scenario=0;scenario<8;++scenario) {
    fresh();
    const auto leftBefore=control.wheel[0],rightBefore=control.wheel[1];
    const int signsBefore[]={motorASign,motorBSign,encLSign,encRSign,pidLeftSign,pidRightSign};
    const auto writes=prefs.writes, otherWrites=prefs.otherWrites;
    assert(command("ESTOP,1,0,PROD",CommandPort::PiUart));
    assert(command("VEL,2,.10,.10",CommandPort::PiUart));
    rosLastVinCheckMs=hostMs;
    Wire.commandLatency[106]=3;Wire.commandLatency[109]=1;
    runRosMotorAndWatchdog();
    Wire.commandLatency.clear();
    const unsigned ages[]={55,106,156};
    const bool replayLeft=scenario>=5;
    const int leftHardwareDeltas[]={12,22,25,26};
    const unsigned leftWindows[]={52,51,50,51};
    const int leftDeltas[]={13,scenario==2?26:25,scenario==1?27:scenario==4?70:26};
    const int rightDeltas[]={10,20,20};
    for(int i=0;i<3;++i) {
      if(heartbeat) {
        hostMs=1000+ages[i]-3;
        assert(command("VEL,3,.10,.10",CommandPort::PiUart));
      }
      const int beforeA=commands(106),beforeB=commands(109);
      const auto prevLeftSample=calVel.wheel[0].lastSampleMs;
      hostMs=1000+ages[i];rawL+=replayLeft?leftHardwareDeltas[i]:leftDeltas[i];rawR-=rightDeltas[i];
      runRosMotorAndWatchdog();
      assert(calVel.sampleMs==ages[i]);
      if(replayLeft) {
        assert(calVel.wheel[0].delta==leftHardwareDeltas[i]);
        assert(calVel.wheel[0].lastSampleMs-prevLeftSample==leftWindows[i]);
      }
      if(i<2)assert(calVel.active() && calVel.wheel[0].pwm==38 && calVel.wheel[1].pwm==38);
      if(i==2 && (scenario==1 || scenario==2 || scenario==4))
        assert(commands(106)==beforeA && commands(109)==beforeB);
    }
    if(scenario==0 || scenario==3 || replayLeft) {
      const float leftRaw[]={.05448f,.10683f,.11333f};
      const float leftHardwareRaw[]={.05029f,.09401f,.10897f,.11110f};
      const float rightRaw[]={.04273f,.08546f,.08717f};
      unsigned samples=0;
      for(unsigned n=0;n<calVel.traceCount;++n) {
        const auto &row=calVel.history[n];
        if(strcmp(row.event,"SAMPLE"))continue;
        const unsigned i=samples/2;
        assert(i<3 && row.at==1000+ages[i] && row.side==samples%2);
        assert(fabsf(row.raw-(row.side?rightRaw[i]:replayLeft?leftHardwareRaw[i]:leftRaw[i]))<.000006f);
        ++samples;
      }
      assert(samples==6);
      assert(fabsf(calVel.wheel[0].filtered-(replayLeft?.06509f:.07006f))<.000006f);
      assert(calVel.active() && calVel.wheel[0].stage==CalWheelStage::FEEDBACK && mkeLastPwm[0]==33);
      assert(!calVel.wheel[0].coast && mkeLastPwm[1]==-38);
      const int beforeA=commands(106),beforeB=commands(109);
      const auto prevLeftSample=calVel.wheel[0].lastSampleMs;
      hostMs=replayLeft?1207:1206;rawL+=replayLeft?leftHardwareDeltas[3]:scenario==3?27:23;
      rawR-=23;runRosMotorAndWatchdog();
      if(replayLeft) {
        assert(calVel.sampleMs==207 && calVel.wheel[0].delta==leftHardwareDeltas[3]);
        assert(calVel.wheel[0].lastSampleMs-prevLeftSample==leftWindows[3]);
        assert(fabsf(calVel.wheel[0].raw-leftHardwareRaw[3])<.000006f);
        // Reconstructed from encoder windows and the configured 100 ms filter, not a CSV measurement.
        assert(fabsf(calVel.wheel[0].filtered-.08063f)<.000006f);
        assert(calVel.active() && !calVel.wheel[0].coast && calVel.wheel[0].pwm>0 && calVel.wheel[0].pwm<=36);
        assert(wheels[0].coastExcessMs==0 && fabsf(wheels[0].coastQuantum-PI_F*.065f/937/.051f)<.000001f);
        if(scenario==6) {
          wheels[0].measured=.1104f; // Exercise filtered cutoff before the raw dwell can expire.
          hostMs=1258;rawL+=26;rawR-=23;runRosMotorAndWatchdog();
          assert(calVel.wheel[0].coast && calVel.wheel[0].filtered>.110f);
        } else if(scenario==7) {
          hostMs=1258;rawL+=26;rawR-=23;runRosMotorAndWatchdog();
          assert(calVel.active() && wheels[0].coastExcessMs>=50);
          hostMs=1309;rawL+=26;rawR-=23;runRosMotorAndWatchdog();
          assert(calVel.wheel[0].coast && calVel.wheel[0].filtered<.110f);
        } else assert(command("STOP,4",CommandPort::PiUart));
      }
      if(scenario==0) {
        assert(calVel.active() && calVel.wheel[0].pwm<=36 && calVel.wheel[1].pwm<=45);
        assert(command("STOP,4",CommandPort::PiUart));
      } else if(scenario==3)assert(commands(106)==beforeA && commands(109)==beforeB);
    }
    assert(!strcmp(calVel.rootFault,(scenario==0 || scenario==5)?"NONE":scenario==4?"LEFT_OVERSPEED":"LEFT_VEL_TRIAL_COAST"));
    assert(rosEStop && calVel.stopAck && stopSent && !stopError && !calVel.armed());
    assert(commands(110)>0 && commands(111)>0 && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
    assert(!memcmp(&control.wheel[0],&leftBefore,sizeof(WheelConfig)) &&
           !memcmp(&control.wheel[1],&rightBefore,sizeof(WheelConfig)) && prefs.writes==writes);
    const int signsAfter[]={motorASign,motorBSign,encLSign,encRSign,pidLeftSign,pidRightSign};
    assert(!memcmp(signsBefore,signsAfter,sizeof(signsBefore)) && motorBSign==-1);
    assert(prefs.otherWrites==otherWrites);
  }
  // Replay the RIGHT feedback trace using 24 ticks/50 ms followed by 26 ticks/51 ms.
  for(int scenario=0;scenario<7;++scenario) {
    fresh();
    const auto leftBefore=control.wheel[0],rightBefore=control.wheel[1];
    const auto writes=prefs.writes;
    assert(command("ESTOP,1,0,PROD",CommandPort::PiUart));
    assert(command("VEL,2,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
    auto sample=[&](uint32_t age,int delta,bool renew=true) {
      hostMs=1000+age;
      if(renew)assert(command("VEL,3,.10,.10",CommandPort::PiUart));
      rawL+=22;rawR-=delta;
      runRosMotorAndWatchdog();
    };
    for(uint32_t age=50;age<=1050;age+=50)sample(age,age==50?9:age<=150?9:23,scenario!=5 || age<=800);
    sample(1121,33,scenario!=5);
    assert(calVel.active() && calVel.wheel[1].stage==CalWheelStage::FEEDBACK);
    wheels[1].measured=.102555f; // Earlier filter history is unavailable; seed for the first logged sample.
    sample(1171,24,scenario!=5);
    assert(fabsf(calVel.wheel[1].raw-.10461f)<.000006f && fabsf(calVel.wheel[1].filtered-.10324f)<.000006f);
    sample(1222,26,scenario!=5);
    assert(fabsf(calVel.wheel[1].raw-.11110f)<.000006f && fabsf(calVel.wheel[1].filtered-.10590f)<.000010f);
    assert(calVel.active() && !calVel.wheel[1].coast && wheels[1].coastExcessMs==0);
    assert(fabsf(wheels[1].coastQuantum-PI_F*.065f/937/.051f)<.000001f);
    assert(calVel.wheel[1].pwm>0 && calVel.wheel[1].pwm<=45 && calVel.wheel[0].pwm<=36);

    if(scenario==0) {
      // Raw crossings that return below the threshold must not accumulate a false dwell.
      for(uint32_t n=0;n<4;++n) {
        sample(1272+101*n,24);
        sample(1323+101*n,26);
        assert(calVel.active() && !calVel.wheel[1].coast && wheels[1].coastExcessMs==0);
      }
      assert(command("STOP,4",CommandPort::PiUart));
    } else if(scenario==1) {
      sample(1273,26);
      assert(calVel.active() && wheels[1].coastExcessMs>=50);
      sample(1324,26);
      assert(calVel.wheel[1].coast && calVel.wheel[1].filtered<.110f);
    } else if(scenario==2)sample(1273,27);
    else if(scenario==3)sample(1273,72);
    else if(scenario==4) {
      for(uint32_t age=1272;age<=1472;age+=50) {
        sample(age,0);
        if(age<1472)assert(calVel.active());
      }
    } else if(scenario==5) {
      sample(1272,23,false);
      assert(calVel.active());
      for(const auto &wheel : calVel.wheel)assert(wheel.leaseUntil<=1290);
      const int driveCount=commands(106)+commands(109);
      sample(1300,23,false);
      assert(commands(106)+commands(109)==driveCount && calVel.faultMs==2300);
    } else sample(1273,10001);

    const char *faults[]={"NONE","RIGHT_VEL_TRIAL_COAST","RIGHT_VEL_TRIAL_COAST","RIGHT_OVERSPEED",
                          "RIGHT_WHEEL_STALL","CMD_TIMEOUT_500MS","ENCODER_RATE_IMPLAUSIBLE"};
    assert(!strcmp(calVel.rootFault,faults[scenario]) && calVel.stopAck && rosEStop && !calVel.armed());
    assert(stopSent && !stopError && commands(110)>0 && commands(111)>0 && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(!memcmp(&control.wheel[0],&leftBefore,sizeof(WheelConfig)) &&
           !memcmp(&control.wheel[1],&rightBefore,sizeof(WheelConfig)) && prefs.writes==writes);
    const int drives=commands(106)+commands(109);
    assert(!command("VEL,5,.10,.10",CommandPort::PiUart));runRosMotorAndWatchdog();
    assert(commands(106)+commands(109)==drives);
  }
  // Exercise the production quadrature decoder and HOLD39 START gate together.
  for (int scenario=0;scenario<9;++scenario) {
    fresh();
    countR=rawR=scenario==4?-12000:-900;
    abR=hostRightAB=0;
    const uint32_t validBefore=encoderEdges[1].valid, invalidBefore=encoderEdges[1].invalid;
    const auto edge=[](uint8_t ab) {
      const uint8_t changed=hostRightAB^ab;
      hostRightAB=ab;
      if(changed&2)encoderR4();
      else if(changed&1)encoderR5();
    };
    command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,800,RIGHT_START60_HOLD39",CommandPort::PiUart));
    assert(bench.startCount==-countR && mkeLastPwm[1]==-60);
    for(int age : {52,102,152,202,(scenario>=5 && scenario<=7)?251:250}) {
      hostMs=1000+age;
      if(scenario==4 && age==102)countR=0; // Inject a discontinuity, not a BENCH reset.
      if(scenario==6)edge(hostRightAB^3); // Both input bits changed.
      if(scenario==8) {edge(1);edge(0);} // Valid edges, zero net motion.
      if(scenario<=3 || scenario==7) {
        const int edges=scenario==2?2:scenario==3?3:scenario==1?8:age>=152?8:0;
        const uint8_t forward[]={1,3,0,2}, reverse[]={2,0,3,1};
        for(int i=0;i<edges;++i)edge(scenario==1?reverse[hostRightAB]:forward[hostRightAB]);
      }
      rawR=countR; // Supply the ISR's captured count to the existing counts() stub.
      runRosBench();
      if(age==202 && (scenario==0 || scenario==7))
        assert(bench.active && !bench.holding && bench.ticks==16 && bench.startPositiveSamples==2);
      if(!bench.active)break;
    }
    if(scenario==0) {
      assert(bench.active && bench.holding && bench.holdStartMs==250 && mkeLastPwm[1]==-39);
      assert(bench.ticks==24 && bench.benchDelta==8 && countR==-924);
      command("ESTOP,3,1",CommandPort::PiUart);
    } else {
      const char *faults[]={"NONE","BENCH_SPEED_OR_DIRECTION","PROFILE_NOT_STARTED",
        "PROFILE_NOT_STARTED","BENCH_ENCODER_TIMING","PROFILE_START_DEADLINE",
        "PROFILE_START_DEADLINE","PROFILE_START_DEADLINE","PROFILE_NOT_STARTED"};
      assert(!bench.holding && !strcmp(rosFault,faults[scenario]));
      for(const auto &p:Wire.packets)
        if(p.size()==7 && p[2]==109)assert(p[6]==60);
    }
    if(scenario==1)assert(bench.ticks==-8 && bench.benchDelta==-8 && bench.lastMps<0);
    if(scenario==2)assert(bench.ticks==10 && bench.startPositiveSamples==0);
    if(scenario==3)assert(bench.ticks==15 && bench.startPositiveSamples==3);
    if(scenario==5 || scenario==6 || scenario==8) {
      assert(bench.ticks==0 && bench.benchDelta==0 && bench.lastMps==0 && countR==-900);
      command("GET,4,BENCH_PROFILE",CommandPort::PiUart);
      assert(strstr(rosPendingReply,",60,0,0,") && strstr(rosPendingReply,rosFault));
    }
    if(scenario==5)assert(encoderEdges[1].valid==validBefore && encoderEdges[1].invalid==invalidBefore);
    if(scenario==6)assert(encoderEdges[1].valid==validBefore && encoderEdges[1].invalid-invalidBefore==5);
    if(scenario==7)assert(bench.ticks==24 && bench.startPositiveSamples==2);
    if(scenario==8)assert(encoderEdges[1].valid-validBefore==10 && encoderEdges[1].invalid==invalidBefore);
    assert(!bench.active && rosEStop && stopSent && !stopError);
  }
  // Exercise real UART parsing and loop order, with deliberately irregular timing.
  for (int scenario=0;scenario<14;++scenario) {
    fresh();
    if(scenario==7) rawR=INT32_MIN+4;
    if(scenario==12) hostMs=UINT32_MAX-240;
    Serial1.input="ESTOP,1,0\nBENCH,2,R,60,800,RIGHT_START60_HOLD39\n";
    pollRosSerial();runRosBench();
    assert(bench.active && mkeLastPwm[1]==-60);
    const auto sample=[&](int age,int delta,const char *input="") {
      hostMs=bench.startedMs+age;
      rawR=(int32_t)((uint32_t)rawR-(uint32_t)delta);
      // The polling client has consumed the previous reply before its next request.
      while(rosReplyQueued)promoteReply(piBacklog,rosPendingReply,rosReplyQueued);
      Serial1.input=input;
      pollRosSerial();runRosBench();runRosMotorAndWatchdog();
    };
    if(scenario==9) {
      const int drives=commands(109);
      sample(49,0,"ESTOP,4,1\n");
      assert(rosEStop && !bench.active && !strcmp(bench.state,"ABORTED") && bench.stopConfirmed);
      assert(commands(109)==drives);
      continue;
    }
    sample(50,0);sample(100,scenario==8?8:0);sample(150,8);sample(200,8);
    if(scenario==8) {
      assert(bench.holding && bench.holdStartMs==200);
      for(int age=250;age<=700;age+=50)sample(age,8,"GET,3,BENCH_PROFILE\n");
      sample(749,8);assert(bench.active);
      sample(750,0);
      assert(rosEStop && !bench.active && bench.stopConfirmed);
      assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==750);
      continue;
    }
    sample(249,0);
    assert(!bench.holding);
    sample(scenario==0?251:250,8);
    if(scenario==0) {
      assert(!bench.active && rosEStop && !strcmp(rosFault,"PROFILE_START_DEADLINE"));
      assert(stopSent && !stopError && bench.stopConfirmed);
      continue;
    }
    assert(bench.holding && bench.holdStartMs==250 && bench.ticks==24);
    if(scenario==1) {
      const int drives=commands(109);
      sample(299,8,"ESTOP,4,1\n");
      assert(rosEStop && !bench.active && !strcmp(bench.state,"ABORTED") && bench.stopConfirmed);
      assert(commands(109)==drives);
    } else if(scenario==2) {
      sample(300,8);sample(350,8);sample(400,8);sample(450,8);
      Wire.errors[111]=2;Wire.errors[112]=2;
      const int drives=commands(109), vinReads=commands(112);
      sample(500,8);
      assert(!bench.active && rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
      assert(stopSent && stopError==2 && !bench.stopConfirmed);
      assert(commands(109)==drives && commands(112)==vinReads);
    } else if(scenario==3 || scenario==10 || scenario==11 || scenario==12) {
      sample(300,8);sample(350,8);sample(400,8);sample(450,8);
      const int drives=commands(109);
      const int age=scenario==10?499:scenario==11?500:501;
      sample(age,8,"GET,3,BENCH_PROFILE\n");
      if(age==499) {
        assert(bench.active && !rosEStop && rosLastVelocityMs==bench.startedMs+499);
        sample(500,0);
        assert(bench.active && !rosEStop && commands(109)==drives+1);
      } else {
        assert(!bench.active && rosEStop && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
        assert(stopSent && !stopError && bench.stopConfirmed && commands(109)==drives);
        sample(502,0,"ESTOP,4,0\nBENCH,5,R,60,800,RIGHT_START60_HOLD39\n");
        assert(rosEStop && !bench.active && !strcmp(rosFault,"CMD_TIMEOUT_500MS"));
        assert(commands(109)==drives);
      }
    } else if(scenario==4 || scenario==5 || scenario==13) {
      for(int age=300;age<=700;age+=50)sample(age,8,"GET,3,BENCH_PROFILE\n");
      Wire.transactionMs=scenario==4?8:25;
      if(scenario==5)Wire.errors[110]=2;
      const auto first=Wire.packets.size();
      sample(750,8,"GET,3,BENCH_PROFILE\n");
      int drives=0;
      for(size_t i=first;i<Wire.packets.size();++i) {
        const auto &p=Wire.packets[i];
        if(p.size()==7 && p[2]==109 && p[6]==39) {
          assert(Wire.packetStartedMs[i]-bench.startedMs>=750+Wire.transactionMs);
          ++drives;
          assert(Wire.packetStartedMs[i]-bench.startedMs+I2C_TIMEOUT_MS+256*p[3]+p[4]<=800);
        }
      }
      if(scenario==5) {
        assert(drives==0);
        assert(bench.hold39.aFailures==1 && bench.hold39.maxWriteMs==25);
        assert(!bench.active && rosEStop && !strcmp(rosFault,"MKE_I2C_ERROR") && !bench.stopConfirmed);
      } else if(scenario==13) {
        assert(drives==0 && !bench.active && rosEStop && bench.stopConfirmed);
        assert(!strcmp(rosFault,"PROFILE_HOLD_DEADLINE"));
      } else {
        assert(drives==1 && bench.active);
        Wire.transactionMs=0;
        sample(801,8,"GET,3,BENCH_PROFILE\n");
        assert(!bench.active && rosEStop && bench.stopConfirmed && !strcmp(bench.state,"FAULT"));
        assert(!strcmp(rosFault,"PROFILE_HOLD_DEADLINE"));
      }
    } else if(scenario==6) {
      const int drives=commands(109);
      sample(300,8,"BENCH,2,R,60,800,RIGHT_START60_HOLD39\n");
      assert(!bench.active && rosEStop && !strcmp(rosFault,"PROTOCOL_WHILE_ACTIVE"));
      assert(commands(109)==drives && bench.stopConfirmed);
    } else {
      // Signed raw counter crossing is injected without signed overflow in the fixture.
      assert(bench.ticks==24 && bench.benchDelta==8);
      for(int age=300;age<=750;age+=50)sample(age,8,"GET,3,BENCH_PROFILE\n");
      sample(799,8);assert(bench.active);
      sample(800,0);assert(!bench.active && rosEStop && bench.stopConfirmed);
      assert(!strcmp(bench.state,"DONE") && bench.elapsedMs==800);
    }
    assert(motorBSign==-1 && pidRightSign==-1 && commands(106)+commands(107)+commands(108)==0);
  }
  // RIGHT START60 -> STOP reference uses the same START gate, then STOP,
  // not a PID or a free-coast experiment.
  for (const char *invalid : {"BENCH,2,L,60,800,RIGHT_START60_STOP_REF",
                              "BENCH,2,R,50,800,RIGHT_START60_STOP_REF",
                              "BENCH,2,R,60,3000,RIGHT_START60_STOP_REF"}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(!command(invalid,CommandPort::PiUart));
    assert(!bench.active && commands(109)==0);
  }
  fresh();control.wheel[1].maximum=50;command("ESTOP,1,0",CommandPort::PiUart);
  assert(!command("BENCH,2,R,60,800,RIGHT_START60_STOP_REF",CommandPort::PiUart));
  assert(!bench.active && commands(109)==0);
  for (int scenario : {0,1}) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,800,RIGHT_START60_STOP_REF",CommandPort::PiUart));
    assert(bench.active && bench.startHold && bench.qualifiedStart && !bench.pOnly);
    assert(bench.side==1 && bench.pwm==60 && bench.holdPwm==0 && mkeLastPwm[1]==-60);
    const int ages[]={50,100,150,200};
    const int deltas[]={0,5,18,24};
    for (int i=0;i<4 && bench.active;++i) {
      hostMs=1000+ages[i];rawR-=scenario==0?deltas[i]:0;
      command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
      runRosBench();
      if (ages[i]<200) assert(!bench.holding);
    }
    if (scenario==1) {
      hostMs=1250;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);runRosBench();
      assert(rosEStop && !bench.active && !strcmp(rosFault,"PROFILE_NOT_STARTED"));
    } else {
      assert(bench.active && bench.holding && bench.holdStartMs==200);
      assert(bench.pwm==0 && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
      bool marker=false;
      for(unsigned i=0;i<startTrace.count;++i)
        if(!strcmp(startTrace.rows[i].event,"STOP_REF"))marker=true;
      assert(marker);
      for(int age=250;age<=750;age+=50) {
        hostMs=1000+age;
        // A stopped wheel can return zero ticks without a stall fault.
        command("GET,3,BENCH_PROFILE",CommandPort::PiUart);runRosBench();
      }
      assert(rosEStop && !bench.active && !strcmp(bench.state,"DONE"));
      assert(!strcmp(rosFault,"NONE") && bench.stopConfirmed);
    }
    assert(stopSent && !stopError && mkeLastPwm[0]==0 && mkeLastPwm[1]==0);
    assert(motorBSign==-1 && pidRightSign==-1);
  }
  fresh();command("GET,2,FW",CommandPort::PiUart);
  assert(strstr(rosPendingReply,"RIGHT_START60_HOLD45"));
  assert(strstr(rosPendingReply,"RIGHT_START60_STOP_REF"));
  fresh();assert(command("ESTOP,1,0,PROD",CommandPort::PiUart));
  assert(command("VEL,2,0.10,0.10",CommandPort::PiUart));
  hostMs+=50;runRosMotorAndWatchdog();
  assert(commands(106) && commands(109)); // Both channels had an active, timed DRIVE before reboot.
  fresh(); // Reset application RAM to boot defaults; external driver timing is not simulated.
  assert(rosEStop && !strcmp(rosFault,"STARTUP_ESTOP"));
  assert(!command("VEL,3,0.10,0.10",CommandPort::PiUart));
  runRosMotorAndWatchdog();
  assert(!commands(106) && !commands(109) && rosEStop);
  puts("PASS MOTOR_DIAG production integration (host simulation, no physical hardware)");
}
"""


CALIBRATED_CPR_SUITE = r"""
int main() {
  // The shipped Phase C gate must reject even a valid LEFT START-only request.
  fresh();
  const auto gateSaved=control;
  assert(command("GET,1,CPR",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"CPR,1,899.95,895.00\n"));
  assert(command("GET,2,GROUND_SAFETY",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"GROUND_SAFETY,2,1,BLOCKED_SAFETY,BLOCKED_SAFETY\n"));
  assert(!command("GROUND_TEST,3,START,CLEAR,FIXTURE,CUTOFF,LOADED,L,50,0,OPERATOR_CONFIRMED",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"NACK,3,BLOCKED_SAFETY\n"));
  for (uint32_t age : {25u,250u,500u}) {hostMs=1000+age;runRosMotorAndWatchdog();}
  assert(rosEStop && !rosMotionActive && !ground.owns() && Wire.packets.empty());
  assert(!memcmp(&control,&gateSaved,sizeof(gateSaved)) && !strcmp(rosFault,"STARTUP_ESTOP"));

  // FLOOR_PROBE_V1 uses the production UART, timed I2C and STOP paths.
  fresh();
  assert(command("FLOOR_PROBE_V1,20,START,D1,"+std::to_string(rosBootId)+",70,FLOOR_CLEAR_CUTOFF_EXCLUSIVE",CommandPort::PiUart));
  hostMs+=500;runRosMotorAndWatchdog();
  assert(rosEStop && !commands(106) && !commands(109) && !strcmp(floorProbe.fault,"FLOOR_HEARTBEAT_TIMEOUT"));
  for (int scenario=0;scenario<11;++scenario) {
    fresh();
    const auto boot=std::to_string(rosBootId);
    const std::string prefix="FLOOR_PROBE_V1,20,START,";
    const auto d1=prefix+"D1,"+boot+",70,FLOOR_CLEAR_CUTOFF_EXCLUSIVE";
    const auto d2="FLOOR_PROBE_V1,24,START,D2,"+boot+",55,FLOOR_CLEAR_CUTOFF_EXCLUSIVE";
    assert(command("GET,16,FLOOR_PROBE_V1",CommandPort::PiUart));
    assert(strstr(rosPendingReply,",0,0,IDLE,"));
    assert(!command(d1,CommandPort::UsbConsole));
    assert(!command(d2,CommandPort::PiUart) && strstr(rosPendingReply,"FLOOR_STAGE"));
    assert(!command(prefix+"D1,"+std::to_string(rosBootId+1)+",70,FLOOR_CLEAR_CUTOFF_EXCLUSIVE",CommandPort::PiUart));
    assert(!command(prefix+"D1,"+boot+",70,FLOOR_CLEAR_CUTOFF",CommandPort::PiUart));
    assert(Wire.packets.empty());
    Serial1.input=d1+"\n";pollRosSerial();
    assert(floorProbe.phase==FloorProbePhase::READY && rosEStop && !commands(106) && !commands(109));
    hostMs+=250;runRosMotorAndWatchdog();
    assert(floorProbe.phase==FloorProbePhase::READY && !commands(106) && !commands(109));
    assert(command("FLOOR_PROBE_V1,21,HB,20",CommandPort::PiUart));
    if (scenario==1) Wire.errors[106]=2;
    if (scenario==10) Wire.commandLatency[106]=I2C_TIMEOUT_MS+1;
    runRosMotorAndWatchdog();
    const auto start=floorProbe.started;
    if (scenario==1 || scenario==10) assert(commands(106)==1 && !commands(109));
    else {
      assert(floorProbe.phase==FloorProbePhase::ACTIVE && commands(106)==1 && commands(109)==1);
      assert(floorProbeTrace[0].acknowledged[0]==70 && floorProbeTrace[0].acknowledged[1]==-70);
      assert(floorProbeTrace[0].lease[0]<=120 && floorProbeTrace[0].lease[1]<=120);
      if (scenario==2) {
        for (int i=0;i<4;++i) {hostMs+=25;rawL+=3;runRosMotorAndWatchdog();}
      } else if (scenario==3) {
        hostMs+=25;rawR+=3;runRosMotorAndWatchdog();
      } else if (scenario==4) {
        hostMs+=25;rawL+=10;runRosMotorAndWatchdog();
      } else if (scenario==5) {
        hostMs=start+51;runRosMotorAndWatchdog();
      } else {
        if (scenario==6) Wire.errors[111]=2;
        for (int i=0;i<2;++i) {hostMs+=25;rawL+=3;rawR-=3;runRosMotorAndWatchdog();}
        assert(rosEStop && commands(106)==1 && commands(109)==1);
        if (scenario!=6) {
          for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
          assert(floorProbe.phase==FloorProbePhase::DONE && floorProbe.encoderQuiet && floorProbe.stopAck);
          assert(command("GET,22,FLOOR_PROBE_V1,0",CommandPort::PiUart));
          assert(strstr(rosPendingReply,",ACTIVE,3,70,70,0,"));
          assert(!command(d1,CommandPort::PiUart) && strstr(rosPendingReply,"FLOOR_STAGE"));
          assert(command(d2,CommandPort::PiUart));
          assert(command("FLOOR_PROBE_V1,25,HB,24",CommandPort::PiUart));
          hostMs+=250;runRosMotorAndWatchdog();
          assert(floorProbe.phase==FloorProbePhase::ACTIVE && floorProbeTrace[0].acknowledged[1]==-55);
          if (scenario==7) {
            hostMs=floorProbe.heartbeat+500;
            command("FLOOR_PROBE_V1,26,HB,24",CommandPort::PiUart);
            assert(strstr(rosPendingReply,"NACK,26,FLOOR_HEARTBEAT_TIMEOUT"));
            assert(floorProbe.heartbeat+500==hostMs && !strcmp(floorProbe.fault,"FLOOR_HEARTBEAT_TIMEOUT"));
          } else {
            unsigned seq=26;
            while (floorProbe.phase==FloorProbePhase::ACTIVE && seq<105) {
              hostMs+=25;
              assert(command("FLOOR_PROBE_V1,"+std::to_string(seq++)+",HB,24",CommandPort::PiUart));
              if (scenario!=9) rawL+=7;
              if (scenario!=8 && scenario!=9) rawR-=7;
              runRosMotorAndWatchdog();
            }
            if (scenario==0) {
              assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && floorProbe.stopAck);
              for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
              assert(floorProbe.phase==FloorProbePhase::DONE && floorProbe.encoderQuiet);
              assert(!command(d2,CommandPort::PiUart) && strstr(rosPendingReply,"FLOOR_STAGE"));
            }
          }
        } else assert(floorProbe.phase==FloorProbePhase::FAULT && !floorProbe.stopAck);
      }
    }
    const char *floorFaults[]={"NONE","FLOOR_DRIVE_I2C","FLOOR_NO_PROGRESS","FLOOR_DIRECTION","FLOOR_OVERSPEED",
      "FLOOR_SAMPLE_TIMING","MKE_STOP_I2C_ERROR","FLOOR_HEARTBEAT_TIMEOUT","FLOOR_WHEEL_SKEW","FLOOR_LEFT_STALL","FLOOR_I2C_TIMING"};
    assert(!strcmp(floorProbe.fault,floorFaults[scenario]) && rosEStop && !rosMotionActive);
  }
  fresh();
  // A coasting wheel crossing 6 cm invalidates an otherwise normal D2 STOP.
  floorProbe.version=1;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
  assert(command("FLOOR_PROBE_V1,20,START,D2,"+std::to_string(rosBootId)+",55,FLOOR_CLEAR_CUTOFF_EXCLUSIVE",CommandPort::PiUart));
  assert(command("FLOOR_PROBE_V1,21,HB,20",CommandPort::PiUart));
  hostMs+=250;runRosMotorAndWatchdog();
  for (unsigned seq=22;floorProbe.phase==FloorProbePhase::ACTIVE && seq<101;++seq) {
    hostMs+=25;rawL+=7;rawR-=7;
    assert(command("FLOOR_PROBE_V1,"+std::to_string(seq)+",HB,20",CommandPort::PiUart));
    runRosMotorAndWatchdog();
  }
  assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault,"NONE"));
  hostMs+=25;rawL+=90;rawR-=90;runRosMotorAndWatchdog();
  assert(rosEStop && !strcmp(floorProbe.fault,"FLOOR_DISTANCE_LIMIT"));
  fresh();floorProbe.version=1;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
  assert(command("FLOOR_PROBE_V1,20,START,D2,"+std::to_string(rosBootId)+",55,FLOOR_CLEAR_CUTOFF_EXCLUSIVE",CommandPort::PiUart));
  assert(command("FLOOR_PROBE_V1,21,HB,20",CommandPort::PiUart));
  hostMs+=250;runRosMotorAndWatchdog();
  for (unsigned seq=22;floorProbe.phase==FloorProbePhase::ACTIVE && seq<101;++seq) {
    hostMs+=25;rawL+=2;rawR-=2;
    assert(command("FLOOR_PROBE_V1,"+std::to_string(seq)+",HB,20",CommandPort::PiUart));
    runRosMotorAndWatchdog();
  }
  assert(rosEStop && !strcmp(floorProbe.fault,"FLOOR_LEASE_MARGIN"));
  assert(floorProbe.stopped-floorProbe.started==1450);
  for (unsigned i=0;i<Wire.packets.size();++i) {
    const auto &packet=Wire.packets[i];
    if (packet[2]!=106 && packet[2]!=109) continue;
    const uint32_t duration=(packet[3]<<8)|packet[4];
    assert(duration && duration<=120);
    assert(Wire.packetStartedMs[i]-floorProbe.started+duration+I2C_TIMEOUT_MS<=FLOOR_PROBE_D2_MS);
  }

  // V2 replay drives the real writer from signed encoder frames. Dynamics are not inferred from the replay.
  for (int scenario=0;scenario<11;++scenario) {
    fresh();
    const auto boot=std::to_string(rosBootId);
    const std::string prefix="FLOOR_PROBE_V2,";
    const std::string approval=",FLOOR_CLEAR_CUTOFF_EXCLUSIVE";
    assert(command(prefix+"20,START,D1,"+boot+",70"+approval,CommandPort::PiUart));
    assert(command(prefix+"21,HB,20",CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    for (int i=0;i<2;++i) {hostMs+=25;rawL+=3;rawR-=3;runRosMotorAndWatchdog();}
    for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.phase==FloorProbePhase::DONE && floorProbe.encoderQuiet && commands(106)==1 && commands(109)==1);
    assert(!command("FLOOR_PROBE_V1,25,START,D2,"+boot+",60"+approval,CommandPort::PiUart));
    assert(!command(prefix+"25,START,D2,"+boot+",60"+approval,CommandPort::PiUart));
    assert(strstr(rosPendingReply,"FLOOR_SUSTAIN_APPROVAL"));
    assert(!command(prefix+"25,START,D2,"+boot+",60"+approval+",45,61",CommandPort::PiUart));
    assert(command(prefix+"25,START,D2,"+boot+",60"+approval+",45,45",CommandPort::PiUart));
    assert(command(prefix+"26,HB,25",CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    assert(floorProbe.adaptive() && floorProbeTrace[0].acknowledged[0]==60 && floorProbeTrace[0].acknowledged[1]==-60);
    const auto started=floorProbe.started;
    unsigned seq=27;
    const auto step=[&](int l,int r,int dt=25) {
      hostMs+=dt;rawL+=l;rawR-=r;
      assert(command(prefix+std::to_string(seq++)+",HB,25",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    if (scenario==3 || scenario==4 || scenario==5 || scenario==6 || scenario==7) {
      if (scenario==4) {step(3,3);step(3,3);}
      if (scenario==6) {
        hostMs=floorProbe.heartbeat+500;runRosMotorAndWatchdog();
      } else if (scenario==7) {
        step(3,2);Wire.errors[106]=2;
        const auto before=commands(109);
        step(6,3);
        assert(commands(109)==before && !floorProbeTrace[floorProbe.count-1].acknowledged[0]);
      } else {
        for (int i=0;i<15 && floorProbe.phase==FloorProbePhase::ACTIVE;++i) {
          if (scenario==3) step(0,0);
          else if (scenario==4) step(2,0);
          else step(7,2);
        }
      }
    } else if (scenario==8 || scenario==9) {
      if (scenario==9) Wire.errors[111]=2;
      const auto drives=commands(106)+commands(109);
      step(10,6); // Hardware-scale peak: 10 ticks / 25 ms ~0.09076 m/s on LEFT.
      assert(fabsf(floorProbeTrace[floorProbe.count-1].raw[0]-.09076f)<.00001f);
      assert(commands(106)+commands(109)==drives && floorProbe.stopAck==(scenario==8));
    } else if (scenario==10) {
      for (int i=0;i<22 && floorProbe.phase==FloorProbePhase::ACTIVE;++i) step(8,8);
      const auto &sample=floorProbeTrace[floorProbe.count-1];
      assert(sample.raw[0]<FLOOR_PROBE_RAW && sample.filtered[0]>=FLOOR_PROBE_FILTERED);
    } else {
      const int fast=scenario==1?1:0;
      if (scenario<2) {
        step(fast?2:3,fast?3:2);
        step(fast?3:6,fast?6:3);
        const auto &lead=floorProbeTrace[floorProbe.count-1];
        assert(lead.reason[fast]==FloorPwmReason::RAW_LEAD && abs(lead.acknowledged[fast])==58);
        assert(lead.reason[1-fast]==FloorPwmReason::REFRESH && abs(lead.acknowledged[1-fast])==60 && lead.writes==3);
        assert(Wire.packets[Wire.packets.size()-(fast?1:2)][6]==58);
        for (int i=0;i<5;++i) step(4,4,i==0?26:25);
        assert(abs(mkeLastPwm[fast])==60 && abs(mkeLastPwm[1-fast])==60);
      } else {
        for (int i=0;i<8;++i) step(5+i%2,5+i%2);
        const auto &last=floorProbeTrace[floorProbe.count-1];
        assert(last.estimateMs==100 && fabsf(last.estimate[0]-.05f)<.001f);
        assert(mkeLastPwm[0]==60 && mkeLastPwm[1]==-60);
      }
      for (int i=0;i<40 && floorProbe.phase==FloorProbePhase::ACTIVE;++i) step(5,5);
      assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault,"NONE"));
    }
    const char *faults[]={"NONE","NONE","NONE","FLOOR_LEFT_STALL","FLOOR_RIGHT_STALL","FLOOR_WHEEL_SKEW",
      "FLOOR_HEARTBEAT_TIMEOUT","FLOOR_DRIVE_I2C","FLOOR_OVERSPEED","FLOOR_OVERSPEED","FLOOR_OVERSPEED"};
    assert(!strcmp(floorProbe.fault,faults[scenario]) && rosEStop && !rosMotionActive);
    assert(floorProbe.stopCommandMs>=started && floorProbe.stopped>=floorProbe.stopCommandMs);
    for (unsigned i=0;i<Wire.packets.size();++i) {
      const auto &packet=Wire.packets[i];
      if (Wire.packetStartedMs[i]<started || (packet[2]!=106 && packet[2]!=109)) continue;
      const unsigned timer=(packet[3]<<8)|packet[4];
      assert(packet[6]<=60 && timer>0 && timer<=120);
      assert(Wire.packetStartedMs[i]-started+timer+I2C_TIMEOUT_MS<=FLOOR_PROBE_D2_MS);
    }
    for (int i=0;i<5 && floorProbe.phase==FloorProbePhase::VERIFY_STOP;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(command("GET,90,FLOOR_PROBE_V2",CommandPort::PiUart) && strstr(rosPendingReply,",META,2,"));
    assert(command("GET,91,FLOOR_PROBE_V2,0",CommandPort::PiUart) && strstr(rosPendingReply,",START,"));
  }

  // Populated from the original stall CSV by the host test, elapsed ms and normalized ticks.
  const int stalledFloorCapture[][3]={@FLOOR_STALL_CAPTURE@};
  fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
  const auto replay="FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54";
  assert(command(replay,CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
  hostMs+=250;runRosMotorAndWatchdog();
  const auto replayStart=floorProbe.started;
  unsigned replaySeq=22;
  for (const auto &sample:stalledFloorCapture) {
    if (!sample[0]) continue;
    hostMs=replayStart+sample[0];rawL=sample[1];rawR=-sample[2];
    assert(command("FLOOR_PROBE_V2,"+std::to_string(replaySeq++)+",HB,20",CommandPort::PiUart));
    runRosMotorAndWatchdog();
    if (floorProbe.phase!=FloorProbePhase::ACTIVE) break; // Physical trace cannot predict motion after the patched STOP.
    if (sample[0]==51 || sample[0]==126) assert(mkeLastPwm[1]==-58);
    if (sample[0]==204) assert(mkeLastPwm[1]==-58); // Do not rebound while the estimate is rising.
  }
  const auto &replayStop=floorProbeTrace[floorProbe.count-1];
  printf("stall CSV replay: STOP +%u ms, %s, ticks %d/%d\n",floorProbe.stopCommandMs-replayStart,
    floorProbe.fault,replayStop.ticks[0],replayStop.ticks[1]);
  assert(floorProbe.stopCommandMs-replayStart==406 && !strcmp(floorProbe.fault,"FLOOR_RIGHT_STALL"));
  assert(replayStop.ticks[0]==81 && replayStop.ticks[1]==56 && replayStop.noProgressMs[1]==102);
  assert(replayStop.reason[1]==FloorPwmReason::PEER_STOP && !floorProbe.recoveryUsed && floorProbe.stopAck);
  const int drivesAtReplayStop=commands(106)+commands(109);
  for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
  assert(floorProbe.phase==FloorProbePhase::FAULT && floorProbe.encoderQuiet && rosEStop);
  assert(!command(replay,CommandPort::PiUart) && commands(106)+commands(109)==drivesAtReplayStop);

  for (int scenario=0;scenario<6;++scenario) {
    fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
    const auto request="FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54";
    assert(command(request,CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    unsigned seq=22;
    const auto step=[&](int l,int r) {
      hostMs+=25;rawL+=l;rawR-=r;
      assert(command("FLOOR_PROBE_V2,"+std::to_string(seq++)+",HB,20",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    step(3,3);step(7,7); // Both trim to 58 while they still roll.
    const int sparse=scenario==2?0:1;
    step(sparse,sparse);step(0,0);
    if (scenario==3) Wire.errors[106]=2;
    step(0,0);
    if (scenario!=2) {
      const auto &recovery=floorProbeTrace[floorProbe.count-1];
      assert(recovery.reason[0]==FloorPwmReason::RECOVERY && recovery.raw[0]==0 && recovery.raw[1]==0);
      assert(recovery.requested[0]==60 && recovery.requested[1]==-60 && floorProbe.recoveryUsed);
      if (scenario==3) assert(recovery.writes==1 && recovery.i2c[0]==2);
      else assert(recovery.writes==3 && recovery.i2c[0]==0 && recovery.i2c[1]==0);
    }
    if (scenario==0) {
      step(2,2);step(4,4);
      assert(floorProbe.phase==FloorProbePhase::ACTIVE && !strcmp(floorProbe.fault,"NONE"));
      assert(floorProbeTrace[floorProbe.count-1].raw[0]<FLOOR_PROBE_RAW);
      command("STOP,100",CommandPort::PiUart);
    } else if (scenario==1) {
      for (int i=0;i<4;++i) step(0,0);
    } else if (scenario==4) step(10,10);
    else if (scenario==5) for (int i=0;i<4;++i) step(1,1);
    const char *faults[]={"FLOOR_ABORTED","FLOOR_RECOVERY_NO_PROGRESS","FLOOR_RECOVERY_UNAVAILABLE",
      "FLOOR_DRIVE_I2C","FLOOR_OVERSPEED","FLOOR_RECOVERY_NO_PROGRESS"};
    assert(!strcmp(floorProbe.fault,faults[scenario]) && floorProbe.stopAck && rosEStop);
    assert(floorProbe.recoveryUsed==(scenario!=2));
    for (const auto &packet:Wire.packets)
      if (packet[2]==106 || packet[2]==109) assert(packet[6]<=60 && packet[6]>=(packet[2]==106?51:54));
    const int drives=commands(106)+commands(109);
    for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.encoderQuiet && floorProbe.phase==FloorProbePhase::FAULT && commands(106)+commands(109)==drives);
  }
  fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
  assert(command("FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54",CommandPort::PiUart));
  assert(command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
  hostMs+=250;runRosMotorAndWatchdog();
  for (unsigned seq=22;floorProbe.phase==FloorProbePhase::ACTIVE && seq<101;++seq) {
    hostMs+=25;rawL+=2;rawR-=2;
    assert(command("FLOOR_PROBE_V2,"+std::to_string(seq)+",HB,20",CommandPort::PiUart));
    runRosMotorAndWatchdog();
  }
  assert(!strcmp(floorProbe.fault,"FLOOR_LEASE_MARGIN") && floorProbe.stopAck && rosEStop);
  assert(floorProbe.stopCommandMs-floorProbe.started<FLOOR_PROBE_D2_MS);

  // Exercise Phase C authorization through the production UART, then the real timed START/STOP.
  for (int scenario : {0,1,2}) {
    fresh();
    const auto boot=std::to_string(rosBootId);
    const auto saved=control;const auto writes=prefs.writes+prefs.otherWrites;
    const std::string prefix="GROUND_TEST,20,START,CLEAR,FIXTURE,CUTOFF,LOADED,";
    const auto valid=prefix+"L,60,0,APPROVED_LEFT,60,"+boot;
    assert(command("GET,5,LOADED_CAPS",CommandPort::PiUart));
    assert(rosPendingReply==std::string("LOADED_CAPS,5,6,120,0,")+boot+",0\n");
    for (const auto &bad : {prefix+"R,60,0,APPROVED_LEFT,60,"+boot,
                            prefix+"L,60,35,APPROVED_LEFT,60,"+boot,
                            prefix+"L,60,0,APPROVED_LEFT,61,"+boot,
                            prefix+"L,60,0,APPROVED_LEFT,60,"+std::to_string(rosBootId-1)}) {
      assert(!command(bad,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_APPROVAL_SCOPE"));
      assert(!loadedStartUsed && Wire.packets.empty());
    }
    assert(!command(valid,CommandPort::UsbConsole) && Wire.packets.empty());
    control.wheel[0].minimum=59;control.wheel[0].maximum=59;
    assert(!command(valid,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_SAVED_MAXPWM"));
    assert(!loadedStartUsed && Wire.packets.empty());
    control=saved;
    if (scenario==2) Wire.errors[111]=2; // STOP before the pulse fails.
    Serial1.input=valid+"\n";pollRosSerial();
    assert(loadedStartUsed && rosEStop && !commands(106));
    if (scenario<2) {
      assert(ground.phase==GroundPhase::READY && ground.loadedSide==0 && ground.holdPwm==0);
      assert(!command("GET,90,LOADED_STOP",CommandPort::PiUart));
      hostMs+=250;runRosMotorAndWatchdog();
      assert(ground.breaking() && commands(106)==1 && !commands(109) && mkeLastPwm[0]==60);
      for (const auto &p:Wire.packets) if (p[2]==106) assert(((p[3]<<8)|p[4])==120);
      if (scenario==0) {
        for (int sample=0;sample<2;++sample) {hostMs+=25;rawL+=3;runRosMotorAndWatchdog();}
        assert(ground.phase==GroundPhase::VERIFY_STOP && groundTrace[ground.count-1].loadedCovered);
        for (int sample=0;sample<5;++sample) {hostMs+=50;runRosMotorAndWatchdog();}
        assert(ground.phase==GroundPhase::DONE && ground.stopAck && commands(106)==1);
      } else {
        hostMs+=150;runRosMotorAndWatchdog();
        assert(!strcmp(rosFault,"GROUND_BREAKAWAY_NO_PROGRESS") && commands(106)==1);
      }
    } else assert(!strcmp(rosFault,"MKE_STOP_I2C_ERROR") && !commands(106));
    assert(rosEStop && !mkeLastPwm[0] && !mkeLastPwm[1] && !commands(109));
    assert(command("ESTOP,22,1",CommandPort::PiUart)); // Cleanup must not grant another attempt.
    const auto packets=Wire.packets.size();
    assert(command("GET,23,LOADED_CAPS",CommandPort::PiUart));
    assert(rosPendingReply==std::string("LOADED_CAPS,23,6,120,0,")+boot+",1\n");
    assert(!command(valid,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_TRIAL_USED"));
    assert(Wire.packets.size()==packets && !memcmp(&control,&saved,sizeof(saved)) &&
           writes==prefs.writes+prefs.otherWrites);
    fresh();
    assert(!command(valid,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_APPROVAL_SCOPE"));
    assert(Wire.packets.empty() && !loadedStartUsed); // Stale approval after reboot.
  }

  // RIGHT uses the same bounded path, with the operator's approval tied to side and boot.
  for (int scenario=0;scenario<8;++scenario) {
    fresh();rawR=-400;
    const auto boot=std::to_string(rosBootId);
    const std::string prefix="GROUND_TEST,31,START,CLEAR,FIXTURE,CUTOFF,LOADED,";
    const auto right=prefix+"R,70,0,APPROVED_RIGHT,70,"+boot;
    const auto left=prefix+"L,58,0,APPROVED_LEFT,58,"+boot;
    for (const auto &bad : {prefix+"R,70,0,APPROVED_LEFT,70,"+boot,
                            prefix+"L,58,0,APPROVED_RIGHT,58,"+boot,
                            prefix+"R,70,1,APPROVED_RIGHT,70,"+boot,
                            prefix+"R,70,0,APPROVED_RIGHT,69,"+boot,
                            prefix+"R,70,0,APPROVED_RIGHT,70,"+std::to_string(rosBootId-1)}) {
      assert(!command(bad,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_APPROVAL_SCOPE"));
      assert(Wire.packets.empty() && !loadedStartUsed);
    }
    control.wheel[1].minimum=69;control.wheel[1].maximum=69;
    assert(!command(right,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_SAVED_MAXPWM"));
    assert(Wire.packets.empty() && !loadedStartUsed);
    control.wheel[1]=ControlSettings{}.wheel[1];
    assert(command(right,CommandPort::PiUart));
    assert(ground.phase==GroundPhase::READY && loadedStartUsed);
    if (scenario==7) Wire.errors[110]=4; // STOP A NACK before the only permitted B DRIVE.
    hostMs+=250;runRosMotorAndWatchdog();
    const auto start=ground.started;
    if (scenario!=7) {
      assert(ground.phase==GroundPhase::BREAKAWAY && mkeLastPwm[0]==0 && mkeLastPwm[1]==-70);
      assert(Wire.packets[Wire.packets.size()-2][2]==110 && Wire.packets.back()[2]==109);
      const auto &drive=Wire.packets.back();
      assert(((drive[3]<<8)|drive[4])==120 && drive[6]==70);
      hostMs=start+25;
      rawR+=scenario==1?3:-3;
      if (scenario==2) rawL+=6;
      runRosMotorAndWatchdog();
      if (scenario!=1 && scenario!=2) {
        assert(ground.pulseSamples[1]==1 && groundTrace[ground.count-1].ticks[1]==3);
        Wire.commandLatency[110]=3;Wire.commandLatency[111]=7;
        if (scenario==4) Wire.errors[111]=4;
        hostMs=start+51;rawR-=scenario==3?10:8;runRosMotorAndWatchdog();
        if (scenario!=3) {
          assert(groundTrace[ground.count-1].handoff && groundTrace[ground.count-1].loadedCovered);
          if (scenario==5 || scenario==6) {
            hostMs=start+101;rawR-=18;runRosMotorAndWatchdog();
            assert(rosEStop && ground.phase==GroundPhase::VERIFY_STOP && ground.stopAck);
            assert(!strcmp(rosFault,"GROUND_OVERSPEED") && !ground.encoderStopConfirmed);
          }
          if (scenario==0 || scenario==6) {
            for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
            assert(ground.encoderStopConfirmed);
          } else if (scenario==5) {
            while (hostMs+50-ground.stopMs<GROUND_STOP_MS) {
              hostMs+=50;--rawR;runRosMotorAndWatchdog();
            }
            hostMs=ground.stopMs+GROUND_STOP_MS;runRosMotorAndWatchdog();
            assert(!ground.encoderStopConfirmed);
          }
          assert(command("GET,32,LOADED_STOP",CommandPort::PiUart));
          const auto stop="LOADED_STOP,32,31,1,"+std::to_string(start+51)+",0,11,"+
            std::to_string(start+54)+",0,11,0,"+std::to_string(start+54)+",0,11,"+
            std::to_string(start+61)+",0,11,"+(scenario==4?"4\n":"0\n");
          assert(rosPendingReply==stop);
        }
      }
    }
    const char *faults[]={"NONE","GROUND_RIGHT_DIRECTION","LOADED_OTHER_WHEEL_MOVED","GROUND_OVERSPEED",
      "MKE_STOP_I2C_ERROR","GROUND_OVERSPEED","GROUND_OVERSPEED","MKE_I2C_ERROR"};
    assert(ground.phase==(scenario==0?GroundPhase::DONE:GroundPhase::FAULT));
    assert(!strcmp(ground.fault,faults[scenario]) && rosEStop && !rosMotionActive);
    assert(ground.stopAck==(scenario!=4 && scenario!=7));
    assert(!commands(106) && !commands(107) && !commands(108) && commands(109)==(scenario==7?0:1));
    assert(motorBSign==-1 && pidRightSign==-1);
    const auto writes=Wire.packets.size();
    for (const auto &replay : {right,left}) {
      assert(!command(replay,CommandPort::PiUart) && strstr(rosPendingReply,"LOADED_TRIAL_USED"));
      assert(Wire.packets.size()==writes);
    }
  }

  // The first STOP must survive both the fault's second STOP and host cleanup.
  for (bool nack : {false,true}) {
    fresh();hostMs=33830;rawL=400;
    assert(!ground.stopTraceCaptured);
    const auto request=std::string("GROUND_TEST,20,START,CLEAR,FIXTURE,CUTOFF,LOADED,L,55,0,APPROVED_LEFT,55,")+
      std::to_string(rosBootId);
    assert(command(request,CommandPort::PiUart));
    hostMs=34080;runRosMotorAndWatchdog();
    hostMs=34105;rawL+=3;runRosMotorAndWatchdog();
    Wire.commandLatency[110]=5;Wire.commandLatency[111]=2;
    Wire.commandLeftTicks[110]=2;Wire.commandLeftTicks[111]=1;
    if (nack) Wire.errors[110]=4;
    hostMs=34131;rawL+=8;runRosMotorAndWatchdog();
    assert(ground.stopTraceCaptured && ground.stopAck==!nack);
    if (!nack) {
      assert(!command("GET,90,LOADED_STOP",CommandPort::PiUart));
      hostMs=34181;rawL+=15;runRosMotorAndWatchdog();
      for (int i=0;i<6;++i) {hostMs+=50;runRosMotorAndWatchdog();}
      assert(ground.phase==GroundPhase::FAULT && ground.encoderStopConfirmed);
    }
    assert(command("ESTOP,91,1",CommandPort::PiUart));
    const auto packets=Wire.packets.size();
    assert(command("GET,92,LOADED_STOP",CommandPort::PiUart));
    const auto expected=std::string("LOADED_STOP,92,20,1,34131,11,0,34136,13,0,")+(nack?"4":"0")+
      ",34136,13,0,34138,14,0,0\n";
    assert(rosPendingReply==expected && Wire.packets.size()==packets);
  }

  // Hardware replay: 3, 8, then 18 LEFT ticks at 25/26/50 ms during a single loaded pulse.
  for (int scenario : {0,1,2,3}) {
    fresh();hostMs=33830;
    const auto request=std::string("GROUND_TEST,20,START,CLEAR,FIXTURE,CUTOFF,LOADED,L,60,0,APPROVED_LEFT,60,")+
      std::to_string(rosBootId);
    assert(command(request,CommandPort::PiUart));
    hostMs=34080;runRosMotorAndWatchdog();
    hostMs=34105;rawL=3;runRosMotorAndWatchdog();
    Wire.commandLatency[110]=5; // Simulate a STOP ACK inside the next encoder window.
    hostMs=34131;rawL=scenario==3?13:11;runRosMotorAndWatchdog();
    const auto &qualification=groundTrace[ground.count-1];
    if (scenario==3) {
      assert(qualification.raw[0]>=GROUND_MAX_RAW && !qualification.handoff);
      assert(ground.phase==GroundPhase::FAULT && !ground.encoderStopConfirmed);
    } else {
      assert(qualification.handoff && qualification.loadedCovered && ground.stopMs==34136);
      assert(ground.phase==GroundPhase::VERIFY_STOP && ground.stopAck);
      const auto stopA=commands(110),stopB=commands(111);
      if (scenario==2) Wire.errors[111]=4;
      hostMs=34181;rawL=29;runRosMotorAndWatchdog();
      const auto &overrun=groundTrace[ground.count-1];
      assert(overrun.phase==GroundPhase::VERIFY_STOP && !overrun.loadedCovered && overrun.ticks[0]==29);
      assert(fabsf(overrun.raw[0]-.08169f)<.00001f && fabsf(overrun.filtered[0]-.03971f)<.00001f);
      assert(!ground.encoderStopConfirmed && commands(110)==stopA+1 && commands(111)==stopB+1);
      if (scenario==2) {
        assert(ground.phase==GroundPhase::FAULT && !ground.stopAck && ground.stopI2c[1]==4);
      } else {
        assert(ground.phase==GroundPhase::VERIFY_STOP && ground.stopAck && rosEStop);
        assert(!strcmp(rosFault,"GROUND_OVERSPEED") && !rosMotionActive);
        if (scenario==0) {
          for (int i=0;i<4;++i) {hostMs+=50;runRosMotorAndWatchdog();}
          assert(!ground.encoderStopConfirmed && ground.phase==GroundPhase::VERIFY_STOP);
          hostMs=ground.quietSince+GROUND_QUIET_MS;runRosMotorAndWatchdog();
          assert(ground.encoderStopConfirmed && commands(110)==stopA+1 && commands(111)==stopB+1);
        } else {
          hostMs=34181+50;rawL+=18;runRosMotorAndWatchdog();
          assert(groundTrace[ground.count-1].raw[0]>GROUND_MAX_RAW);
          assert(commands(110)==stopA+1 && commands(111)==stopB+1);
          for (int i=0;i<17;++i) {hostMs+=50;rawL+=2;runRosMotorAndWatchdog();}
          assert(ground.phase==GroundPhase::VERIFY_STOP && !ground.encoderStopConfirmed);
          hostMs=ground.stopMs+GROUND_STOP_MS;runRosMotorAndWatchdog();
          assert(!ground.encoderStopConfirmed && commands(110)==stopA+2 && commands(111)==stopB+2);
        }
      }
    }
    assert(ground.phase==GroundPhase::FAULT && !strcmp(ground.fault,"GROUND_OVERSPEED"));
    assert(rosEStop && !rosMotionActive && commands(106)==1 && !commands(109));
    assert(command("GET,99,LOADED",CommandPort::PiUart));
    const auto expected=scenario==0?",1,1,1,GROUND_OVERSPEED,":scenario==2?
      ",1,0,0,GROUND_OVERSPEED,":",1,1,0,GROUND_OVERSPEED,";
    assert(strstr(rosPendingReply,expected));
  }

  fresh();
  assert(command("GET,1,CPR",CommandPort::PiUart));
  assert(!strcmp(rosPendingReply,"CPR,1,899.95,895.00\n"));
  assert(command("GET,2",CommandPort::PiUart) && strstr(rosPendingReply,"STAT,2,897.475,0.065,0.250"));
  const auto writes=prefs.writes+prefs.otherWrites;
  assert(!command("CFG,3,CPR,937",CommandPort::PiUart));
  assert(command("CFG,4,CPR,897.475",CommandPort::PiUart));
  assert(prefs.writes+prefs.otherWrites==writes);

  imuOK=false;
  updateOdom();
  hostMs+=20;rawL=900;rawR=-895;updateOdom();
  const float turn=PI_F*.065f;
  assert(fabsf(xM-turn)<.00001f && fabsf(yawRad)<.0001f);
  hostMs+=20;rawR-=895;updateOdom();
  assert(fabsf(unwrappedYaw-turn/.25f)<.0001f);

  for (int side : {0,1}) {
    fresh();
    assert(command("ESTOP,1,0",CommandPort::PiUart));
    const char *request=side?"BENCH,2,R,60,800":"BENCH,2,L,60,800";
    assert(command(request,CommandPort::PiUart));
    hostMs+=50;
    if (side)rawR-=22;
    else rawL+=22;
    runRosBench();
    assert(bench.active && bench.ticks==22);
    assert(fabsf(bench.lastMps-22*turn/(side?895.0f:899.95f)/.05f)<.000001f);
    assert(mkeLastPwm[side]==(side?-60:60) && !mkeLastPwm[1-side]);
    assert(command("STOP,3",CommandPort::PiUart));
    assert(stopSent && !stopError);
  }

  for (int scenario : {0,1,2,3,4,5,6,7,8}) {
    fresh();
    const auto left=control.wheel[0],right=control.wheel[1];
    assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command("CAL_VEL,2",CommandPort::PiUart));
    assert(command("VEL,3,.10,.10",CommandPort::PiUart));
    runRosMotorAndWatchdog();
    for (uint32_t age=50;age<=200;age+=50) {
      hostMs=1000+age;rawL+=age<=150?9:22;rawR-=age<=150?9:22;
      runRosMotorAndWatchdog();
    }
    assert(calVel.active() && calVel.wheel[0].stage==CalWheelStage::FEEDBACK &&
           calVel.wheel[1].stage==CalWheelStage::FEEDBACK);
    assert(fabsf(pidRawMps[0]-22*turn/899.95f/.05f)<.000001f);
    assert(fabsf(pidRawMps[1]-22*turn/895.0f/.05f)<.000001f && pidRawMps[1]>pidRawMps[0]);
    assert(mkeLastPwm[0]>0 && mkeLastPwm[1]<0);
    assert(wheels[1].coastQuantum>wheels[0].coastQuantum);
    if(scenario==5)Wire.errors[109]=2;
    if(scenario==6)Wire.errors[111]=2;
    for (uint32_t age=250;age<=550 && calVel.active();age+=50) {
      hostMs=1000+age;
      rawL+=scenario==1?0:scenario==3?25:scenario==7?67:22;
      rawR-=scenario==2?0:scenario==4?25:scenario==8?67:22;
      if (scenario!=0 && age<500)assert(command("VEL,4,.10,.10",CommandPort::PiUart));
      if (scenario==6)assert(command("STOP,5",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    }
    const char *faults[]={"CMD_TIMEOUT_500MS","LEFT_WHEEL_STALL","RIGHT_WHEEL_STALL",
                          "LEFT_VEL_TRIAL_COAST","RIGHT_VEL_TRIAL_COAST","MKE_I2C_ERROR","MKE_STOP_I2C_ERROR",
                          "LEFT_OVERSPEED","RIGHT_OVERSPEED"};
    assert(!strcmp(calVel.rootFault,faults[scenario]));
    assert(rosEStop && !calVel.armed() && calVel.stopAck==(scenario!=6));
    assert(!mkeLastPwm[0] && !mkeLastPwm[1] && commands(110) && commands(111));
    assert(!memcmp(&control.wheel[0],&left,sizeof(left)) && !memcmp(&control.wheel[1],&right,sizeof(right)));
    assert(prefs.writes+prefs.otherWrites==writes && motorBSign==-1 && pidRightSign==-1);
  }
  // The first four windows of the recorded 937-CPR CAL_VEL run, using unchanged ticks.
  fresh();
  assert(command("ESTOP,1,0",CommandPort::PiUart));
  assert(command("CAL_VEL,2",CommandPort::PiUart));
  assert(command("VEL,3,.10,.10",CommandPort::PiUart));
  const auto began=calVel.startedMs;
  hostMs=began+2;Wire.commandLatency[106]=Wire.commandLatency[109]=1;
  runRosMotorAndWatchdog();
  const uint32_t ages[]={55,106,156,207};
  const int leftDeltas[]={11,22,25,26},rightDeltas[]={11,22,20,22};
  for (int sample=0;sample<4;++sample) {
    hostMs=began+ages[sample];rawL+=leftDeltas[sample];rawR-=rightDeltas[sample];
    const int before=commands(106)+commands(109);
    runRosMotorAndWatchdog();
    if (sample<3)assert(calVel.active());
    else assert(commands(106)+commands(109)==before);
  }
  assert(calVel.faultMs==began+207 && !strcmp(calVel.rootFault,"LEFT_VEL_TRIAL_COAST"));
  assert(calVel.wheel[0].raw>.115f && calVel.wheel[0].filtered<.11f && calVel.stopAck && rosEStop);

  // Closed-loop synthetic plant: delayed breakaway, unequal wheel response, integer tick feedback.
  for (int direction : {-1,1}) {
    fresh();assert(command("ESTOP,1,0",CommandPort::PiUart));
    const char *vel=direction>0?"VEL,2,.08,.08":"VEL,2,-.08,-.08";
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    float speed[2]={}, remainder[2]={}, sum[2]={};
    unsigned cuts[2]={};
    for (int step=0;step<100;++step) {
      hostMs+=50;
      for (int side=0;side<2;++side) {
        const int pwm=std::abs(mkeLastPwm[side]);
        assert(pwm<=control.wheel[side].maximum);
        if (pwm) assert((mkeLastPwm[side]>0)==((side?-direction:direction)>0));
        const float equilibrium=pwm>=46+4*side || speed[side]>.01f ? std::max(0.0f,(pwm-19)*.0026f) : 0;
        speed[side]+=(equilibrium-speed[side])*.6f;
        remainder[side]+=speed[side]*.05f/metresPerTick(side,wheelDiameterM);
        const int ticks=(int)remainder[side];remainder[side]-=ticks;
        if (side) rawR-=direction*ticks;
        else rawL+=direction*ticks;
      }
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      assert(!rosEStop && !strcmp(rosFault,"NONE"));
      for (int i=0;i<2;++i) {
        if (step>=80) sum[i]+=pidMeasuredMps[i]*direction;
        if (wheels[i].overspeedCoast) ++cuts[i];
      }
    }
    for (int i=0;i<2;++i) {
      assert(wheels[i].tracking && std::fabs(wheels[i].integral)>.01f);
      assert(cuts[i]<=4 && sum[i]/20>=.072f && sum[i]/20<=.088f);
    }
    // Encoder loss while tracking below MINPWM must still trip the wheel stall guard.
    const int lostSide=direction>0?0:1;
    assert(std::abs(mkeLastPwm[lostSide])<control.wheel[lostSide].minimum);
    for (int i=0;i<(int)(ROS2_STALL_MS/50)+2 && !rosEStop;++i) {
      hostMs+=50;
      if (lostSide==0) rawR-=direction*18;
      else rawL+=direction*18;
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    }
    assert(rosEStop && stopSent && !stopError && !strcmp(rosFault,lostSide?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL"));
  }
  // Closed-loop simulated plant: two distinct breakaway thresholds and integer encoder counts.
  for (int targetCenti : {8,10}) {
    const bool at08=targetCenti==8;
    const float target=at08?.08f:.10f;
    const char *vel=at08?"VEL,2,.08,.08":"VEL,2,.10,.10";
    fresh();assert(command(at08?"ESTOP,1,0,PI08":"ESTOP,1,0,PI10",CommandPort::PiUart));
    assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
    float speeds[2]={}, fractionalTicks[2]={}, means[2]={};
    bool coastAfterDisturbance=false, rollingAssist=false;
    for (int step=0;step<96;++step) {
      hostMs+=50;
      if (step==35) speeds[0]=target*1.6f;
      for (int i=0;i<2;++i) {
        const int duty=std::abs(mkeLastPwm[i]);
        const float ff=at08?RAM_PI_FF_08_ESTIMATE[i]:RAM_PI_FF_SLOPE[i]*target;
        const float equilibrium=duty>=43+4*i || speeds[i]>.01f ?
          std::max(0.0f,target+(duty-ff)*.002f):0;
        speeds[i]+=(equilibrium-speeds[i])*.4f;
        fractionalTicks[i]+=speeds[i]*.05f/metresPerTick(i,wheelDiameterM);
        const int ticks=(int)fractionalTicks[i];fractionalTicks[i]-=ticks;
        if (i) rawR-=ticks;else rawL+=ticks;
      }
      assert(command(vel,CommandPort::PiUart));runRosMotorAndWatchdog();
      assert(ramPi.enabled && !rosEStop);
      if (step>=35 && wheels[0].overspeedCoast) coastAfterDisturbance=true;
      rollingAssist |= wheels[0].trialRollingAssists!=0;
      if (step>=76) for (int i=0;i<2;++i) {
        assert(wheels[i].tracking && !wheels[i].overspeedCoast && mkeLastPwm[i]);
        means[i]+=pidMeasuredMps[i]/20;
      }
    }
    assert(coastAfterDisturbance && rollingAssist && !wheels[0].trialRestartUsed);
    for (float mean : means) assert(std::fabs(mean-target)<=.10f*target);
    assert(std::fabs(means[0]-means[1])<.008f);
    assert(command("STOP,4",CommandPort::PiUart) && rosEStop && ramPi.stopAck);
  }
  // LEFT capture 1795414435558973150: the raw handoff fault precedes PI.
  // Replay the same signed movement on RIGHT with its independently measured CPR.
  for (int side : {0,1}) for (int scenario : {0,1,2,3,4,5,6,7}) {
    fresh();
    const auto saved=control.wheel[side];
    const char *profile=side?"BENCH,2,R,60,3000,RIGHT_VEL_TRIAL010,65,35,38":
                             "BENCH,2,L,60,3000,LEFT_VEL_TRIAL010,65,35,33";
    const char *vel=side?"VEL,3,0,.10":"VEL,3,.10,0";
    const int drive=side?109:106, sign=side?-1:1;
    const char *kind=side?"RIGHT_VEL_TRIAL":"LEFT_VEL_TRIAL";
    assert(command("ESTOP,1,0",CommandPort::PiUart));
    assert(command(profile,CommandPort::PiUart));
    runRosBench();
    assert(bench.waitingVel && !commands(drive));
    assert(startTrace.count==1 && startTrace.seq==2 && !strcmp(startTrace.kind(),kind));
    assert(!strcmp(startTrace.rows[0].event,"WAIT_VEL"));
    assert(!command("GET,4,START_TRACE",CommandPort::PiUart));
    assert(strstr(rosPendingReply,"TRACE_REQUIRES_STOP") && !commands(drive));
    if (scenario==7) {
      hostMs=1500;runRosBench();
      assert(startTrace.frozen && startTrace.seq==2 && !commands(drive));
      assert(!strcmp(startTrace.rows[0].event,"WAIT_VEL") && !strcmp(startTrace.rows[1].fault,"CMD_TIMEOUT_500MS"));
      continue;
    }
    assert(command(vel,CommandPort::PiUart));
    Wire.commandLatency[drive]=3;
    Wire.commandLatency[side?110:111]=2;
    runRosBench();
    assert(mkeLastPwm[side]==sign*60 && commands(drive)==1);
    const auto &start=startTrace.rows[2];
    assert(!strcmp(startTrace.rows[0].event,"BEGIN"));
    assert(!strcmp(start.event,"DRIVE") && start.pwm==60*sign && start.mode==drive &&
           start.sentMs==1002 && start.i2cDoneMs==1005 && start.error==0 && start.sampleDtMs==0);

    if (scenario==4)Wire.errors[drive]=2;
    auto sample=[&](uint32_t age,int ticks) {
      hostMs=1000+age;
      if (side)rawR-=ticks;
      else rawL+=ticks;
      runRosBench();
    };
    sample(50,scenario==3?7:11);
    const auto &first=startTrace.rows[3];
    assert(!strcmp(first.event,"SAMPLE") && first.sampledMs==1050 && first.sampleDtMs==50 &&
           first.count==first.delta*sign && first.delta==(scenario==3?7:11));
    assert(fabsf(first.rawMps-first.delta*metresPerTick(side,.065f)/.05f)<.000001f);
    if (scenario==4) {
      const auto &failed=startTrace.rows[6];
      assert(!strcmp(failed.event,"DRIVE") && failed.error==2 && failed.sentMs==1052 &&
             failed.i2cDoneMs==1055 && failed.pwm==38*sign);
    }
    if (scenario!=3 && scenario!=4) {
      assert(bench.active && bench.startTrimmed && !bench.holding);
      assert(bench.samplePwm==60 && mkeLastPwm[side]==sign*38 && commands(drive)==2);
      assert(!mkeLastPwm[1-side] && !rosMotionActive);
      sample(101,scenario==2?25:24);
      assert(bench.active && !bench.holding && bench.startPositiveSamples==2 && commands(drive)==3);
      assert(bench.samplePwm==38);
      sample(152,scenario==0?26:25);
      const auto &trim=startTrace.rows[6];
      const auto &third=startTrace.rows[10];
      assert(!strcmp(trim.event,"DRIVE") && trim.pwm==38*sign && trim.sentMs==1052 && trim.i2cDoneMs==1055);
      assert(!strcmp(third.event,"SAMPLE") && third.sampledMs==1152 && third.sampleDtMs==51 &&
             third.delta==(scenario==0?26:25) && third.filteredMps>0);
      if (scenario==0 || scenario==2) {
        assert(!strcmp(startTrace.rows[11].event,"HANDOFF_REJECT"));
        assert(!strcmp(startTrace.rows[12].event,"FAULT") && !strcmp(startTrace.rows[13].event,"STOP"));
        assert(bench.startPositiveSamples==3 && !bench.holding && bench.samplePwm==38);
        assert(bench.piCoasting && !rosMotionActive && bench.piIntegralPwm==0 && commands(drive)==3);
        if (!side && scenario==0) {
          assert(bench.ticks==61 && bench.benchDelta==26 && bench.benchDtMs==51);
          assert(fabsf(bench.lastMps-.11568f)<.000006f && fabsf(bench.benchFilteredMps-.07025f)<.000006f);
          assert(command("GET,4,PI_TRIAL_FAULT",CommandPort::PiUart));
          assert(strstr(rosPendingReply,",LEFT_VEL_TRIAL_COAST,1152,152,START,38,61,26,51,0.11568,0.07025,"));
        }
      } else {
        assert(!strcmp(startTrace.rows[11].event,"FEEDBACK"));
        assert(!strcmp(startTrace.rows[13].event,"DRIVE") && startTrace.rows[13].i2cDoneMs==1157);
        // 25 ticks is one raw crossing within the allowed quantum. It may enter FEEDBACK.
        assert(bench.holding && bench.holdStartMs==152 && rosMotionActive);
        assert(!wheels[side].overspeedCoast && mkeLastPwm[side]==sign*(side?38:33));
        if (scenario==5) {
          for (uint32_t age : {202u,252u,302u,352u,402u}) {
            hostMs=1000+age;assert(command(vel,CommandPort::PiUart));
            runRosMotorAndWatchdog();
          }
        } else if (scenario==6) {
          hostMs=1500;runRosBench();
        } else assert(command("ESTOP,4,1",CommandPort::PiUart));
      }
    }
    const char *expected[]={side?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST","NONE",
                            side?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST",
                            "PROFILE_NOT_STARTED","MKE_I2C_ERROR",
                            side?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL","CMD_TIMEOUT_500MS"};
    if (strcmp(rosFault,expected[scenario]) || !rosEStop || bench.active)
      fprintf(stderr,"side=%d scenario=%d fault=%s estop=%d active=%d\n",side,scenario,rosFault,rosEStop,bench.active);
    assert(!strcmp(rosFault,expected[scenario]) && rosEStop && !bench.active);
    assert(stopSent && !stopError && bench.stopConfirmed && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(!pTrialOverride && !memcmp(&control.wheel[side],&saved,sizeof(saved)));
    assert(startTrace.frozen && startTrace.count<=START_TRACE_CAPACITY);
    const auto count=startTrace.count;
    assert(command("GET,7,START_TRACE",CommandPort::PiUart));
    assert(strstr(rosPendingReply,kind) && strstr(rosPendingReply,",META,2,2,") &&
           std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==9);
    const auto writesAfterStop=Wire.packets.size();
    assert(command("GET,8,START_TRACE,2",CommandPort::PiUart));
    assert(Wire.packets.size()==writesAfterStop && std::count(rosPendingReply,rosPendingReply+strlen(rosPendingReply),',')==22);
    const std::string savedDrive=std::string(rosPendingReply).substr(strlen("START_TRACE,8,"));
    assert(command("ESTOP,9,1",CommandPort::PiUart));
    assert(startTrace.count==count && command("GET,10,START_TRACE,2",CommandPort::PiUart));
    assert(std::string(rosPendingReply).substr(strlen("START_TRACE,10,"))==savedDrive);
  }
  assert(WheelControl::coastAtHandoff(.10f,.102f,.105f,.11001f,.004449f));
  puts("PASS per-wheel CPR, odometry, CAL_VEL replay and fail-safe");
}
"""


spec = importlib.util.spec_from_file_location("usb_bench_pc", ROOT / "tools/usb_bench_pc.py")
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


def sample_trace(side):
    right = side == "RIGHT"
    return ["PID_TRACE", "2", side, "0" if right else "864", "-10000" if right else "0",
            "-840" if right else "840", "-34" if right else "34", "-34" if right else "34", "34",
            "-0.1482" if right else "0.1482", "-0.1482" if right else "0.1482", "0.1482", "0.15",
            "48", "0" if right else "48", "-48" if right else "0", "1", "-1" if right else "1",
            "-1" if right else "1", "50", "0.15", "0", "0", "0"]


class MotorDiagTest(unittest.TestCase):
    def run_firmware_suite(self, *, historical, body=None):
        BUILD.mkdir(parents=True, exist_ok=True)
        (BUILD / "Arduino.h").write_text("#pragma once\n#include <cstdint>\n#include <cstddef>\ninline void delayMicroseconds(int) {}\n")
        (BUILD / "Wire.h").write_text(WIRE)
        source = firmware_functions()
        globals_ = firmware_globals()
        if historical:
            # Preserve the calibration of archived encoder replays and original fixture trajectories.
            globals_ = globals_.replace("constexpr bool FLOOR_TRIAL_APPROVED", "bool FLOOR_TRIAL_APPROVED")
            globals_ = re.sub(r"(constexpr float WHEEL_CPR\[2\] = )\{[^}]+\}", r"\g<1>{937.0f, 937.0f}", globals_)
            # These trajectories and 3 s USB trials were written for a 1.2 s stall latch. The production
            # 3 s latch is covered by the calibrated suite; with it a 3 s USB PID_TEST ends before it trips.
            globals_, replaced = re.subn(r"(constexpr uint32_t ROS2_STALL_MS = )\d+", r"\g<1>1200", globals_)
            assert replaced == 1
        names = (*ENCODER_FUNCTIONS, "probe", "appendStartTrace", "beginStartTrace", "stopMotors", "writeMkeChannels", "resetRosPid", "captureUsbPidSample", "rosStop", "rosFaultStop",
                 "parseRosUint32", "parseRosFloat", "checkReplyTimeout", "promoteReply", "queueRosReply", "serviceUsbTx", "queueUsbResult", "rejectUsbTest",
                 "validControl", "loadableControl", "configureRos", "faultAckReply", "faultAckGuard", "faultAckVin", "serviceFaultAck", "beginGroundTrial", "executeRosLine", "handleRosLine", "rosLineHasCommandPrefix", "pollRosSerial", "pollUsbSerial", "runMotorDiag", "runRosBench", "wheelPid", "groundWritePwm", "groundStartupVin", "serviceGroundTest", "serviceFloorProbe", "runRosMotorAndWatchdog")
        suite=HARNESS if historical else HARNESS.split("int main() {")[0]+CALIBRATED_CPR_SUITE
        if not historical:
            names+=("wrap","updateOdom")
        label="motor_diag" if historical else "calibrated_cpr"
        if body is not None:
            suite=HARNESS.split("int main() {")[0]+body
            label="floor_probe_d2"
        if "@FLOOR_STALL_CAPTURE@" in suite:
            with (ROOT / "floor_probe_v2_d2_1795434953847570064_0.csv").open(newline="") as capture:
                rows=list(csv.DictReader(capture))
            origin=int(rows[0]["esp_ms"])
            frames=",".join("{%d,%s,%s}" % (int(row["esp_ms"])-origin,row["left_ticks"],row["right_ticks"])
                            for row in rows)
            suite=suite.replace("@FLOOR_STALL_CAPTURE@",frames)
        harness = BUILD / (label+".cpp")
        harness.write_text(with_ota(suite).replace("@GLOBALS@", globals_).replace("@ENCODER_GLOBALS@", encoder_globals(source)).replace("@FUNCTIONS@", "\n\n".join(
            production_function(source, name) for name in names)), encoding="utf-8")
        binary = BUILD / (label+(".exe" if sys.platform == "win32" else ""))
        subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-ftrapv", "-I", str(BUILD),
                        "-I", str(ROOT / "include"), "-I", str(ROOT / "lib/MKE_I2C_MotorDriver/src"),
                        str(harness), str(ROOT / "lib/MKE_I2C_MotorDriver/src/MKE_I2C_MotorDriver.cpp"),
                        "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)

    def test_firmware_integration_with_historical_cpr(self):
        self.run_firmware_suite(historical=True)

    def test_calibrated_cpr_odometry_replay_and_motor_safety(self):
        self.run_firmware_suite(historical=False)

    def test_ros_wheel_ramp_cfg_is_ram_only_and_reaches_wheel_pid(self):
        # Own body: keeps this check independent of the shared HARNESS main.
        self.run_firmware_suite(historical=False, body=r'''
int main() {
  fresh();
  rosRampMps2=ROS2_RAMP_DEFAULT_MPS2; rosRampProportional=false;
  rosEStop=true; rosMotionActive=false;
  // CFG: RAM only (accepted even when NVS fails, writes nothing), bounded, ESTOP-only.
  prefs.fail=true;
  const size_t nvsWrites=prefs.writes, nvsOther=prefs.otherWrites;
  assert(configureRos("RAMP","0.40") && std::fabs(rosRampMps2-.40f)<1e-6f);
  assert(configureRos("RAMP_PROP","1") && rosRampProportional);
  assert(!configureRos("RAMP","0.09") && !configureRos("RAMP","0.41") && !configureRos("RAMP","nan"));
  assert(!configureRos("RAMP_PROP","2") && std::fabs(rosRampMps2-.40f)<1e-6f && rosRampProportional);
  rosEStop=false;assert(!configureRos("RAMP","0.30"));rosEStop=true;
  rosMotionActive=true;assert(!configureRos("RAMP_PROP","0"));rosMotionActive=false;
  assert(prefs.writes==nvsWrites && prefs.otherWrites==nvsOther);
  prefs.fail=false;
  // Production VEL: wheelPid ramps each wheel at base*|target|/max(|L|,|R|).
  rosLeftMps=.125f; rosRightMps=.24f;
  wheels[0]=WheelControl{}; wheels[1]=WheelControl{};
  pidDelta[0]=pidDelta[1]=0;
  for (uint32_t k=1;k<=4;++k) {
    wheelPid(0,.125f,0,.05f,1000+50*k);
    wheelPid(1,.24f,0,.05f,1000+50*k);
    assert(std::fabs(wheels[0].reference-k*.05f*.40f*.125f/.24f)<1e-5f);
    assert(std::fabs(wheels[1].reference-k*.05f*.40f)<1e-5f);
  }
  // Bench keeps the legacy 0.20 ramp whatever the CFG says.
  bench.active=true; wheels[0]=WheelControl{};
  wheelPid(0,.125f,0,.05f,2000);
  assert(std::fabs(wheels[0].reference-.05f*.20f)<1e-6f);
  bench.active=false;
  // Rollback values restore the legacy behaviour.
  assert(configureRos("RAMP","0.20") && configureRos("RAMP_PROP","0") && !rosRampProportional);
  wheels[0]=WheelControl{};
  wheelPid(0,.125f,0,.05f,3000);
  assert(std::fabs(wheels[0].reference-.05f*.20f)<1e-6f);
  std::puts("PASS ros wheel ramp cfg");
}
''')

    def test_breakaway_assist_cfg_is_ram_only_and_reaches_wheel_pid(self):
        self.run_firmware_suite(historical=False, body=r'''
int main() {
  fresh();
  rosEStop=true; rosMotionActive=false; rosBreakawayHoldPwm=0; smoothPiEnabled=false;
  prefs.fail=true;
  const size_t nvsWrites=prefs.writes, nvsOther=prefs.otherWrites;
  // 1 is refused without smooth PI (it would do nothing); 0 is always accepted.
  assert(!configureRos("BREAKAWAY","1") && !configureRos("BREAKAWAY","110") && rosBreakawayHoldPwm==0);
  assert(configureRos("BREAKAWAY","0"));
  smoothPiEnabled=true;
  assert(configureRos("BREAKAWAY","110") && rosBreakawayHoldPwm==110);
  assert(configureRos("BREAKAWAY","1") && rosBreakawayHoldPwm==KICK_HOLD_DEFAULT_PWM);
  assert(!configureRos("BREAKAWAY","2") && !configureRos("BREAKAWAY","79") && !configureRos("BREAKAWAY","151"));
  rosEStop=false;assert(!configureRos("BREAKAWAY","0") && rosBreakawayHoldPwm==KICK_HOLD_DEFAULT_PWM);rosEStop=true;
  assert(prefs.writes==nvsWrites && prefs.otherWrites==nvsOther);
  prefs.fail=false;
  pidDelta[0]=0;
  auto push=[](){
    wheels[0]=WheelControl{};float peak=0;
    for (uint32_t k=1;k<=8;++k) {wheelPid(0,.125f,0,.05f,1000+50*k);peak=std::max(peak,wheels[0].stuckMs);}
    return peak;
  };
  assert(push()>0);
  bench.active=true;assert(push()==0);bench.active=false;  // bench trials never get the push
  assert(configureRos("BREAKAWAY","0") && push()==0);
  // Turning smooth PI off also forgets the level, so it cannot return by itself.
  assert(configureRos("BREAKAWAY","110") && configureRos("SMOOTH_PI","0") && rosBreakawayHoldPwm==0);
  std::puts("PASS breakaway cfg");
}
''')

    def test_ota_maintenance_interlock_and_network_failures(self):
        self.run_firmware_suite(historical=False, body=r'''
int main() {
  for (int owner=0;owner<13;++owner) {
    fresh();
    switch (owner) {
      case 0: rosMotionActive=true; break;
      case 1: bench.active=true; break;
      case 2: floorProbe.phase=FloorProbePhase::VERIFY_STOP; break;
      case 3: ground.phase=GroundPhase::VERIFY_STOP; break;
      case 4: calVel.state=CalVelState::READY; break;
      case 5: ramPi.enabled=true; break;
      case 6: pTrialOverride=true; break;
      case 7: usbBenchOwner=true; break;
      case 8: armed=true; break;
      case 9: rosEStop=false; break;
      case 10: mkeLastPwm[1]=-65; break;
      case 11: testOtaHash=""; break;
      case 12: testOtaPartitions=false; break;
    }
    assert(!command("OTA,1,ENTER",CommandPort::PiUart));
    assert(!otaLocked() && Wire.packets.empty() && WiFi.radio==WIFI_OFF);
    assert(!strcmp(rosFault,"STARTUP_ESTOP"));
  }
  // Power absent at boot, power lost after a successful probe, and one-channel NACKs.
  for (int failed : {0,2,110,111}) {
    fresh();
    if (failed==0) mkeOK=false;
    else if (failed==2) Wire.errors[110]=Wire.errors[111]=2;
    else Wire.errors[failed]=2;
    assert(!command("OTA,1,ENTER",CommandPort::PiUart));
    assert(strstr(rosPendingReply,"OTA_STOP_UNCONFIRMED"));
    assert(commands(110)==(failed?1:0) && commands(111)==(failed?1:0));
    assert(!otaLocked() && rosEStop && !rosMotionActive);
    serviceOtaMaintenance();
    assert(WiFi.radio==WIFI_OFF && WiFi.attempts.empty() && !ArduinoOTA.server);
  }
  fresh();
  assert(command("OTA,1,ENTER",CommandPort::UsbConsole));
  ++encoderEdges[0].irq[0];
  serviceOtaMaintenance();
  assert(!strcmp(otaStatus(),"ENCODER_MOVING") && otaLocked() && WiFi.radio==WIFI_OFF);

  for (int network=0;network<4;++network) {
    fresh();
    // Both parsers run before maintenance service. Buffered requests must already be locked.
    Serial1.input="OTA,1,ENTER\nESTOP,2,0,PROD\nVEL,3,0.1,0.1\n";
    Serial.input="ESTOP,4,0\nUSB,5,TAKE\n";
    pollRosSerial();pollUsbSerial();
    assert(otaLocked() && rosEStop && !rosMotionActive && !usbBenchOwner && commands(106)==0 && commands(109)==0);
    assert(!strcmp(otaStatus(),"CHECKING_STOP") && WiFi.radio==WIFI_OFF);
    for (auto port : {CommandPort::PiUart,CommandPort::UsbConsole}) {
      for (const char *line : {"USB,6,TAKE","BENCH,7,L,60,100","MOTOR_DIAG,8,B,CW,60,100",
                                "PID_TEST,9,L,0.05","FLOOR_PROBE_V2,10,START","CAL_VEL,11,START",
                                "ESTOP,12,0,PI10","GROUND_TEST,13,START","FAULT_ACK,14,ACK"}) {
        assert(!command(line,port));
        assert(!strcmp(rejectCode,"OTA_LOCKED"));
      }
      assert(command("OTA,15,STATUS",port));
    }
    hostMs+=FAULT_ACK_QUIET_MS-1;serviceOtaMaintenance();
    assert(WiFi.attempts.empty() && !ArduinoOTA.server);
    ++hostMs;serviceOtaMaintenance();
    assert(WiFi.attempts==std::vector<std::string>{"primary"});
    if (network>=1) {
      hostMs+=OTA_WIFI_WAIT_MS;serviceOtaMaintenance();
      assert((WiFi.attempts==std::vector<std::string>{"primary","fallback"}));
    }
    if (network==2) {
      hostMs+=OTA_WIFI_WAIT_MS;serviceOtaMaintenance();
      assert(!strcmp(otaStatus(),"WIFI_OFFLINE"));
    } else {
      WiFi.link=WL_CONNECTED;serviceOtaMaintenance();
      assert(!strcmp(otaStatus(),"READY") && ArduinoOTA.server);
      if (network==3) WiFi.link=0;
      else ArduinoOTA.injectError=true;
      serviceOtaMaintenance();
      assert(!strcmp(otaStatus(),network==3?"WIFI_OFFLINE":"OTA_ERROR"));
    }
    assert(WiFi.radio==WIFI_OFF && !ArduinoOTA.server && otaLocked() && rosEStop);
    assert(!command("ESTOP,20,0,PROD",CommandPort::PiUart) && commands(106)==0 && commands(109)==0);
    assert(command("ESTOP,21,1",CommandPort::PiUart) && rosEStop);
  }
}
''')

    def test_floor_d2_real_csv_trend_and_i2c_latency(self):
        with (ROOT / "floor_probe_v2_d2_1795436940040011637_0.csv").open(newline="") as capture:
            rows=list(csv.DictReader(capture))
        origin=int(rows[0]["esp_ms"])
        active=[row for row in rows if row["state"]=="ACTIVE"]
        self.assertEqual(int(active[-1]["esp_ms"]),97027)
        self.assertEqual(active[-1]["root_fault"],"FLOOR_OVERSPEED")
        frames=",".join("{%d,%s,%s}" % (int(row["esp_ms"])-origin,row["left_ticks"],row["right_ticks"])
                        for row in active)
        body=r'''
int main() {
  const int capture[][3]={@CAPTURE@};
  for (int latency : {0,1}) {
    fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
    const auto request="FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54";
    assert(command(request,CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    Wire.transactionMs=latency;
    hostMs+=250;runRosMotorAndWatchdog();
    const auto start=floorProbe.started;
    unsigned seq=22;
    for (const auto &sample:capture) {
      if (!sample[0]) continue;
      hostMs=start+sample[0];rawL=sample[1];rawR=-sample[2];
      assert(command("FLOOR_PROBE_V2,"+std::to_string(seq++)+",HB,20",CommandPort::PiUart));
      runRosMotorAndWatchdog();
      for (int i=0;i<2;++i) {
        const auto &row=floorProbeTrace[floorProbe.count-1];
        assert(abs(row.acknowledged[i])<=60 && abs(row.acknowledged[i])>=floorProbe.sustain[i]);
      }
      if (sample[0]==153) assert(mkeLastPwm[0]==58); // Old controller boosted LEFT to 60 here.
      if (sample[0]==179) {
        const auto &row=floorProbeTrace[floorProbe.count-1];
        assert(row.reason[1]==FloorPwmReason::TREND_TRIM && row.acknowledged[1]==-54);
        assert(command("GET,900,FLOOR_PROBE_V2",CommandPort::PiUart));
      }
      if (floorProbe.phase!=FloorProbePhase::ACTIVE) break;
    }
    const auto &stop=floorProbeTrace[floorProbe.count-1];
    printf("overspeed CSV replay (%d ms/I2C): STOP +%u ms, %s, RIGHT raw %.5f, estimated %.5f\n",
      latency,floorProbe.stopCommandMs-start,floorProbe.fault,stop.raw[1],stop.estimate[1]);
    assert(floorProbe.stopCommandMs-start==204u+latency && !strcmp(floorProbe.fault,"FLOOR_SPEED_PREDICTED"));
    assert(stop.raw[1]<FLOOR_PROBE_RAW && stop.filtered[1]<FLOOR_PROBE_FILTERED && stop.estimate[1]<.06f);
    assert(stop.reason[0]==FloorPwmReason::STOP && stop.reason[1]==FloorPwmReason::STOP);
    assert(floorProbe.stopAck && floorProbe.stopped-floorProbe.stopCommandMs==2u*latency);
    const auto drives=commands(106)+commands(109);
    // No counterfactual motor motion is inferred from recorded ticks after this earlier STOP.
    for (int i=0;i<6;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.encoderQuiet && floorProbe.phase==FloorProbePhase::FAULT && rosEStop);
    assert(commands(106)+commands(109)==drives && !mkeLastPwm[0] && !mkeLastPwm[1]);
    assert(command("GET,901,FLOOR_PROBE_V2,7",CommandPort::PiUart) && strstr(rosPendingReply,"TREND_TRIM"));
  }
  // A hypothetical motor that responds to the trend trim can finish 4 cm; STOP still monitors coasting.
  for (int afterStop : {0,1,2,3}) {
    fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
    assert(command("FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54",CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    const auto start=floorProbe.started;
    unsigned seq=22;
    for (const auto &sample:capture) {
      if (!sample[0] || sample[0]>179) continue;
      hostMs=start+sample[0];rawL=sample[1];rawR=-sample[2];
      if (afterStop==3 && sample[0]==179) Wire.errors[109]=2;
      assert(command("FLOOR_PROBE_V2,"+std::to_string(seq++)+",HB,20",CommandPort::PiUart));
      runRosMotorAndWatchdog();
    }
    if (afterStop==3) {
      assert(!strcmp(floorProbe.fault,"FLOOR_DRIVE_I2C") && floorProbe.stopAck && rosEStop);
      continue;
    }
    assert(mkeLastPwm[1]==-54 && floorProbe.phase==FloorProbePhase::ACTIVE);
    for (int i=0;i<40 && floorProbe.phase==FloorProbePhase::ACTIVE;++i) {
      hostMs+=25;rawL+=5+i%2;rawR-=5+i%2;
      assert(command("FLOOR_PROBE_V2,"+std::to_string(seq++)+",HB,20",CommandPort::PiUart));
      runRosMotorAndWatchdog();
      const auto &row=floorProbeTrace[floorProbe.count-1];
      for (int side=0;side<2;++side) {
        assert(row.raw[side]<FLOOR_PROBE_RAW && row.filtered[side]<FLOOR_PROBE_FILTERED);
        assert(abs(row.acknowledged[side])>=floorProbe.sustain[side] && abs(row.acknowledged[side])<=60);
      }
    }
    printf("responsive D2: STOP +%u ms, %s\n",floorProbe.stopCommandMs-start,floorProbe.fault);
    if (strcmp(floorProbe.fault,"NONE")) {
      const auto &row=floorProbeTrace[floorProbe.count-1];
      const auto &prev=floorProbeTrace[floorProbe.count-2];
      printf("raw %.5f/%.5f, estimate %.5f/%.5f, prev estimate %.5f/%.5f, pwm %d/%d\n",
        row.raw[0],row.raw[1],row.estimate[0],row.estimate[1],prev.estimate[0],prev.estimate[1],row.acknowledged[0],row.acknowledged[1]);
    }
    assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault,"NONE") && floorProbe.stopAck);
    const auto &goal=floorProbeTrace[floorProbe.count-1];
    assert(std::max(goal.ticks[0]*metresPerTick(0,wheelDiameterM),goal.ticks[1]*metresPerTick(1,wheelDiameterM))>=FLOOR_PROBE_GOAL);
    const auto drives=commands(106)+commands(109);
    hostMs+=25;
    if (afterStop==1) rawR-=10;
    if (afterStop==2) {rawL+=90;rawR-=90;}
    runRosMotorAndWatchdog();
    for (int i=0;i<6;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    const char *faults[]={"NONE","FLOOR_OVERSPEED","FLOOR_DISTANCE_LIMIT"};
    assert(!strcmp(floorProbe.fault,faults[afterStop]) && floorProbe.encoderQuiet && rosEStop);
    assert(floorProbe.phase==(afterStop?FloorProbePhase::FAULT:FloorProbePhase::DONE));
    assert(commands(106)+commands(109)==drives);
  }
  // Worst allowed I2C writes retain the sampled-time/lease guards; an overrun never writes the peer.
  for (int latency : {25,26}) {
    fresh();floorProbe.version=2;floorProbe.stage=1;floorProbe.phase=FloorProbePhase::DONE;
    assert(!command("FLOOR_PROBE_V2,19,START,D2,"+std::to_string(rosBootId)+",66,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54",CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,20,START,D2,"+std::to_string(rosBootId)+",60,FLOOR_CLEAR_CUTOFF_EXCLUSIVE,51,54",CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    hostMs+=250;runRosMotorAndWatchdog();
    const auto peer=commands(109);
    Wire.commandLatency[106]=latency;Wire.commandLatency[109]=latency;
    hostMs+=50;rawL+=5;rawR-=5;runRosMotorAndWatchdog();
    if (latency==26) {
      assert(!strcmp(floorProbe.fault,"FLOOR_I2C_TIMING") && commands(109)==peer);
    } else {
      assert(floorProbe.phase==FloorProbePhase::ACTIVE && commands(109)==peer+1);
      hostMs+=1;runRosMotorAndWatchdog();
      assert(!strcmp(floorProbe.fault,"FLOOR_SAMPLE_TIMING"));
    }
    assert(floorProbe.stopAck && rosEStop && !rosMotionActive);
  }
}
'''
        self.run_firmware_suite(historical=False,body=body.replace("@CAPTURE@",frames))

    def test_floor_v2_d1_pwm_range_csv_replay_and_faults(self):
        def load_active_frames(path):
            with path.open(newline="") as capture:
                rows = [r for r in csv.DictReader(capture) if r["state"] == "ACTIVE"]
            origin = int(rows[0]["esp_ms"])
            return ",".join("{%d,%s,%s}" % (int(r["esp_ms"]) - origin, r["left_ticks"], r["right_ticks"]) for r in rows)

        pass_frames = load_active_frames(ROOT / "motor_logs" / "floor_probe_v2_d1_1795438536796610035_0.csv")
        fail_frames = load_active_frames(ROOT / "motor_logs" / "floor_probe_v2_d1_1795443216530205540_0.csv")
        body = r'''
int main() {
  const std::string approval = ",FLOOR_CLEAR_CUTOFF_EXCLUSIVE";

  // 1. PWM range & version isolation: V2 D1 allows 60..70, rejects <60 / >70 / >MAXPWM; V1 D1 stays locked to 70.
  for (int bad : {0, 59, 71}) {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(!command("FLOOR_PROBE_V2,20,START,D1," + boot + "," + std::to_string(bad) + approval, CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_ARGUMENT"));
    assert(commands(106) == 0 && commands(109) == 0);
  }
  for (int v1Bad : {60, 65}) {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(!command("FLOOR_PROBE_V1,20,START,D1," + boot + "," + std::to_string(v1Bad) + approval, CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_ARGUMENT"));
    assert(commands(106) == 0 && commands(109) == 0);
  }
  // MAXPWM cap enforced for V2 D1.
  for (int side : {0, 1}) {
    fresh();
    control.wheel[side].maximum = 64;
    const auto boot = std::to_string(rosBootId);
    assert(!command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_CONFIG"));
    assert(commands(106) == 0 && commands(109) == 0);
  }
  // Valid V2 D1 PWMs (60, 65, 70): signed drive (+pwm / -pwm), single pulse, lease <= 120, baselineVin recorded.
  for (int okPwm : {60, 65, 70}) {
    fresh();
    Wire.vin = 12250;
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + "," + std::to_string(okPwm) + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::ACTIVE && commands(106) == 1 && commands(109) == 1);
    assert(floorProbeTrace[0].acknowledged[0] == okPwm && floorProbeTrace[0].acknowledged[1] == -okPwm);
    assert(floorProbeTrace[0].lease[0] <= FLOOR_PROBE_LEASE_MS && floorProbeTrace[0].lease[1] <= FLOOR_PROBE_LEASE_MS);
    assert(floorProbe.baselineVin >= 12.2f && floorProbe.baselineVin <= 12.3f);
    for (int i = 0; i < 2; ++i) { hostMs += 25; rawL += 4; rawR -= 4; runRosMotorAndWatchdog(); }
    assert(rosEStop && !rosMotionActive && floorProbe.phase == FloorProbePhase::VERIFY_STOP);
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && !strcmp(floorProbe.fault, "NONE") &&
           floorProbe.stopAck && floorProbe.encoderQuiet && commands(106) == 1 && commands(109) == 1);
  }

  // 2. Replay of both real D1 PWM70 CSVs preserves exact PASS and FAIL FLOOR_OVERSPEED outcomes.
  const int passCap[][3] = {@PASS_CAPTURE@};
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",70" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    const auto start = floorProbe.started;
    for (const auto &s : passCap) {
      if (!s[0]) continue;
      hostMs = start + s[0]; rawL = s[1]; rawR = -s[2];
      runRosMotorAndWatchdog();
    }
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault, "NONE"));
    assert(floorProbe.stopCommandMs - start == 51);
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && floorProbe.stopAck && floorProbe.encoderQuiet);
  }
  const int failCap[][3] = {@FAIL_CAPTURE@};
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",70" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    const auto start = floorProbe.started;
    for (const auto &s : failCap) {
      if (!s[0]) continue;
      hostMs = start + s[0]; rawL = s[1]; rawR = -s[2];
      runRosMotorAndWatchdog();
    }
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_OVERSPEED"));
    assert(floorProbe.stopCommandMs - start == 51);
    assert(floorProbeTrace[floorProbe.count - 1].raw[1] >= FLOOR_PROBE_RAW);
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::FAULT && floorProbe.stopAck && floorProbe.encoderQuiet);
  }

  // 3. Fault scenarios at V2 D1 PWM65: overspeed, no-progress, direction, low VIN, heartbeat timeout.
  // 3a. FLOOR_OVERSPEED at PWM65
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 9; runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_OVERSPEED"));
  }
  // 3b. FLOOR_NO_PROGRESS at PWM65
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    for (int i = 0; i < 4; ++i) { hostMs += 25; rawL += 1; rawR -= 1; runRosMotorAndWatchdog(); }
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_NO_PROGRESS"));
  }
  // 3c. FLOOR_DIRECTION at PWM65
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawR += 3; runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_DIRECTION"));
  }
  // 3d. FLOOR_VIN before PWM65 activation -> motor never driven
  {
    fresh();
    Wire.vin = 7000;
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_VIN"));
    assert(commands(106) == 0 && commands(109) == 0);
  }
  // 3e. FLOOR_HEARTBEAT_TIMEOUT before activation -> motor never driven
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",65" + approval, CommandPort::PiUart));
    hostMs += 500; runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_HEARTBEAT_TIMEOUT"));
    assert(commands(106) == 0 && commands(109) == 0);
  }
}
'''
        self.run_firmware_suite(
            historical=False,
            body=body.replace("@PASS_CAPTURE@", pass_frames).replace("@FAIL_CAPTURE@", fail_frames),
        )

    def test_floor_v2_d1_short_state_machine_and_fault_injection(self):
        body = r'''
int main() {
  const std::string approval = ",FLOOR_CLEAR_CUTOFF_EXCLUSIVE";

  // 1. Rejection checks: V1 rejects D1_SHORT; V2 rejects invalid pulse/PWM/MAXPWM.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(!command("FLOOR_PROBE_V1,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_ARGUMENT"));
    for (int badPulse : {0, 29, 51}) {
      assert(!command("FLOOR_PROBE_V2,21,START,D1_SHORT," + boot + ",65" + approval + "," + std::to_string(badPulse), CommandPort::PiUart));
      assert(strstr(rosPendingReply, "FLOOR_PULSE_APPROVAL"));
    }
    for (int badPwm : {59, 71}) {
      assert(!command("FLOOR_PROBE_V2,22,START,D1_SHORT," + boot + "," + std::to_string(badPwm) + approval + ",40", CommandPort::PiUart));
      assert(strstr(rosPendingReply, "FLOOR_ARGUMENT"));
    }
    control.wheel[1].maximum = 64;
    assert(!command("FLOOR_PROBE_V2,23,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_CONFIG"));
    assert(commands(106) == 0 && commands(109) == 0);
  }

  // 2. Valid D1_SHORT (PWM65, 40 ms): READY -> ACTIVE -> PULSE_COAST -> VERIFY_STOP -> DONE.
  //    Single I2C DRIVE per wheel (timer == 40 ms), isolated from D2 and no second run in same boot.
  {
    fresh();
    Wire.vin = 12400;
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::ACTIVE && commands(106) == 1 && commands(109) == 1);
    assert(floorProbeTrace[0].acknowledged[0] == 65 && floorProbeTrace[0].acknowledged[1] == -65);
    assert(floorProbeTrace[0].lease[0] == 40 && floorProbeTrace[0].lease[1] == 40);
    // Sample 1 at +25 ms: still ACTIVE, lease == 15 ms.
    hostMs += 25; rawL += 3; rawR -= 3; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::ACTIVE);
    assert(floorProbeTrace[1].phase == FloorProbePhase::ACTIVE &&
           floorProbeTrace[1].lease[0] == 15 && floorProbeTrace[1].lease[1] == 15);
    // At +40 ms (between samples): scheduled pulse expires -> transitions to PULSE_COAST.
    hostMs += 15; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::PULSE_COAST && !rosEStop && rosMotionActive);
    // Sample 2 at +50 ms (+10 ms coast): sufficient progress (+5/+5 -> total 8/8 >= 6) -> VERIFY_STOP -> DONE.
    hostMs += 10; rawL += 5; rawR -= 5; runRosMotorAndWatchdog();
    assert(floorProbeTrace[2].phase == FloorProbePhase::PULSE_COAST &&
           floorProbeTrace[2].lease[0] == 0 && floorProbeTrace[2].lease[1] == 0);
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && rosEStop && !rosMotionActive);
    assert(!strcmp(floorProbe.fault, "NONE") && commands(106) == 1 && commands(109) == 1);
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && floorProbe.stopAck && floorProbe.encoderQuiet);
    // Isolated: D1_SHORT cannot run again in same boot and does NOT unlock D2.
    assert(!command("FLOOR_PROBE_V2,25,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_STAGE"));
    assert(!command("FLOOR_PROBE_V2,26,START,D2," + boot + ",60" + approval + ",51,54", CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_STAGE"));
  }

  // 3. Fault injection: insufficient encoder progress after scheduled 40 ms pulse -> FAIL FLOOR_NO_PROGRESS + STOP.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 2; rawR -= 2; runRosMotorAndWatchdog();
    hostMs += 15; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::PULSE_COAST);
    hostMs += 10; rawL += 3; rawR -= 2; runRosMotorAndWatchdog(); // total L=5, R=4 (<6)
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_NO_PROGRESS"));
    assert(commands(106) == 1 && commands(109) == 1); // Never re-drives!
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::FAULT && floorProbe.stopAck && floorProbe.encoderQuiet);
  }

  // 4. Fault injection: abnormal lease expiry while ACTIVE (truncated lease != shortPulseMs) -> FLOOR_LEASE_EXPIRED.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    floorProbe.leaseMs[1] = 20; // Inject abnormal truncated lease on RIGHT
    hostMs += 25; rawL += 3; rawR -= 3; runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_LEASE_EXPIRED"));
  }

  // 5. Fault injection: insufficient heartbeat margin at drive() (< shortPulseMs) -> FLOOR_LEASE_MARGIN before I2C.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    hostMs += 250;
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 445; // hbAge = 445 ms -> remaining before 500 - 25 = 30 ms < 40 ms
    runRosMotorAndWatchdog();
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_LEASE_MARGIN"));
    assert(commands(106) == 0 && commands(109) == 0);
  }

  // 6. Fault injection: overspeed, direction, skew, and heartbeat timeout remain active during PULSE_COAST.
  for (int mode = 0; mode < 4; ++mode) {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 3; rawR -= 3; runRosMotorAndWatchdog();
    hostMs += 15; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::PULSE_COAST);
    if (mode == 0) { hostMs += 10; rawL += 9; rawR -= 4; runRosMotorAndWatchdog(); assert(!strcmp(floorProbe.fault, "FLOOR_OVERSPEED")); }
    if (mode == 1) { hostMs += 10; rawL += 3; rawR += 3; runRosMotorAndWatchdog(); assert(!strcmp(floorProbe.fault, "FLOOR_DIRECTION")); }
    if (mode == 2) { hostMs += 10; rawL += 50; rawR -= 3; runRosMotorAndWatchdog(); assert(!strcmp(floorProbe.fault, "FLOOR_WHEEL_SKEW")); }
    if (mode == 3) { hostMs += 500; runRosMotorAndWatchdog(); assert(!strcmp(floorProbe.fault, "FLOOR_HEARTBEAT_TIMEOUT")); }
    assert(rosEStop && !rosMotionActive);
  }

  // 7. I2C skew (2..20 ms) + pulses (30/40/50 ms) + sampling (25/26 ms):
  //    Wheel A finishing first must NOT trigger FLOOR_LEASE_EXPIRED while Wheel B has valid lease,
  //    and PULSE_COAST / PASS must NEVER happen before BOTH wheels pass leaseAck[i] + shortPulseMs.
  const int skewCases[][4] = {
    {30, 2, 18, 25}, // A ends at 32 ms, B ends at 50 ms (18 ms I2C latency on B)
    {40, 2, 18, 26}, // A ends at 42 ms, B ends at 60 ms -> at t=52 ms A has lease=0, B has lease=8
    {40, 15, 5, 25}, // A ends at 55 ms, B ends at 60 ms
    {50, 5, 10, 26}, // A ends at 55 ms, B ends at 65 ms -> at t=52 ms both qualified but STILL ACTIVE!
    {50, 2, 20, 25}, // A ends at 52 ms, B ends at 72 ms -> fits in 120 ms deadline
  };
  for (const auto &tc : skewCases) {
    fresh();
    Wire.commandLatency[106] = tc[1];
    Wire.commandLatency[109] = tc[2];
    const int pulseMs = tc[0], stepMs = tc[3];
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + "," + std::to_string(pulseMs), CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    const uint32_t start = floorProbe.started;
    assert(floorProbe.phase == FloorProbePhase::ACTIVE && commands(106) == 1 && commands(109) == 1);
    assert(floorProbe.leaseStart[0] == start && floorProbe.leaseAck[0] == start + (uint32_t)tc[1]);
    assert(floorProbe.leaseStart[1] == start + (uint32_t)tc[1] && floorProbe.leaseAck[1] == start + (uint32_t)(tc[1] + tc[2]));
    const uint32_t bothDoneAt = std::max(floorProbe.leaseAck[0], floorProbe.leaseAck[1]) + (uint32_t)pulseMs;
    // Step 1 ms at a time to simulate real loop() ticks, feeding encoder ticks on sample boundaries.
    uint32_t nextSample = start + (uint32_t)stepMs;
    int sampleNum = 0;
    while (floorProbe.phase == FloorProbePhase::ACTIVE || floorProbe.phase == FloorProbePhase::PULSE_COAST) {
      hostMs += 1;
      if (hostMs == nextSample) {
        ++sampleNum;
        if (sampleNum <= 2) { rawL += 4; rawR -= 4; }
        else { rawL += 1; rawR -= 1; } // Coast ticks after pulse ends
        nextSample += (uint32_t)stepMs;
      }
      runRosMotorAndWatchdog();
      if (hostMs < bothDoneAt) {
        assert(floorProbe.phase == FloorProbePhase::ACTIVE); // Never premature PULSE_COAST or PASS!
      }
    }
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault, "NONE"));
    assert(floorProbe.pulseCoastAt == bothDoneAt && floorProbe.pulseDone[0] && floorProbe.pulseDone[1]);
    assert(commands(106) == 1 && commands(109) == 1);
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && floorProbe.stopAck && floorProbe.encoderQuiet);
    assert(command("GET,95,FLOOR_PROBE_V2_TIMING", CommandPort::PiUart));
    assert(strstr(rosPendingReply, "FLOOR_PROBE_V2_TIMING,95,20,3,"));
  }

  // 8. Independent progress, rollback after qualification, and the 120 ms boundary.
  for (int mode=0;mode<8;++mode) {
    fresh();
    const auto boot=std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT,"+boot+",65"+approval+",50",CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    Wire.commandLatency[106]=mode<2?2:25;
    Wire.commandLatency[109]=mode<2?20:mode==7?26:mode>=4?25:24;
    hostMs+=250;runRosMotorAndWatchdog();
    const auto start=floorProbe.started;
    const auto step=[&](uint32_t age,int l,int r) {
      hostMs=start+age;rawL+=l;rawR-=r;runRosMotorAndWatchdog();
    };
    const auto stopsA=commands(110), stopsB=commands(111);
    if (mode<2) {
      step(25,3,0);step(52,3,3);
      assert(floorProbe.shortQualified[0] && !floorProbe.shortQualified[1]);
      step(81,mode==0?0:-1,3); // LEFT stopped, or rolled back below six net ticks.
    } else if (mode<7) {
      if (mode==4 || mode==5 || mode==6) {
        step(50,3,3);step(99,3,3);
        step(119,0,0);
        assert(floorProbe.phase==FloorProbePhase::PULSE_COAST && !rosEStop);
        if (mode>=5) Wire.errors[mode==5?110:111]=2;
        step(120,0,0); // Deadline before the next encoder sample is due.
      } else {
        step(49,3,3);
        step(90,3,3);
        step(mode==2?119:120,0,0);
      }
    }
    if (mode==7) {
      assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault,"FLOOR_I2C_TIMING"));
      assert(floorProbe.leaseStart[1]-start==25 && floorProbe.leaseAck[1]-start==51 &&
             !floorProbe.leaseMs[1] && !floorProbe.pulseDone[1]);
      assert(Wire.packets[Wire.packets.size()-2][2]==110 && Wire.packets.back()[2]==111);
    } else {
      assert(commands(110)==stopsA+1 && commands(111)==stopsB+1);
      assert(Wire.packets[Wire.packets.size()-2][2]==110 && Wire.packets.back()[2]==111);
      assert(floorProbe.stopSent && floorProbe.stopAck==(mode<5) && rosEStop && !rosMotionActive);
      assert(!strcmp(floorProbe.fault,(mode==1 || mode>=3)?"FLOOR_NO_PROGRESS":"NONE"));
      if (mode>=2) assert(floorProbe.stopCommandMs-start==(mode==2?119u:120u));
      if (mode>=5) assert(floorProbe.phase==FloorProbePhase::FAULT && stopError==2);
    }
  }

  // 9. Pulse timing across millis() wrap, including an ACK at timestamp zero.
  {
    fresh();hostMs=UINT32_MAX-261;
    const auto boot=std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT,"+boot+",65"+approval+",50",CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    Wire.commandLatency[106]=12;Wire.commandLatency[109]=10;
    hostMs+=250;runRosMotorAndWatchdog();
    const uint32_t start=floorProbe.started;
    assert(floorProbe.leaseAck[0]==0 && floorProbe.leaseStart[1]==0 && floorProbe.leaseAck[1]==10);
    hostMs=start+29;rawL+=3;rawR-=3;runRosMotorAndWatchdog();
    hostMs=start+59;rawL+=2;rawR-=2;runRosMotorAndWatchdog();
    hostMs=start+62;runRosMotorAndWatchdog();
    assert(floorProbe.pulseDone[0] && !floorProbe.pulseDone[1] && floorProbe.shortQualified[0]);
    hostMs=start+72;runRosMotorAndWatchdog();
    assert(floorProbe.phase==FloorProbePhase::PULSE_COAST && floorProbe.pulseCoastAt-start==72);
    hostMs=start+88;++rawL;--rawR;runRosMotorAndWatchdog();
    assert(floorProbe.phase==FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault,"NONE"));
    for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.phase==FloorProbePhase::DONE && floorProbe.stopAck && floorProbe.encoderQuiet);
    assert(commands(106)==1 && commands(109)==1);
  }

  // 10. DRIVE NACK on either channel still attempts both STOP packets.
  for (int failed : {106,109}) {
    fresh();
    const auto startCmd="FLOOR_PROBE_V2,20,START,D1_SHORT,"+std::to_string(rosBootId)+",65"+approval+",40";
    assert(command(startCmd,CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    Wire.errors[failed]=2;
    const auto stopsA=commands(110), stopsB=commands(111);
    hostMs+=250;runRosMotorAndWatchdog();
    const int wheel=failed==106?0:1;
    assert(floorProbe.leaseStart[wheel]==floorProbe.started && !floorProbe.leaseAck[wheel] &&
           !floorProbe.leaseMs[wheel] && !floorProbe.pulseDone[wheel]);
    assert(!strcmp(floorProbe.fault,"FLOOR_DRIVE_I2C") && floorProbe.stopAck && rosEStop && !rosMotionActive);
    assert(commands(110)==stopsA+1 && commands(111)==stopsB+1);
    assert(Wire.packets[Wire.packets.size()-2][2]==110 && Wire.packets.back()[2]==111);
    for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.phase==FloorProbePhase::FAULT && floorProbe.encoderQuiet);
    assert(!command(startCmd,CommandPort::PiUart));
    assert(commands(106)==1 && commands(109)==wheel);
  }

  // 11. Late service, late STOP dispatch, and overspeed while verifying STOP.
  for (int mode=0;mode<3;++mode) {
    fresh();
    const auto startCmd="FLOOR_PROBE_V2,20,START,D1_SHORT,"+std::to_string(rosBootId)+",65"+approval+",50";
    assert(command(startCmd,CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20",CommandPort::PiUart));
    if (mode<=1) {Wire.commandLatency[106]=25;Wire.commandLatency[109]=25;}
    hostMs+=250;runRosMotorAndWatchdog();
    const uint32_t start=floorProbe.started;
    const auto step=[&](uint32_t age,int ticks) {
      hostMs=start+age;rawL+=ticks;rawR-=ticks;runRosMotorAndWatchdog();
    };
    if (mode==0) {
      step(50,3);step(99,3);step(121,0);
      assert(floorProbe.stopCommandMs-start==121 && !strcmp(floorProbe.fault,"FLOOR_NO_PROGRESS"));
    } else if (mode==1) {
      // Emulate preemption between qualifying the sample and entering the STOP writer.
      step(50,3);step(99,3);step(100,0);
      assert(floorProbe.phase==FloorProbePhase::PULSE_COAST && floorProbe.shortQualified[0] &&
             floorProbe.shortQualified[1]);
      floorProbe.phase=FloorProbePhase::VERIFY_STOP;
      hostMs=start+120;rosStop(true);
      assert(!strcmp(floorProbe.fault,"FLOOR_NO_PROGRESS"));
    } else {
      step(25,3);step(50,3);
      assert(floorProbe.stopAck && !strcmp(floorProbe.fault,"NONE"));
      step(75,10);
      assert(!strcmp(floorProbe.fault,"FLOOR_OVERSPEED"));
    }
    assert(floorProbe.stopAck && rosEStop && !rosMotionActive);
    for (int i=0;i<5;++i) {hostMs+=50;runRosMotorAndWatchdog();}
    assert(floorProbe.phase==FloorProbePhase::FAULT && floorProbe.encoderQuiet);
    assert(commands(106)==1 && commands(109)==1);
  }

  // 12. STOP I2C error on exit from PULSE_COAST -> FAULT MKE_STOP_I2C_ERROR, stopAck == false.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1_SHORT," + boot + ",65" + approval + ",40", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 4; runRosMotorAndWatchdog();
    hostMs += 15; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::PULSE_COAST);
    Wire.errors[111] = 2; // Inject STOP B I2C error
    hostMs += 10; rawL += 4; rawR -= 4; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::FAULT && !floorProbe.stopAck && rosEStop && !rosMotionActive);
    assert(!strcmp(floorProbe.fault, "MKE_STOP_I2C_ERROR"));
  }
}
'''
        self.run_firmware_suite(historical=False, body=body)

    def test_floor_d2_trend_dwell_slow_below_target_and_single_wheel_recovery(self):
        # Synthetic replay built from the reported D2 TRACE milestones (Start PWM=60, sustain 35/38, target 0.05).
        # Explicitly synthetic test data (not the full raw Pi CSV).
        body = r'''
int main() {
  const std::string approval = ",FLOOR_CLEAR_CUTOFF_EXCLUSIVE";

  // 1. TREND_TRIM dwell guard: prevents back-to-back -4 cuts every 25 ms (60->56->52->50->46 in 128 ms).
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Build 100 ms window then ramp RIGHT across 0.051 -> 0.056 -> 0.064 m/s (synthetic TRACE ramp).
    step(4, 4); step(4, 5); step(4, 6); step(4, 6);
    step(4, 7); // First TREND_TRIM fires on RIGHT (dwell >= 75 ms): 60 -> 56.
    const int pwmAfterFirstTrim = abs(mkeLastPwm[1]);
    assert(pwmAfterFirstTrim == 56 && floorProbeTrace[floorProbe.count - 1].reason[1] == FloorPwmReason::TREND_TRIM);
    // 25 ms later (dwell == 25 < 75, raw < 0.068): MUST NOT stack another TREND_TRIM immediately.
    step(4, 7);
    assert(abs(mkeLastPwm[1]) == 56);
    // Verify PWM stayed within [38, 60] and never plunged to 46 in 128 ms.
    assert(abs(mkeLastPwm[1]) >= 52 && abs(mkeLastPwm[1]) <= 60);
    assert(command("STOP,999", CommandPort::PiUart));
    assert(rosEStop && !rosMotionActive);
  }

  // 2. Slow-rolling BELOW_TARGET (delta == 1 tick/25 ms): recovers PWM smoothly (+2 every 75 ms)
  //    while still blocking PWM increase when delta == 0 (jammed / dead encoder).
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Trim RIGHT down from 60 -> 58 -> 54 first.
    step(4, 4); step(4, 7); // RAW_LEAD -> 58
    assert(abs(mkeLastPwm[1]) == 58);
    step(4, 5); step(4, 6); step(4, 7); // dwell >= 75, rising -> TREND_TRIM -> 54
    const int trimmedPwm = abs(mkeLastPwm[1]);
    assert(trimmedPwm < 58);
    // Now RIGHT decelerates to slow rolling (1 tick per 25 ms -> est ~0.009..0.025 m/s, rise <= 0).
    // After 75 ms dwell, BELOW_TARGET must fire (+2 PWM) even with delta == 1!
    step(3, 1); step(3, 1); step(3, 1);
    assert(floorProbe.phase == FloorProbePhase::ACTIVE);
    assert(abs(mkeLastPwm[1]) == trimmedPwm + 2);
    assert(floorProbeTrace[floorProbe.count - 1].reason[1] == FloorPwmReason::BELOW_TARGET);
    assert(command("STOP,999", CommandPort::PiUart));
  }

  // 3. Single-wheel RECOVERY (one wheel slows with fresh forward tick < 75 ms while peer rolls)
  //    recovers RIGHT before PEER_STOP (100 ms) and reaches 4 cm goal -> DONE.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Trim RIGHT to 58 while rolling, then RIGHT slows (1, 0, 0 -> noProgressMs=75, lastForward=50 < 75)
    // while LEFT keeps rolling (noProgressMs=0).
    step(4, 4); step(4, 7); // RIGHT RAW_LEAD -> 58
    assert(abs(mkeLastPwm[1]) == 58);
    step(3, 1); // noProgressMs[1]=25, lastForward=now
    step(3, 0); // noProgressMs[1]=50
    step(3, 0); // noProgressMs[1]=75, est <= 0.025, lastForward age=50 < 75 -> single-wheel RECOVERY!
    const auto &rec = floorProbeTrace[floorProbe.count - 1];
    assert(floorProbe.phase == FloorProbePhase::ACTIVE && floorProbe.recoveryUsed && floorProbe.recoveryPending);
    assert(floorProbe.recoveryMask == 2 && rec.reason[1] == FloorPwmReason::RECOVERY);
    assert(abs(rec.acknowledged[1]) == 60); // min(60, 58 + 4) = 60, never exceeds cap
    // RIGHT responds with >= 6 ticks within 100 ms -> recoveryPending clears, continues to 4 cm goal -> DONE!
    step(3, 3); step(3, 4);
    assert(!floorProbe.recoveryPending && floorProbe.phase == FloorProbePhase::ACTIVE);
    for (int i = 0; i < 60 && floorProbe.phase == FloorProbePhase::ACTIVE; ++i) step(4, 4);
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && !strcmp(floorProbe.fault, "NONE"));
    for (int i = 0; i < 5; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && floorProbe.stopAck && floorProbe.encoderQuiet);
  }

  // 4. Safety check: single-wheel RECOVERY fails to progress -> FLOOR_RECOVERY_NO_PROGRESS + STOP.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    step(4, 4); step(4, 7); // RIGHT -> 58
    step(1, 1); step(1, 0); step(1, 0); // Triggers single-wheel RECOVERY on RIGHT (peer delta < 6)
    assert(floorProbe.recoveryUsed && floorProbe.recoveryPending);
    // RIGHT stays stuck (0 ticks) while LEFT barely creeps (peer delta < 6) -> FLOOR_RECOVERY_NO_PROGRESS!
    for (int i = 0; i < 4 && floorProbe.phase == FloorProbePhase::ACTIVE; ++i) step(0, 0);
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_RECOVERY_NO_PROGRESS"));
    assert(floorProbe.stopAck);
  }

  // 5. Safety check: dead encoder / true jam (0 ticks for >= 75 ms) MUST NOT trigger single-wheel RECOVERY
  //    and MUST still fault FLOOR_RIGHT_STALL via PEER_STOP at 100 ms.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    step(4, 4); step(4, 7); // RIGHT -> 58
    for (int i = 0; i < 4 && floorProbe.phase == FloorProbePhase::ACTIVE; ++i) step(3, 0);
    assert(rosEStop && !rosMotionActive && !strcmp(floorProbe.fault, "FLOOR_RIGHT_STALL"));
    assert(!floorProbe.recoveryUsed && floorProbeTrace[floorProbe.count - 1].reason[1] == FloorPwmReason::PEER_STOP);
    assert(floorProbe.stopAck);
  }
}
'''
        self.run_firmware_suite(historical=False, body=body)

    def test_floor_d2_floor_resistance_headroom_and_skew_trim(self):
        body = r'''
int main() {
  const std::string approval = ",FLOOR_CLEAR_CUTOFF_EXCLUSIVE";

  // 1. D2 with approved pwm=65 starts gently at 60, uses headroom <= 65 over floor resistance, and finishes DONE.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    assert(!command("FLOOR_PROBE_V2,19,START,D2," + std::to_string(rosBootId) + ",66" + approval + ",35,38", CommandPort::PiUart));
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",65" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    // Initial START must remain gentle at 60 even when cap is 65.
    assert(floorProbeTrace[0].requested[0] == 60 && floorProbeTrace[0].requested[1] == -60);
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Normal roll, then both wheels slow over tile grout / caster drag: BELOW_TARGET lifts 60->62, then RECOVERY kicks -> 65 (capped at p.pwm)!
    step(4, 4); step(4, 4); step(4, 4);
    assert(floorProbeTrace[floorProbe.count - 1].requested[0] == 62 && floorProbeTrace[floorProbe.count - 1].requested[1] == -62);
    step(1, 1); step(0, 0); step(0, 0);
    const auto &rec = floorProbeTrace[floorProbe.count - 1];
    assert(floorProbe.phase == FloorProbePhase::ACTIVE && floorProbe.recoveryUsed && floorProbe.recoveryPending);
    assert(rec.reason[0] == FloorPwmReason::RECOVERY && rec.reason[1] == FloorPwmReason::RECOVERY);
    assert(rec.requested[0] == 65 && rec.requested[1] == -65);
    // Wheels clear the grout and finish 4 cm goal.
    for (int i = 0; i < 45 && floorProbe.phase == FloorProbePhase::ACTIVE; ++i) step(4, 4);
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && floorProbe.stopAck);
    for (const auto &packet : Wire.packets)
      if (packet[2] == 106 || packet[2] == 109) assert(packet[6] <= 65 && packet[6] >= 35);
    for (int i = 0; i < 6; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && !strcmp(floorProbe.fault, "NONE") && floorProbe.encoderQuiet);
  }

  // 2. Skew-aware trim: when RIGHT is maxed at p.pwm and lags LEFT by >= 16 ticks, LEFT trims -2 instead of boosting.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",60" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Build >= 16 ticks lead on LEFT while RIGHT rolls slowly at maxed PWM 60 (no PEER_STOP since RIGHT keeps advancing >=2 ticks).
    for (int i = 0; i < 6; ++i) step(5, 2); // L=30, R=12 (lead=18 ticks), estL ~0.045, estR ~0.018
    bool leftTrimmed = false;
    for (uint32_t k = 1; k < floorProbe.count; ++k) {
      if (floorProbeTrace[k].reason[0] == FloorPwmReason::ABOVE_TARGET && floorProbeTrace[k].requested[0] == 58)
        leftTrimmed = true;
    }
    assert(leftTrimmed && floorProbe.phase == FloorProbePhase::ACTIVE);
  }

  // 3. Safety gates unchanged at pwm=65: overspeed still trips FLOOR_OVERSPEED, saved MAXPWM < 65 still rejects.
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    control.wheel[0].maximum = 64.0f;
    assert(!command("FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",65" + approval + ",35,38", CommandPort::PiUart));
    assert(!strcmp(rejectCode, "FLOOR_CONFIG"));
    control.wheel[0].maximum = 90.0f;
    assert(command("FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",65" + approval + ",35,38", CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 10; rawR -= 10;
    assert(command("FLOOR_PROBE_V2,22,HB,20", CommandPort::PiUart));
    runRosMotorAndWatchdog();
    assert(!strcmp(floorProbe.fault, "FLOOR_OVERSPEED") && floorProbe.stopAck && rosEStop && !rosMotionActive);
  }

  // 4. V2 D1 slow-roll qualification: L (+4,+4,+1=9), R (+2,+2,+2=6) passes within 95 ms lease; V1 D1 still requires delta>=2.
  {
    fresh();
    const auto boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V2,20,START,D1," + boot + ",60" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 2; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 2; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::ACTIVE);
    hostMs += 25; rawL += 1; rawR -= 2; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::VERIFY_STOP && floorProbe.stopAck && !strcmp(floorProbe.fault, "NONE"));
    for (int i = 0; i < 6; ++i) { hostMs += 50; runRosMotorAndWatchdog(); }
    assert(floorProbe.phase == FloorProbePhase::DONE && floorProbe.encoderQuiet);

    // V1 D1 remains unchanged (delta=1 resets consecutive, so it stays ACTIVE at 75 ms).
    fresh();
    const auto v1Boot = std::to_string(rosBootId);
    assert(command("FLOOR_PROBE_V1,20,START,D1," + v1Boot + ",70" + approval, CommandPort::PiUart));
    assert(command("FLOOR_PROBE_V1,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 2; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 4; rawR -= 2; runRosMotorAndWatchdog();
    hostMs += 25; rawL += 1; rawR -= 2; runRosMotorAndWatchdog();
    assert(floorProbe.phase == FloorProbePhase::ACTIVE);
  }

  // 5. High-speed ABOVE_TARGET guard: when est >= 0.060 m/s, trims -4 PWM at dwell=50 ms (prevents 0.08 overspeed).
  {
    fresh(); floorProbe.version = 2; floorProbe.stage = 1; floorProbe.phase = FloorProbePhase::DONE;
    const auto req = "FLOOR_PROBE_V2,20,START,D2," + std::to_string(rosBootId) + ",65" + approval + ",35,38";
    assert(command(req, CommandPort::PiUart) && command("FLOOR_PROBE_V2,21,HB,20", CommandPort::PiUart));
    hostMs += 250; runRosMotorAndWatchdog();
    unsigned seq = 22;
    const auto step = [&](int l, int r, int dt = 25) {
      hostMs += dt; rawL += l; rawR -= r;
      assert(command("FLOOR_PROBE_V2," + std::to_string(seq++) + ",HB,20", CommandPort::PiUart));
      runRosMotorAndWatchdog();
    };
    // Ramp smoothly to trigger TREND_TRIM at t=100 (60->56), then stay at est >= 0.060 -> must cut 56->52 at +50 ms!
    step(5, 5); step(6, 6); step(6, 6); step(7, 7); // t=100: TREND_TRIM 60->56
    assert(floorProbeTrace[floorProbe.count - 1].requested[0] == 56);
    step(7, 7); // t=125: dwell=25 (<50), est >= 0.060 -> holds 56
    assert(floorProbeTrace[floorProbe.count - 1].requested[0] == 56);
    step(7, 7); // t=150: dwell=50 (>=50), est >= 0.060 -> ABOVE_TARGET -2 -> 54!
    const auto &fastTrim = floorProbeTrace[floorProbe.count - 1];
    assert(fastTrim.reason[0] == FloorPwmReason::ABOVE_TARGET && fastTrim.requested[0] == 54);
    assert(fastTrim.reason[1] == FloorPwmReason::ABOVE_TARGET && fastTrim.requested[1] == -54);
  }
}
'''
        self.run_firmware_suite(historical=False, body=body)


    def test_pc_one_run_and_status_only(self):
        class LinkSimulation:
            def __init__(self, direction, fault=False):
                self.calls = []
                self.direction = direction
                self.fault = fault

            def request(self, name, *args, **kwargs):
                self.calls.append((name, args))
                if name == "MOTOR_DIAG":
                    return ["USB", "1", "MOTOR_DIAG_ACCEPTED"]
                state = "ACTIVE" if len(self.calls) == 2 else "FAULT" if self.fault else "DONE"
                return ["MOTOR_DIAG", "2", state, "B", self.direction, "70", "800", "800", "-80",
                        ".1", "12.0", "2" if self.fault else "0", "STOP_ACK", "1", "NONE"]

        for direction in ("CW", "CCW"):
            link = LinkSimulation(direction)
            args = type("Args", (), {"action": "b-cw" if direction == "CW" else "b-ccw",
                                      "pwm": 70, "duration_ms": 800})()
            with contextlib.redirect_stdout(io.StringIO()), patch.object(tool.time, "sleep"):
                self.assertEqual(tool.run_motor_diag(link, args), 0)
            self.assertEqual(link.calls, [("MOTOR_DIAG", ("B", direction, 70, 800)),
                                          ("GET", ("MOTOR_DIAG",)), ("GET", ("MOTOR_DIAG",))])
            with contextlib.redirect_stdout(io.StringIO()), patch.object(tool.time, "sleep"), \
                    self.assertRaises(RuntimeError):
                tool.run_motor_diag(LinkSimulation(direction, fault=True), args)

    def test_pc_pid_side_log_and_fault(self):
        class PidLink:
            def __init__(self, side, target, fault=False):
                self.side, self.target, self.fault, self.calls = side, target, fault, []

            def request(self, name, *args, **kwargs):
                self.calls.append((name, args))
                if name == "PID_TEST":
                    return ["USB", "1", "PID_TEST_ACCEPTED"]
                if args == ("PID_TRACE",):
                    return sample_trace(self.side)
                state = "ACTIVE" if len(self.calls) == 2 else "FAULT" if self.fault else "DONE"
                return ["PID_TEST", "2", state, self.side, str(self.target), str(self.target+.001),
                        str(self.target+.002), "48", "14", "840", "3000", "3000", "12", "0", "STOP_ACK", "1",
                        "LEFT_OVERSPEED" if self.fault else "NONE"]

        for side in ("LEFT", "RIGHT"):
            for target in (.06, .10, .15, .20):
                link = PidLink(side, target)
                args = type("Args", (), {"action": "pid-left" if side == "LEFT" else "pid-right", "target": target})()
                with contextlib.redirect_stdout(io.StringIO()) as output, patch.object(tool.time, "sleep"):
                    self.assertEqual(tool.run_pid_test(link, args), 0)
                self.assertIn("filtered,raw,last_pwm,delta,ticks", output.getvalue())
                self.assertIn(",".join(sample_trace(side)), output.getvalue())
                self.assertEqual(link.calls, [("PID_TEST", (side,f"{target:.6f}")),
                                              ("GET", ("PID_TEST",)), ("GET", ("PID_TRACE",)),
                                              ("GET", ("PID_TEST",)), ("GET", ("PID_TRACE",))])
                with contextlib.redirect_stdout(io.StringIO()), patch.object(tool.time, "sleep"), self.assertRaisesRegex(RuntimeError, "OVERSPEED"):
                    tool.run_pid_test(PidLink(side, target, fault=True), args)

    def test_pc_pid_cli_cleanup_after_fault(self):
        class Port:
            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def reset_input_buffer(self):
                pass

        class PidLink:
            def __init__(self):
                self.calls = []

            def get(self, name):
                if name == "PID":
                    return ["PID", "1", "65", "35", "0", "70", "90", "200"]
                return ["FW", "1", "V2_1_BENCH", "1", "2000", "MOTOR_DIAG", "PID_TEST", "PID_TARGET", "PID_TRACE"]

            def request(self, name, *args, **kwargs):
                self.calls.append((name, args))
                if name == "USB":
                    return ["USB", "1", "TAKEN" if args[0] == "TAKE" else "RELEASED"]
                if name == "PID_TEST":
                    return ["USB", "1", "PID_TEST_ACCEPTED"]
                if name == "STOP":
                    return ["USB", "1", "STOPPED"]
                if name == "GET" and not args:
                    return ["STAT", "1", "937", ".065", ".25", "1", "-1", "1", "1", "1", "-1"]
                if args == ("PID_TRACE",):
                    return sample_trace("LEFT")
                return ["PID_TEST", "2", "FAULT", "LEFT", ".15", "0", "0", "90", "0", "0",
                        "2000", "3000", "12", "0", "STOP_ACK", "1", "LEFT_WHEEL_STALL"]

        link = PidLink()
        with patch.object(sys, "argv", ["usb_bench_pc.py", "--port", "COM5", "pid-left", "0.15"]), \
                patch.object(tool.serial, "Serial", return_value=Port()), patch.object(tool, "Link", return_value=link), \
                patch.object(tool.time, "sleep"), contextlib.redirect_stdout(io.StringIO()), \
                self.assertRaisesRegex(RuntimeError, "LEFT_WHEEL_STALL"):
            tool.main()
        self.assertEqual(link.calls[-4:], [("STOP", ()), ("GET", ("PID_TEST",)), ("GET", ("PID_TRACE",)), ("USB", ("RELEASE",))])
        self.assertEqual(sum(name == "PID_TEST" for name, _ in link.calls), 1)

        self.assertIn(("PID_TEST", ("LEFT", "0.150000")), link.calls)

    def test_pc_pid_requires_firmware_capability_before_take(self):
        for extra, missing in (([], "PID_TEST"), (["PID_TEST"], "PID_TARGET"), (["PID_TEST", "PID_TARGET"], "PID_TRACE")):
            with patch.object(sys, "argv", ["usb_bench_pc.py", "pid-right", "0.15"]), \
                    patch.object(tool.serial, "Serial"), patch.object(tool, "Link") as link_class, \
                    patch.object(tool.time, "sleep"), contextlib.redirect_stdout(io.StringIO()):
                link = link_class.return_value
                link.get.return_value = ["FW", "1", "V2_1_BENCH", "1", "2000", "MOTOR_DIAG", *extra]
                with self.assertRaisesRegex(RuntimeError, "does not advertise " + missing):
                    tool.main()
                link.request.assert_not_called()

    def test_pc_take_denial_reports_driver_without_starting(self):
        with patch.object(sys, "argv", ["usb_bench_pc.py", "pid-left", "0.15"]), \
                patch.object(tool.serial, "Serial"), patch.object(tool, "Link") as link_class, \
                patch.object(tool.time, "sleep"), contextlib.redirect_stdout(io.StringIO()):
            link = link_class.return_value
            link.get.return_value = ["FW", "1", "V2_1_BENCH", "1", "2000", "MOTOR_DIAG", "PID_TEST", "PID_TARGET", "PID_TRACE"]
            link.request.side_effect = [
                ["USB", "2", "OWNER_PI", "ESTOP_1", "STARTUP_ESTOP", "MKE_0", "MOTION_0", "BENCH_0"],
                ["USB", "3", "DENIED_STOP_AND_CHECK_FAULT", "REJECT_DRIVER", "MKE_NOT_FOUND_0X40"],
            ]
            with self.assertRaisesRegex(RuntimeError, "REJECT_DRIVER,MKE_NOT_FOUND_0X40"):
                tool.main()
            self.assertEqual([call.args for call in link.request.call_args_list], [("USB", "STATUS"), ("USB", "TAKE")])

    def test_pc_rejects_out_of_range_without_opening_usb(self):
        for values in (["b-cw", "90", "800"], ["b-ccw", "70", "801"], ["b-cw", "55", "0"],
                       ["pid-left", "55"], ["pid-right", "70", "800"], ["pid-left", "nan"],
                       ["pid-right", "inf"], ["pid-left", "0"], ["pid-left", "-0.1"], ["pid-right", "0.20001"]):
            with patch.object(sys, "argv", ["usb_bench_pc.py", *values]), \
                    patch.object(tool.serial, "Serial") as connect, \
                    contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                tool.main()
            connect.assert_not_called()

    def test_pc_reports_exact_rejection_without_retry_or_estop_release(self):
        class RejectedLink:
            def __init__(self):
                self.calls = []

            def request(self, name, *args, **kwargs):
                self.calls.append((name, args))
                return ["USB", "1", "MOTOR_DIAG_REJECTED", "REJECT_PI_ACTIVE", "UART_PARTIAL_LINE"]

        link = RejectedLink()
        args = type("Args", (), {"action": "b-cw", "pwm": 55, "duration_ms": 400})()
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(
                RuntimeError, r"REJECT_PI_ACTIVE \(UART_PARTIAL_LINE\)"):
            tool.run_motor_diag(link, args)
        self.assertEqual(link.calls, [("MOTOR_DIAG", ("B", "CW", 55, 400))])

    def test_pc_finally_stops_logs_and_releases_after_usb_timeout(self):
        class FakePort:
            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def reset_input_buffer(self):
                pass

        class FakeLink:
            def __init__(self):
                self.calls = []
                self.stopped = False

            def get(self, name):
                return ["FW", "1", "V2_1_BENCH", "1", "2000", "MOTOR_DIAG"]

            def request(self, name, *args, **kwargs):
                self.calls.append((name, args))
                if name == "USB":
                    return ["USB", "1", {"TAKE": "TAKEN", "RELEASE": "RELEASED",
                                          "STATUS": "OWNER_PI"}[args[0]]]
                if name == "MOTOR_DIAG":
                    return ["USB", "1", "MOTOR_DIAG_ACCEPTED"]
                if name == "STOP":
                    self.stopped = True
                    return ["USB", "1", "STOPPED", "ESTOP_1"]
                if not self.stopped:
                    raise TimeoutError("simulated lost status response")
                return ["MOTOR_DIAG", "2", "ABORTED", "B", "CW", "70", "800", "100",
                        "0", "0", "12", "0", "STOP_ACK", "1", "NONE"]

        link = FakeLink()
        with patch.object(sys, "argv", ["usb_bench_pc.py", "--port", "COM5", "b-cw", "70", "800"]), \
                patch.object(tool.serial, "Serial", return_value=FakePort()), \
                patch.object(tool, "Link", return_value=link), patch.object(tool.time, "sleep"), \
                contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            tool.main()
        self.assertEqual(link.calls[-3:], [("STOP", ()), ("GET", ("MOTOR_DIAG",)), ("USB", ("RELEASE",))])
        self.assertEqual(sum(name == "MOTOR_DIAG" for name, _ in link.calls), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
