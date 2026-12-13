#pragma once

#include <Arduino.h>
#include "wheel_control.h"

class Preferences;
class MKE_I2C_MotorDriver;
class WebServer;

// Shared legacy state used by UART, control, diagnostics and safety.
constexpr int PIN_SDA = 8, PIN_SCL = 9;
// Physical wiring: GPIO4/5 = RIGHT, GPIO6/7 = LEFT
constexpr int PIN_LA = 6, PIN_LB = 7;
constexpr int PIN_RA = 4, PIN_RB = 5;
constexpr uint8_t MKE_ADDR = 0x40, MPU_ADDR = 0x68;
constexpr uint32_t CTRL_MS = 60, ODOM_MS = 20;
constexpr uint32_t IMU_STALE_MS = 250, STALL_MS = 800;
constexpr uint32_t HEARTBEAT_LIMIT_MS = 1500, MOTION_LIMIT_MS = 16000;
constexpr uint32_t ARM_LIMIT_MS = 120000, MAX_PULSE_MS = 600;
constexpr float PI_F = 3.14159265358979323846f;
// Counts per wheel revolution after the gearbox, including quadrature decoding.
constexpr float WHEEL_CPR[2] = {899.95f, 895.00f};
constexpr float MEAN_WHEEL_CPR = (WHEEL_CPR[0] + WHEEL_CPR[1]) * 0.5f;
constexpr float metresPerTick(int side, float diameter) { return PI_F * diameter / WHEEL_CPR[side]; }

// ROS2 serial protocol v1 is backward-compatible with the existing Pi bridge.
// ENC remains the ONLY unsolicited UART frame. IMU/MOT streams are OFF by
// default; enable only after the Pi parser supports the extra frame types.
constexpr bool ROS2_SERIAL_MODE = true;
constexpr bool ROS2_ENABLE_BENCH_MOTION = true; // Physical output; guarded by latched ESTOP + watchdog.
constexpr int ROS2_UART_RX_PIN = 17; // ESP32-S3 RX1: connect to Raspberry Pi GPIO14 (TX, physical pin 8)
constexpr int ROS2_UART_TX_PIN = 18; // ESP32-S3 TX1: connect to Raspberry Pi GPIO15 (RX, physical pin 10)
constexpr uint32_t ROS2_UART_BAUDRATE = 115200;
// USB Serial bench console (separate from GPIO Serial1 ROS bridge).
// USB commands are read ONLY in ROS2_SERIAL_MODE; motor ownership is exclusive.
constexpr uint32_t USB_SERIAL_BAUDRATE = 115200;
constexpr uint32_t ROS2_CMD_TIMEOUT_MS = 500;
constexpr uint32_t I2C_TIMEOUT_MS = 25;
constexpr uint32_t ROS2_LINE_IDLE_MS = 100, ROS2_LINE_MAX_MS = 250;
constexpr uint32_t USB_PID_TEST_MS = 3000;
constexpr float USB_PID_TARGET_MPS = 0.06f;
constexpr float USB_PID_MIN_MPS = 0.01f, USB_PID_MAX_MPS = 0.20f;
constexpr uint32_t ROS2_ENCODER_PERIOD_MS = 50;
constexpr uint32_t ROS2_MKE_RUN_MS = 160;
constexpr uint32_t LONG_HOLD_MS = 1500, LONG_BENCH_LIMIT_MS = 1825;
constexpr uint32_t SYSID_HOLD_3S_MS = 3000, SYSID_3S_LIMIT_MS = 3325;
constexpr float PWM_CONTROL_TARGET=.10f, PWM_CONTROL_LOW=.095f, PWM_CONTROL_HIGH=.105f;
constexpr uint32_t PWM_CONTROL_DWELL_MS=150, PWM_CONTROL_B_I2C_MS=10;
constexpr int VEL_TRIAL_MAX_PWM[2]={36,45};
constexpr int CAL_VEL_FF[2]={33,38};
constexpr uint32_t GROUND_TARGET_MMPS=50;
constexpr int GROUND_PI_FF[2]={33,38}, GROUND_PI_MAX_PWM[2]={36,45};
constexpr float GROUND_TARGET=GROUND_TARGET_MMPS/1000.0f, GROUND_GOAL=.09f, GROUND_MAX_DISTANCE=.10f, LOADED_MAX_DISTANCE=.12f;
constexpr bool FLOOR_TRIAL_APPROVED=false;
extern bool loadedStartUsed; // Volatile; every boot requires fresh operator approval.
constexpr float GROUND_MAX_RAW=.08f, GROUND_MAX_FILTERED=.07f, GROUND_MAX_IMBALANCE=.020f;
constexpr uint32_t GROUND_DRIVE_MS=4000, GROUND_STOP_MS=1000, GROUND_QUIET_MS=250;
constexpr uint32_t GROUND_PROGRESS_MS=600, GROUND_LEASE_MS=120;
constexpr uint32_t GROUND_SUSTAIN_MS=150;
constexpr uint32_t GROUND_PULSE_MS=150, GROUND_PULSE_SAMPLE_MS=25, GROUND_PULSE_MAX_PWM=60;
constexpr uint32_t GROUND_MAX_VIN_DROP_MV=750; // Abort threshold for this first loaded test.
constexpr uint32_t LOADED_HOLD_LIMIT_MS=550, LOADED_PROGRESS_MS=150;
constexpr uint32_t LOADED_STOP_AT_MS=LOADED_HOLD_LIMIT_MS-2*I2C_TIMEOUT_MS;
constexpr uint32_t LOADED_START_CEILING=120, LOADED_HOLD_CEILING=100;
constexpr unsigned LOADED_CAPS_VERSION=6;
constexpr uint32_t CAL_VEL_MS=3000;
constexpr uint32_t RAM_PI_MS=5000;
constexpr float RAM_PI_RAW_OVERSPEED_LIMIT=.30f;
enum class RamPiRawAlert : uint8_t { NONE, WARN, LIMIT, INVALID };
constexpr RamPiRawAlert ramPiRawAlert(float magnitude) {
  return magnitude>=RAM_PI_RAW_OVERSPEED_LIMIT?RamPiRawAlert::LIMIT:
    magnitude>.20f?RamPiRawAlert::WARN:RamPiRawAlert::NONE;
}
constexpr int RAM_PI_CAP[2]={50,60};
constexpr float RAM_PI_FF_SLOPE[2]={35.0f/.091935f,39.0f/.105700f};
// Lifted-wheel SysId anchors at 0.08 m/s; estimates, not fitted coefficients.
constexpr float RAM_PI_FF_08_ESTIMATE[2]={33.0f,36.0f};
constexpr float ROS2_MAX_WHEEL_SPEED_MPS = 0.35f;
constexpr uint32_t ROS2_STALL_MS = 3000;
// Reversal must reach standstill quickly; kept separate so stall tuning never loosens it.
constexpr uint32_t ROS2_REVERSAL_STOP_MS = 1200;
// A fresh command must never trigger a wheel-stall fault before this age.
constexpr uint32_t ROS2_STALL_STARTUP_GUARD_MS = 2000;
constexpr uint32_t ROS2_OVERSPEED_CONFIRM_MS = 180;
// Production VEL wheel reference ramp. Boot default = legacy 0.20 m/s^2, same for both wheels.
// The host opts in at connect (RAM only, never NVS): CFG,RAMP,<m/s^2> and CFG,RAMP_PROP,1.
// RAMP_PROP scales each wheel's ramp by |target|/max(|L|,|R|) so both wheels reach their
// targets together: with equal ramps a 0.125/0.24 curve ran straight for the first 0.6 s
// (flight 2026-12-11 21:27: commanded |w| 0.8-1.0 executed ~0 while driving).
constexpr float ROS2_RAMP_DEFAULT_MPS2 = 0.20f;
constexpr float ROS2_RAMP_MIN_MPS2 = 0.10f;
constexpr float ROS2_RAMP_MAX_MPS2 = 0.40f;  // 0.60 lagged on the plant sim
constexpr uint32_t ROS2_BENCH_MAX_MS = 1000;
constexpr uint32_t ROS2_BENCH_MIN_MS = 200;
constexpr int ROS2_BENCH_MAX_PWM = 210; // Capability ceiling; each wheel still defaults to MAXPWM90.
constexpr float ROS2_BENCH_MAX_SPEED_MPS = 0.30f;
constexpr uint32_t ROS2_WRONG_DIR_MS = 400;
constexpr uint32_t ROS2_IMU_PERIOD_MS = 50;
constexpr uint32_t ROS2_MOT_PERIOD_MS = 100;
constexpr float G_MPS2 = 9.80665f;
constexpr float DEG_TO_RAD_F = PI_F / 180.0f;

// These PID/feed-forward values are uncalibrated; measure each wheel with BENCH first.
// Persistent values can be adjusted over UART while ESTOP is engaged.
struct ControlSettings {
  uint32_t version = 2;
  WheelConfig wheel[2];
  float filterMs = 100, slew = 600;
};
extern ControlSettings control;
extern WheelControl wheels[2];
extern WheelConfig pBeforeTrial;
extern bool pTrialOverride;
extern int pTrialSide;
enum class CalVelState : uint8_t { IDLE, READY, ACTIVE, DONE, ABORTED, FAULT };
enum class CalWheelStage : uint8_t { OFF, START, TRIM, FEEDBACK };
struct CalVelWheel {
  CalWheelStage stage=CalWheelStage::OFF;
  uint32_t leaseUntil=0, lastProgressMs=0;
  uint32_t firstDriveAge=0, lastSampleMs=0;
  int32_t ticks=0, delta=0;
  uint8_t forwardSamples=0;
  int pwm=0;
  float raw=0, filtered=0, integral=0;
  bool coast=false;
  bool enabled() const {return stage!=CalWheelStage::OFF;}
  const char *stageName() const {
    return stage==CalWheelStage::FEEDBACK?"FEEDBACK":stage==CalWheelStage::TRIM?"TRIM":enabled()?"START":"OFF";
  }
};
struct CalTraceEntry {
  const char *event;
  uint32_t at, ack;
  int32_t delta;
  float raw;
  int pwm, error;
  uint16_t timer;
  uint8_t side;
  CalWheelStage stage;
};
struct CalVelRun {
  CalVelState state=CalVelState::IDLE;
  CalVelWheel wheel[2];
  WheelConfig saved[2];
  uint32_t startedMs=0, sampleMs=0, seq=0, faultMs=0;
  char rootFault[60]="NONE";
  CalTraceEntry history[32]{};
  uint8_t traceCount=0;
  bool stopAck=false, production=false;
  bool active() const {return state==CalVelState::ACTIVE;}
  bool armed() const {return active() || state==CalVelState::READY;}
  void addTrace(const char *event, int side, uint32_t at, uint32_t ack, int pwm, uint16_t timer, int error) {
    if (traceCount>=sizeof(history)/sizeof(history[0])) return;
    const auto &w=wheel[side];
    history[traceCount++]={event,at,ack,w.delta,w.raw,pwm,error,timer,(uint8_t)side,w.stage};
  }
  void preserveFault(const char *why, uint32_t now) {
    if (!strcmp(rootFault,"NONE") && strcmp(why,"NONE")) {
      snprintf(rootFault,sizeof(rootFault),"%s",why);faultMs=now;
    }
  }
  const char *stateName() const {
    return active()?"ACTIVE":state==CalVelState::READY?"READY":state==CalVelState::DONE?"DONE":
      state==CalVelState::FAULT?"FAULT":state==CalVelState::ABORTED?"ABORTED":"IDLE";
  }
};
extern CalVelRun calVel;
extern float &pidKp, &pidKi, &pidKd;
extern float &pidMinPwm, &pidMaxPwm;
extern int pidLeftSign, pidRightSign; // Signs relative to transmitted ENC counts.
extern float pidMeasuredMps[2];
extern float pidRawMps[2], rosVin;
extern int32_t pidDelta[2];
extern int32_t pidRawCount[2], pidRawDelta[2], pidEncDelta[2];
extern float pidSourceMps[2];
extern uint32_t pidSampleMs;
extern int mkeLastPwm[2]; // Last signed driver command attempted, after motor mapping.
extern uint8_t mkeChannelError[2];
extern uint8_t mkeLastError;
extern bool prefsOK;
extern int pidOutput[2];
extern int32_t pidPrevCount[2];
extern uint32_t pidWrongSince[2];
extern bool pidPrimed, imuStreamEnabled, motStreamEnabled, smoothPiEnabled;
extern uint32_t rosLastImuMs, rosLastMotMs, rosImuSeq, rosMotSeq;
extern uint32_t rosLastVinCheckMs;
extern uint32_t rosMotionStartMs;
extern uint32_t pidOverspeedSince[2];
struct BenchState {
  bool longHold=false;
  bool sysid=false, sysidBreakaway=false, sysid3s=false;
  uint32_t holdDurationMs() const {return sysid3s?SYSID_HOLD_3S_MS:longHold?LONG_HOLD_MS:550u;}
  uint32_t longLimitMs() const {return sysid3s?SYSID_3S_LIMIT_MS:LONG_BENCH_LIMIT_MS;}
  bool pwmControl=false;
  bool firstTrim38=false;
  bool velTrial=false, waitingVel=false;
  int32_t otherStartCount=0;
  bool velTrialOtherMoved(int32_t left,int32_t right) const {
    if (!active || !velTrial) return false;
    const int32_t delta=(int32_t)((uint32_t)(side?left:right)-(uint32_t)otherStartCount);
    return delta < -5 || delta > 5;
  }
  char piFault[60]="NONE";
  uint32_t piFaultAt=0;
  void preservePiFault(const char *fault,uint32_t at) {
    if (!strcmp(piFault,"NONE") && strcmp(fault,"NONE")) {
      snprintf(piFault,sizeof(piFault),"%s",fault);piFaultAt=at;
    }
  }
  float piIntegralPwm=0;
  bool piCoasting=false;
  uint32_t controlLeaseUntil=0, controlSwitchMs=0, controlSwitches=0, controlProgressMs=0, sampleSwitches=0;
  uint32_t coverageFrom=0, coverageUntil=0, sampleFrom=0, sampleAt=0;
  uint32_t sampleCoverageFrom=0, sampleCoverageUntil=0;
  struct {
    uint32_t seq=0, bOk=0, aFailures=0, bFailures=0, maxGapMs=0, maxWriteMs=0;
    uint32_t minTimerMs=0, lastTimerMs=0, lastOkSendMs=0, lastOkMs=0, lastOkTimerMs=0, gapOverrunMs=0;
    bool stopCaptured=false;
    uint32_t stopSendMs[2]={}, stopReturnMs[2]={};
    int stopError[2]={-1,-1};
  } hold39;
  bool active = false;
  bool pOnly = false;  // Also selects the bounded LEFT PI feedback path.
  uint32_t feedbackProgressMs = 0;
  int64_t feedbackTicks = 0;
  bool startHold = false, holding = false, sampleHold = false;
  bool qualifiedStart = false;  // Three consecutive forward samples and at least 24 net ticks.
  bool rightPOnlyStart60 = false;   // START max60, FEEDBACK max45; RAM-only.
  bool rightAdaptiveStart = false;  // Separate opt-in experiment, unchanged baseline p-right010.
  bool startTrimmed = false;        // One-shot torque reduction during START.
  uint8_t startPositiveSamples = 0;  // Consecutive 50ms encoder samples.
  int holdPwm = 45;
  uint32_t holdStartMs = 0;
  int samplePwm = 0;
  bool directB = false, closedLoop = false, cw = false, stopConfirmed = false;
  uint8_t i2cError = 0;
  uint32_t lastUsbMs = 0;
  int side = -1;
  int pwm = 0;
  uint32_t requestedMs = 0, startedMs = 0, lastDriveMs = 0;
  uint32_t lastSampleMs = 0, elapsedMs = 0;
  int32_t startCount = 0, prevCount = 0, ticks = 0;
  float lastMps = 0, maxMps = 0, vin = 0;
  float rawMps = 0, benchFilteredMps = 0;
  uint32_t benchDtMs = 0;
  int32_t benchDelta = 0;
  float targetMps = USB_PID_TARGET_MPS;
  int32_t lastDelta = 0;
  int32_t rawStartCount = 0, rawL = 0, rawR = 0, rawTotal = 0, sourceDelta = 0, encoderDelta = 0;
  float sourceMps = 0, encoderMps = 0, referenceMps = 0;
  int encoderSign = 1, pidSign = 1, motorSign = 1, sentPwm[2] = {0, 0};
  uint8_t sentError[2] = {0, 0};
  uint32_t sampleMs = 0;
  bool coasting = false;
  const char *state = "IDLE";
};
extern BenchState bench;
extern uint32_t lastPiMotorRequestMs;
extern char rosPendingReply[256];
extern bool rosReplyQueued;
extern char rosFault[60];
constexpr uint8_t START_TRACE_CAPACITY = 32;
struct StartTraceEntry {
  uint32_t ordinal=0, sentMs=0, sampledMs=0, ageMs=0, duration=0;
  uint32_t i2cDoneMs=0, sampleDtMs=0;
  int32_t count=0, delta=0;
  float rawMps=0, filteredMps=0;
  int16_t pwm=0, error=-1;
  uint8_t mode=0;
  char channel='-';
  const char *event="BEGIN";
  char fault[60]={0};
};
struct StartTrace {
  StartTraceEntry rows[START_TRACE_CAPACITY];
  uint32_t seq=0, startedMs=0, total=0;
  int32_t previousCount=0;
  uint8_t head=0, count=0;
  bool active=false, capturing=false, frozen=false, pOnly=false, left=false, velTrial=false;
  const char *kind() const {
    if (velTrial) return left ? "LEFT_VEL_TRIAL" : "RIGHT_VEL_TRIAL";
    return left ? "BENCH_LEFT" : pOnly ? "P_ONLY" : "BENCH";
  }
};
extern StartTrace startTrace;
constexpr uint32_t VEL_TRACE_CAPACITY = 128;
struct VelTraceWheel {
  float target=0, raw=0, filtered=0, requested=0, integral=0;
  float ff=0, p=0;
  uint16_t lowerDeciPwm=0, upperDeciPwm=0;
  int32_t ticks=0;
  uint32_t progressAgeMs=0;
  int16_t applied=0, i2c=-1; // Applied is the mapped, ACKed command only. -1 means not attempted.
  int16_t priorPwm=0;
  RamPiRawAlert rawAlert=RamPiRawAlert::NONE;
  WheelDecision decision=WheelDecision::UNSAMPLED;
  bool coast=false, tracking=false, restarting=false;
};
struct VelTraceRow {
  uint32_t at=0;
  VelTraceWheel wheel[2];
};
extern VelTraceRow velTrace[VEL_TRACE_CAPACITY];
extern uint32_t velTraceRun, velTraceTotal;
struct RamPiTrial {
  float target=0;
  uint32_t run=0, stopMs=0;
  bool enabled=false, done=false, stopAck=false;
  char fault[60]="NONE";
};
extern RamPiTrial ramPi;

enum class GroundPhase : uint8_t { IDLE, READY, ACTIVE, VERIFY_STOP, DONE, ABORTED, FAULT, BREAKAWAY, HOLD };
enum GroundPwmFlag : uint8_t { GROUND_HELD=1, GROUND_AT_CAP=2, GROUND_SUSTAIN=4, GROUND_STALLED=8 };
struct GroundSample {
  uint32_t at=0;
  int32_t ticks[2]{};
  float raw[2]{}, filtered[2]{};
  int16_t applied[2]{}, i2c[2]={-1,-1};
  uint32_t vinAt=0, vinMv=0;
  int16_t vinI2c=-1;
  uint16_t driveMs[2]{};
  int16_t piDeciPwm[2]={INT16_MIN,INT16_MIN};
  uint16_t noProgressMs[2]{};
  uint8_t requested[2]{}, pwmFlags[2]{};
  GroundPhase phase=GroundPhase::IDLE;
  bool estop=true, handoff=false, trimmed=false, loadedCovered=false;
};
constexpr uint32_t GROUND_TRACE_CAPACITY=108;
extern GroundSample groundTrace[GROUND_TRACE_CAPACITY];
struct GroundStopSnapshot {
  uint32_t at=0;
  int32_t ticks[2]{};
};
struct GroundStopWrite {
  GroundStopSnapshot before, after;
  uint8_t error=0;
};
struct GroundTest {
  GroundPhase phase=GroundPhase::IDLE;
  uint32_t run=0, heartbeatSeq=0, started=0, sample=0, quietSince=0, stopMs=0, count=0;
  uint32_t activity[2]{}, progress[2]{}, leaseStart[2]{}, leaseMs[2]{}, skewSince=0;
  int32_t origin[2]{}, last[2]{}, progressTicks[2]{};
  uint32_t pulsePwm=0, pulseVinMv=0;
  uint32_t handoffAt=0;
  uint32_t holdPwm=0, loadedAckAt=0;
  uint32_t vinAt=0, vinMv=0;
  int16_t vinI2c=-1, stopI2c[2]={-1,-1};
  int8_t loadedSide=-1;
  GroundStopWrite stopWrites[2];
  bool stopTraceCaptured=false;
  bool sustainUsed[2]{};
  uint8_t pulseSamples[2]{};
  bool stopSent=false, stopAck=false, encoderStopConfirmed=false, postStopOverspeed=false;
  bool skew=false, trimmed=false;
  char fault[60]="NONE";
  bool breaking() const { return phase==GroundPhase::BREAKAWAY; }
  bool loaded() const { return loadedSide>=0; }
  bool holding() const { return phase==GroundPhase::HOLD; }
  bool active() const { return phase==GroundPhase::ACTIVE || breaking() || holding(); }
  bool owns() const { return active() || phase==GroundPhase::READY || phase==GroundPhase::VERIFY_STOP; }
  static const char *name(GroundPhase value) {
    const char *names[]={"IDLE","READY","ACTIVE","VERIFY_STOP","DONE","ABORTED","FAULT","BREAKAWAY","HOLD"};
    return names[(uint8_t)value];
  }
  const char *state() const {return name(phase);}
};
extern GroundTest ground;

constexpr uint32_t FLOOR_PROBE_SAMPLE_MS=25, FLOOR_PROBE_LEASE_MS=120, FLOOR_PROBE_D2_MS=1500;
constexpr uint32_t FLOOR_PROBE_PROGRESS_MS=250, FLOOR_PROBE_TRACE_CAPACITY=136;
constexpr uint32_t FLOOR_PROBE_QUIET_MS=250, FLOOR_PROBE_STOP_MS=1000;
constexpr float FLOOR_PROBE_GOAL=.04f, FLOOR_PROBE_LIMIT=.06f, FLOOR_PROBE_SKEW=.01f;
constexpr float FLOOR_PROBE_RAW=.08f, FLOOR_PROBE_FILTERED=.07f;
constexpr float FLOOR_PROBE_TARGET=.05f, FLOOR_PROBE_DEADBAND=.005f;
constexpr uint32_t FLOOR_PROBE_PEER_STOP_MS=100, FLOOR_PROBE_RECOVERY_WAIT_MS=75;
enum class FloorProbePhase : uint8_t { IDLE, READY, ACTIVE, PULSE_COAST, VERIFY_STOP, DONE, FAULT };
enum class FloorPwmReason : uint8_t { UNCHANGED, START, REFRESH, RAW_LEAD, ABOVE_TARGET, BELOW_TARGET, STOP, RECOVERY, PEER_STOP, TREND_TRIM };
struct FloorProbeRow {
  uint32_t at=0;
  int32_t ticks[2]{};
  float raw[2]{}, filtered[2]{};
  float estimate[2]{};
  int16_t requested[2]{}, acknowledged[2]{}, i2c[2]={-1,-1};
  uint16_t lease[2]{}, noProgressMs[2]{};
  uint8_t writes=0;
  uint8_t estimateMs=0;
  FloorPwmReason reason[2]{};
  FloorProbePhase phase=FloorProbePhase::IDLE;
};
extern FloorProbeRow floorProbeTrace[FLOOR_PROBE_TRACE_CAPACITY];
struct FloorProbe {
  FloorProbePhase phase=FloorProbePhase::IDLE;
  uint32_t run=0, heartbeat=0, heartbeatSeq=0, started=0, sample=0, quiet=0, count=0, stopped=0, vinAt=0;
  uint32_t activity[2]{}, progress[2]{}, leaseStart[2]{}, leaseAck[2]{}, leaseMs[2]{}, adjusted[2]{}, stopCommandMs=0;
  uint32_t lastForward[2]{}, recoveryAt=0, pulseCoastAt=0;
  int32_t origin[2]{}, last[2]{}, progressTicks[2]{}, peerAtProgress[2]{}, recoveryOrigin[2]{};
  uint8_t consecutive[2]{}, stage=0, pwm=0, version=0;
  uint8_t sustain[2]{}, recoveryMask=0;
  uint16_t shortPulseMs=0;
  bool leadTrimUsed[2]{}, pulseDone[2]{}, shortQualified[2]{}, recoveryUsed=false, recoveryPending=false;
  bool stopRecorded=false, stopSent=false, stopAck=false, encoderQuiet=false;
  float baselineVin=0;
  char fault[60]="NONE";
  bool owns() const { return phase==FloorProbePhase::READY || phase==FloorProbePhase::ACTIVE || phase==FloorProbePhase::PULSE_COAST || phase==FloorProbePhase::VERIFY_STOP; }
  uint32_t deadline() const { return (stage==1 || stage==3)?FLOOR_PROBE_LEASE_MS:FLOOR_PROBE_D2_MS; }
  bool adaptive() const { return version==2 && stage==2; }
  bool shortPulse() const { return version==2 && stage==3; }
  static const char *name(FloorProbePhase p) {
    const char *names[]={"IDLE","READY","ACTIVE","PULSE_COAST","VERIFY_STOP","DONE","FAULT"};
    return names[(uint8_t)p];
  }
};
extern FloorProbe floorProbe;

enum class CommandPort : uint8_t { PiUart, UsbConsole };
extern CommandPort commandPort;
struct FaultAckState {
  bool active = false;
  uint32_t seq = 0, startedMs = 0, activityL = 0, activityR = 0;
  int32_t left = 0, right = 0;
  char fault[40] = "PROFILE_NOT_STARTED";
  static bool ackable(const char *name) {
    return name && (!strcmp(name, "PROFILE_NOT_STARTED") || !strcmp(name, "CMD_TIMEOUT_500MS") ||
                    !strcmp(name, "LEFT_WHEEL_STALL") || !strcmp(name, "RIGHT_WHEEL_STALL") ||
                    !strcmp(name, "LEFT_OVERSPEED") || !strcmp(name, "RIGHT_OVERSPEED") ||
                    !strcmp(name, "GROUND_LEFT_NO_PROGRESS") || !strcmp(name, "GROUND_RIGHT_NO_PROGRESS") ||
                    !strcmp(name, "GROUND_BREAKAWAY_NO_PROGRESS"));
  }
};
extern FaultAckState faultAck;
constexpr uint32_t FAULT_ACK_QUIET_MS = 250, FAULT_ACK_MAX_MS = 500;
struct ReplyBacklog { char lines[8][256] = {}; uint8_t head=0, count=0; };
extern ReplyBacklog piBacklog, usbBacklog;
extern uint32_t replyDrops, replyTimeouts, lastRejectSeq;
extern uint32_t piReplySince, usbReplySince;
extern bool piReplyTimedOut, usbReplyTimedOut;
extern char lastRejectCode[40];
extern const char *rejectCode;
extern bool stopSent;
extern uint8_t stopError;
extern bool usbBenchOwner;
extern char usbLine[96];
extern size_t usbLineUsed;
extern bool usbDiscardLine;
extern char usbPendingReply[256];
extern bool usbReplyQueued;
extern size_t usbReplySent, usbReplyLength;

extern bool rosEStop, rosMotionActive;
extern uint32_t rosLastVelocityMs, rosLastMotorMs, rosLastEncoderMs;
extern uint32_t rosBootId, rosEncoderSeq;
extern float rosLeftMps, rosRightMps;
extern float rosRampMps2;
extern bool rosRampProportional;
extern float rosBreakawayHoldPwm;  // CFG,BREAKAWAY: RAM only, 0 = off (boot default)
extern char rosLine[96];
extern size_t rosLineUsed;
extern bool rosDiscardLine;
extern uint32_t rosLineStartedMs, rosLineLastByteMs;
extern char rosPacket[256];
extern size_t rosPacketLength, rosPacketSent;

extern WebServer web;
extern MKE_I2C_MotorDriver motor;
extern Preferences prefs;
extern bool mkeOK, imuOK, armed;
extern uint32_t armSince, lastHeartbeat, lastCtrl, lastOdom;
extern uint32_t lastWifiRetry, lastImuOK;
extern String lastEvent;
extern int motorASign, motorBSign, encLSign, encRSign, yawSign;
extern float wheelDiameterM, wheelTrackM;
extern float xM, yM, yawRad, unwrappedYaw, biasZ;
extern float accelX, accelY, accelZ, gyroZ, tempC;
extern uint32_t imuErrors;

enum class Mode : uint8_t { IDLE, PULSE, DRIVE, TURN };
struct Motion {
  Mode mode = Mode::IDLE;
  String name;
  int a = 0, b = 0;
  int32_t startL = 0, startR = 0, lastL = 0, lastR = 0;
  float goal = 0, startYaw = 0, startUnwrapped = 0;
  uint32_t started = 0, duration = 0, lastLMoved = 0, lastRMoved = 0;
};
extern Motion motion;
