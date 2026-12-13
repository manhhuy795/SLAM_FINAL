#include "firmware_state.h"

#include <MKE_I2C_MotorDriver.h>
#include <Preferences.h>
#include <WebServer.h>

bool loadedStartUsed=false; // Volatile; every boot requires fresh operator approval.
ControlSettings control;
WheelControl wheels[2];
WheelConfig pBeforeTrial;
bool pTrialOverride = false;
int pTrialSide = -1;
CalVelRun calVel;
float &pidKp = control.wheel[0].kp, &pidKi = control.wheel[0].ki, &pidKd = control.wheel[0].kd;
float &pidMinPwm = control.wheel[0].minimum, &pidMaxPwm = control.wheel[0].maximum;
int pidLeftSign = 1, pidRightSign = -1; // Signs relative to transmitted ENC counts.
float pidMeasuredMps[2] = {0.0f, 0.0f};
float pidRawMps[2] = {0, 0}, rosVin = 0;
int32_t pidDelta[2] = {0, 0};
int32_t pidRawCount[2] = {0, 0}, pidRawDelta[2] = {0, 0}, pidEncDelta[2] = {0, 0};
float pidSourceMps[2] = {0, 0};
uint32_t pidSampleMs = 0;
int mkeLastPwm[2] = {0, 0}; // Last signed driver command attempted, after motor mapping.
uint8_t mkeChannelError[2] = {0, 0};
uint8_t mkeLastError = 0;
bool prefsOK = false;
int pidOutput[2] = {0, 0};
int32_t pidPrevCount[2] = {0, 0};
uint32_t pidWrongSince[2] = {0, 0};
bool pidPrimed = false, imuStreamEnabled = false, motStreamEnabled = false, smoothPiEnabled = false;
uint32_t rosLastImuMs = 0, rosLastMotMs = 0, rosImuSeq = 0, rosMotSeq = 0;
uint32_t rosLastVinCheckMs = 0;
uint32_t rosMotionStartMs = 0;
uint32_t pidOverspeedSince[2] = {0, 0};
BenchState bench;
uint32_t lastPiMotorRequestMs = 0;
char rosPendingReply[256] = {0};
bool rosReplyQueued = false;
char rosFault[60] = "STARTUP_ESTOP";
StartTrace startTrace;
VelTraceRow velTrace[VEL_TRACE_CAPACITY];
uint32_t velTraceRun=0, velTraceTotal=0;
RamPiTrial ramPi;
GroundSample groundTrace[GROUND_TRACE_CAPACITY];
GroundTest ground;
FloorProbeRow floorProbeTrace[FLOOR_PROBE_TRACE_CAPACITY];
FloorProbe floorProbe;
CommandPort commandPort = CommandPort::PiUart;
FaultAckState faultAck;
ReplyBacklog piBacklog, usbBacklog;
uint32_t replyDrops=0, replyTimeouts=0, lastRejectSeq=0;
uint32_t piReplySince=0, usbReplySince=0;
bool piReplyTimedOut=false, usbReplyTimedOut=false;
char lastRejectCode[40]="NONE";
const char *rejectCode="FORMAT";
bool stopSent=false;
uint8_t stopError=0;
bool usbBenchOwner = false;
char usbLine[96];
size_t usbLineUsed = 0;
bool usbDiscardLine = false;
char usbPendingReply[256] = {0};
bool usbReplyQueued = false;
size_t usbReplySent = 0, usbReplyLength = 0;
bool rosEStop = true, rosMotionActive = false;
uint32_t rosLastVelocityMs = 0, rosLastMotorMs = 0, rosLastEncoderMs = 0;
uint32_t rosBootId = 0, rosEncoderSeq = 0;
float rosLeftMps = 0, rosRightMps = 0;
float rosRampMps2 = ROS2_RAMP_DEFAULT_MPS2;
bool rosRampProportional = false;
float rosBreakawayHoldPwm = 0;
char rosLine[96];
size_t rosLineUsed = 0;
bool rosDiscardLine = false;
uint32_t rosLineStartedMs = 0, rosLineLastByteMs = 0;
char rosPacket[256];
size_t rosPacketLength = 0, rosPacketSent = 0;
WebServer web(80);
MKE_I2C_MotorDriver motor;
Preferences prefs;
bool mkeOK = false, imuOK = false, armed = false;
uint32_t armSince = 0, lastHeartbeat = 0, lastCtrl = 0, lastOdom = 0;
uint32_t lastWifiRetry = 0, lastImuOK = 0;
String lastEvent = "Ready; motors DISARMED";
int motorASign = 1, motorBSign = -1, encLSign = 1, encRSign = 1, yawSign = 1;
float wheelDiameterM = 0.065f, wheelTrackM = 0.25f;
float xM = 0, yM = 0, yawRad = 0, unwrappedYaw = 0, biasZ = 0;
float accelX = 0, accelY = 0, accelZ = 0, gyroZ = 0, tempC = 0;
uint32_t imuErrors = 0;
Motion motion;
