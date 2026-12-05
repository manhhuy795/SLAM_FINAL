#include "firmware_state.h"
#include "encoder.h"
#include "imu.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "uart.h"
#include "configuration.h"
#include "diagnostics.h"
#include "floor_probe.h"
#include "ota_service.h"

#include <Preferences.h>
#include <errno.h>
#include <stdlib.h>
#include <MKE_I2C_MotorDriver.h>
#include <driver/gpio.h>

bool parseRosUint32(const char *text, uint32_t &value) {
  if (!text || !*text) return false;
  for (const char *p = text; *p; ++p) if (*p < '0' || *p > '9') return false;
  errno = 0;
  char *end = nullptr;
  const unsigned long long v = strtoull(text, &end, 10);
  if (errno || end == text || *end || v > UINT32_MAX) return false;
  value = static_cast<uint32_t>(v);
  return true;
}

bool parseRosFloat(const char *text, float &value) {
  if (!text || !*text) return false;
  char *end = nullptr;
  errno = 0;
  const float v = strtof(text, &end);
  if (errno || end == text || *end || !isfinite(v)) return false;
  value = v;
  return true;
}

void promoteReply(ReplyBacklog &q, char *pending, bool &queued) {
  if (!q.count) { queued=false; return; }
  snprintf(pending,256,"%s",q.lines[q.head]);
  q.head=(q.head+1)%8; --q.count; queued=true;
}
void queueRosReply(const char *line) {
  ReplyBacklog &q=commandPort==CommandPort::UsbConsole?usbBacklog:piBacklog;
  const bool busy=commandPort==CommandPort::UsbConsole?usbReplyQueued:rosReplyQueued;
  if (busy) {
    if (q.count==8) {
      ++replyDrops; snprintf(lastRejectCode,sizeof(lastRejectCode),"TX_QUEUE_FULL");
      if (rosMotionActive || bench.active) rosFaultStop("TX_QUEUE_FULL");
    } else {
      snprintf(q.lines[(q.head+q.count)%8],256,"%s",line); ++q.count;
    }
    return;
  }
  if (commandPort==CommandPort::UsbConsole) { usbReplySince=millis(); usbReplyTimedOut=false; }
  else { piReplySince=millis(); piReplyTimedOut=false; }
  // Route solicited replies back to the port that sent the command.
  // Serial1 remains ENC-only by default plus replies to Pi GET/CFG commands.
  if (commandPort == CommandPort::UsbConsole) {
    if (usbReplyQueued) return;
    snprintf(usbPendingReply, sizeof(usbPendingReply), "%s", line);
    usbReplyLength = strlen(usbPendingReply);
    usbReplySent = 0;
    usbReplyQueued = usbReplyLength > 0;
  } else {
    if (rosReplyQueued) return;
    snprintf(rosPendingReply, sizeof(rosPendingReply), "%s", line);
    rosReplyQueued = true;
  }
}

void queueUsbResult(uint32_t seq, const char *result) {
  char reply[128];
  snprintf(reply, sizeof(reply), "USB,%lu,%s\n", (unsigned long)seq, result);
  queueRosReply(reply);
}

void rejectUsbTest(uint32_t seq, const char *type, const char *reason, const char *detail) {
  char result[112];
  snprintf(result, sizeof(result), "%s_REJECTED,%s,%s", type, reason, detail);
  queueUsbResult(seq, result);
}

void checkReplyTimeout(CommandPort port) {
  const bool usb=port==CommandPort::UsbConsole;
  bool &reported=usb?usbReplyTimedOut:piReplyTimedOut;
  if ((usb?usbReplyQueued:rosReplyQueued) && !reported &&
      millis()-(usb?usbReplySince:piReplySince)>=500) {
    reported=true; ++replyTimeouts;
    snprintf(lastRejectCode,sizeof(lastRejectCode),"TX_TIMEOUT");
    if (rosMotionActive || bench.active) rosFaultStop("TX_TIMEOUT");
  }
}

void serviceUsbTx() {
  checkReplyTimeout(CommandPort::UsbConsole);
  if (!usbReplyQueued) return;
  // Chunked non-blocking TX: Serial.availableForWrite() can be just 64 bytes.
  // A PID/STAT/BENCH reply may be longer than the USB TX FIFO.
  const int available = Serial.availableForWrite();
  if (available <= 0) return;
  const size_t remaining = usbReplyLength - usbReplySent;
  const size_t n = remaining < (size_t)available ? remaining : (size_t)available;
  usbReplySent += Serial.write((const uint8_t *)(usbPendingReply + usbReplySent), n);
  if (usbReplySent >= usbReplyLength) {
    promoteReply(usbBacklog,usbPendingReply,usbReplyQueued);
    usbReplySent=0; usbReplyLength=usbReplyQueued?strlen(usbPendingReply):0;
  }
}

// Configuration may be changed ONLY with the physical motor output latched OFF.
// Run a direct pyserial session on Pi with amr_hardware stopped.
// CFG,seq,key,value\n and GET,seq\n; replies are opt-in, never unsolicited.
bool executeRosLine(char *line, CommandPort source) {
  commandPort = source;
  if (!line || !*line || line[0] == ',' || line[strlen(line)-1] == ',' ||
      strstr(line, ",,") != nullptr) return false;
  char *save = nullptr;
  const char *type = strtok_r(line, ",", &save);
  const char *seqText = strtok_r(nullptr, ",", &save);
  uint32_t seq = 0;
  if (!type || !parseRosUint32(seqText, seq)) return false;
  const bool fromUsb = source == CommandPort::UsbConsole;
  if (!strcmp(type,"OTA")) {
    const char *action=strtok_r(nullptr,",",&save);
    if (!seq || !action || strtok_r(nullptr,",",&save)) return false;
    if (!strcmp(action,"ENTER")) {
      if (const char *reason=enterOtaMaintenance()) { rejectCode=reason; return false; }
    } else if (strcmp(action,"STATUS")) return false;
    char reply[80];
    snprintf(reply,sizeof(reply),"OTA,%lu,%s\n",(unsigned long)seq,otaStatus());
    queueRosReply(reply);
    return true;
  }
  if (otaLocked() && strcmp(type,"GET") && strcmp(type,"STOP") &&
      (strcmp(type,"ESTOP") || strcmp(save,"1"))) {
    rejectCode="OTA_LOCKED";
    return false;
  }
  const int floorVersion=!strcmp(type,"FLOOR_PROBE_V1")?1:!strcmp(type,"FLOOR_PROBE_V2")?2:0;
  if (floorVersion) {
    rejectCode="FLOOR_ARGUMENT";
    const char *action=strtok_r(nullptr,",",&save);
    if (fromUsb || !seq || !action) return false;
    if (!strcmp(action,"HB")) {
      uint32_t run=0;
      if (!parseRosUint32(strtok_r(nullptr,",",&save),run) || strtok_r(nullptr,",",&save)) return false;
      rejectCode="FLOOR_HEARTBEAT_SCOPE";
      if (!floorProbe.owns() || floorProbe.version!=floorVersion || run!=floorProbe.run ||
          (int32_t)(seq-floorProbe.heartbeatSeq)<=0) return false;
      if (floorProbe.phase==FloorProbePhase::VERIFY_STOP) return true;
      const uint32_t now=millis();
      if (now-floorProbe.heartbeat>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("FLOOR_HEARTBEAT_TIMEOUT");return true;}
      floorProbe.heartbeat=now;floorProbe.heartbeatSeq=seq;
      return true;
    }
    if (strcmp(action,"START")) return false;
    const char *stageText=strtok_r(nullptr,",",&save);
    const int stage=!stageText?0:!strcmp(stageText,"D1")?1:!strcmp(stageText,"D2")?2:
                    (floorVersion==2 && !strcmp(stageText,"D1_SHORT"))?3:0;
    uint32_t boot=0,pwm=0;
    if (!stage || !parseRosUint32(strtok_r(nullptr,",",&save),boot) ||
        !parseRosUint32(strtok_r(nullptr,",",&save),pwm) || !pwm || pwm>70 ||
        (stage==1 && (floorVersion==2 ? pwm<60 : pwm!=70)) ||
        (stage==3 && pwm<60)) return false;
    const char *conditions=strtok_r(nullptr,",",&save);
    rejectCode="FLOOR_APPROVAL";
    if (boot!=rosBootId || !conditions || strcmp(conditions,"FLOOR_CLEAR_CUTOFF_EXCLUSIVE")) return false;
    uint32_t sustain[2]{};
    uint32_t shortPulseMs=0;
    if (floorVersion==2 && stage==2) {
      if (pwm>65) return false;
      rejectCode="FLOOR_SUSTAIN_APPROVAL";
      for (auto &value : sustain)
        if (!parseRosUint32(strtok_r(nullptr,",",&save),value) || !value || value>pwm) return false;
    } else if (floorVersion==2 && stage==3) {
      rejectCode="FLOOR_PULSE_APPROVAL";
      if (!parseRosUint32(strtok_r(nullptr,",",&save),shortPulseMs) ||
          shortPulseMs<30 || shortPulseMs>50) return false;
    }
    if (strtok_r(nullptr,",",&save)) return false;
    rejectCode="FLOOR_STAGE";
    if (((stage==1 || stage==3) && floorProbe.stage) ||
        (stage==2 && (floorProbe.stage!=1 || floorProbe.version!=floorVersion ||
                      floorProbe.phase!=FloorProbePhase::DONE)))
      return false;
    rejectCode="FLOOR_STATE";
    if (!ROS2_SERIAL_MODE || !ROS2_ENABLE_BENCH_MOTION || !rosEStop || rosMotionActive || armed ||
        motion.mode!=Mode::IDLE || usbBenchOwner || bench.active || calVel.armed() || ramPi.enabled || ground.owns() ||
        faultAck.active || encCapture.active || pTrialOverride || !mkeOK || mkeLastPwm[0] || mkeLastPwm[1] ||
        (lastPiMotorRequestMs && millis()-lastPiMotorRequestMs<ROS2_CMD_TIMEOUT_MS) ||
        (strcmp(rosFault,"STARTUP_ESTOP") && strcmp(rosFault,"NONE"))) return false;
    rejectCode="FLOOR_CONFIG";
    if (!validControl(control) || wheelDiameterM!=.065f || wheelTrackM!=.25f || motorASign!=1 || motorBSign!=-1 ||
        pidLeftSign!=1 || pidRightSign!=-1 || abs(encLSign)!=1 || abs(encRSign)!=1 ||
        control.wheel[0].maximum<pwm || control.wheel[1].maximum<pwm) return false;
    floorProbe=FloorProbe{};
    floorProbe.version=floorVersion;floorProbe.stage=stage;floorProbe.pwm=pwm;floorProbe.run=floorProbe.heartbeatSeq=seq;
    floorProbe.sustain[0]=sustain[0];floorProbe.sustain[1]=sustain[1];floorProbe.shortPulseMs=shortPulseMs;
    const uint32_t preflightStopAt=millis();
    stopMotors();
    if (!stopSent || stopError) {
      floorProbe.stopCommandMs=preflightStopAt;floorProbe.stopped=millis();
      floorProbe.stopSent=stopSent;floorProbe.phase=FloorProbePhase::FAULT;
      strcpy(floorProbe.fault,"FLOOR_STOP_I2C");strcpy(rosFault,floorProbe.fault);
      return true;
    }
    counts(floorProbe.last[0],floorProbe.last[1]);
    encoderActivity(floorProbe.activity[0],floorProbe.activity[1]);
    floorProbe.origin[0]=floorProbe.last[0];floorProbe.origin[1]=floorProbe.last[1];
    floorProbe.heartbeat=floorProbe.quiet=floorProbe.sample=millis();
    floorProbe.phase=FloorProbePhase::READY;
    strcpy(rosFault,"NONE");
    return true;
  }
  if (floorProbe.owns() && strcmp(type,"GET") && strcmp(type,"STOP") &&
      (strcmp(type,"ESTOP") || !save || strcmp(save,"1"))) {
    rejectCode="FLOOR_OWNER";
    return false;
  }
  if (!strcmp(type,"ENC_CAPTURE")) {
    rejectCode="ENC_CAPTURE_ARGUMENT";
    const char *action=strtok_r(nullptr,",",&save), *side=strtok_r(nullptr,",",&save);
    const bool countEdges=action && !strcmp(action,"COUNT");
    uint32_t duration=0;
    if (!seq || !action || (!countEdges && strcmp(action,"START")) || !side ||
        (strcmp(side,"L") && strcmp(side,"R")) ||
        !parseRosUint32(strtok_r(nullptr,",",&save),duration) || duration<100 || duration>3000) return false;
    EncoderEdgeMode mode=EncoderEdgeMode::OFF;
    if (countEdges) {
      const char *edge=strtok_r(nullptr,",",&save);
      if (side[0]!='R' || !edge) return false;
      if (!strcmp(edge,"BOTH")) mode=EncoderEdgeMode::BOTH;
      else if (!strcmp(edge,"RISE")) mode=EncoderEdgeMode::RISE;
      else if (!strcmp(edge,"FALL")) mode=EncoderEdgeMode::FALL;
      else return false;
    }
    if (strtok_r(nullptr,",",&save)) return false;
    rejectCode=encCapture.active?"ENC_CAPTURE_BUSY":"ENC_CAPTURE_REQUIRES_STOP";
    if (encCapture.active || !encoderCaptureStopped()) return false;
    const bool right=side[0]=='R';
    uint32_t hz=0;
    const int error=countEdges?startEncoderEdgeCounters(mode):startEncoderCaptureHardware(right,hz);
    if (error) {rejectCode="ENC_CAPTURE_HW";return false;}
    encCapture.edgeMode=mode;
    encCapture.run=seq;encCapture.right=right;encCapture.durationMs=duration;encCapture.clockHz=hz;
    encCapture.count=encCapture.dropped=encCapture.elapsedUs=0;encCapture.driverError=0;
    encCapture.state="ACTIVE";
    encoderCaptureSnapshot(0);
    portENTER_CRITICAL(&encCaptureMux);
    encCapture.startedUs=micros();encCapture.active=true;
    portEXIT_CRITICAL(&encCaptureMux);
    char reply[64];snprintf(reply,sizeof(reply),"ENC_CAPTURE,%lu,ACK\n",(unsigned long)seq);
    queueRosReply(reply);
    return true;
  }
  if (encCapture.active && strcmp(type,"GET") && strcmp(type,"STOP") &&
      (strcmp(type,"ESTOP") || !save || strcmp(save,"1"))) {
    rejectCode="ENC_CAPTURE_BUSY";return false;
  }
  const auto renewHeartbeat = [](uint32_t &last, const char *fault) {
    const uint32_t now=millis();
    if (now-last>=ROS2_CMD_TIMEOUT_MS) {
      rosFaultStop(fault);
      return false;
    }
    last=now;
    return true;
  };
  if (!strcmp(type,"GROUND_TEST")) {
    rejectCode="GROUND_ARGUMENT";
    const char *action=strtok_r(nullptr,",",&save);
    if (fromUsb || !action || !seq) return false;
    if (!strcmp(action,"HB")) {
      uint32_t run=0;
      if (!parseRosUint32(strtok_r(nullptr,",",&save),run) || strtok_r(nullptr,",",&save)) return false;
      if (!ground.owns() || run!=ground.run) {rejectCode="GROUND_RUN_ID";return false;}
      if (ground.phase==GroundPhase::VERIFY_STOP) return true;
      if ((int32_t)(seq-ground.heartbeatSeq)<=0) {rejectCode="GROUND_HEARTBEAT_SEQUENCE";return false;}
      if (renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS")) ground.heartbeatSeq=seq;
      return true;
    }
    const char *area=strtok_r(nullptr,",",&save), *floor=strtok_r(nullptr,",",&save);
    const char *cutoff=strtok_r(nullptr,",",&save);
    const bool fixture=floor && !strcmp(floor,"FIXTURE");
    if (strcmp(action,"START") || !area || strcmp(area,"CLEAR") || !floor || (!fixture && strcmp(floor,"FLOOR")) ||
        !cutoff || strcmp(cutoff,"CUTOFF")) return false;
    uint32_t pulsePwm=0, holdPwm=0;
    int loadedSide=-1;
    const char *mode=strtok_r(nullptr,",",&save);
    if (!fixture && mode && !strcmp(mode,"TARGET")) {
      uint32_t target=0;
      if (!parseRosUint32(strtok_r(nullptr,",",&save),target)) return false;
      if (target==100 || target==150) {rejectCode="GROUND_TARGET_LOCKED";return false;}
      if (target!=GROUND_TARGET_MMPS) return false;
      mode=strtok_r(nullptr,",",&save);
    }
    if (mode) {
      if (fixture) {
        const char *side=strtok_r(nullptr,",",&save);
        if (strcmp(mode,"LOADED") || !side || (strcmp(side,"L") && strcmp(side,"R")) ||
            !parseRosUint32(strtok_r(nullptr,",",&save),pulsePwm) ||
            !parseRosUint32(strtok_r(nullptr,",",&save),holdPwm)) return false;
        loadedSide=!strcmp(side,"R");
        if (!pulsePwm || pulsePwm>LOADED_START_CEILING || holdPwm>pulsePwm ||
            holdPwm>LOADED_HOLD_CEILING) return false;
      } else if (strcmp(mode,"BREAKAWAY") || !parseRosUint32(strtok_r(nullptr,",",&save),pulsePwm) ||
                 !pulsePwm || pulsePwm>GROUND_PULSE_MAX_PWM) return false;
      const char *confirmation=strtok_r(nullptr,",",&save);
      if (fixture) {
        rejectCode="BLOCKED_SAFETY";
        uint32_t approvedPwm=0, approvedBoot=0;
        if (!confirmation || (strcmp(confirmation,"APPROVED_LEFT") && strcmp(confirmation,"APPROVED_RIGHT")) ||
            !parseRosUint32(strtok_r(nullptr,",",&save),approvedPwm) ||
            !parseRosUint32(strtok_r(nullptr,",",&save),approvedBoot) || strtok_r(nullptr,",",&save)) return false;
        rejectCode="LOADED_APPROVAL_SCOPE";
        const char *expected=loadedSide==0?"APPROVED_LEFT":"APPROVED_RIGHT";
        if (strcmp(confirmation,expected) || holdPwm || approvedPwm!=pulsePwm || approvedBoot!=rosBootId) return false;
        rejectCode="LOADED_TRIAL_USED";
        if (loadedStartUsed) return false;
      } else if (!confirmation || strcmp(confirmation,"REVIEWED") || strtok_r(nullptr,",",&save)) return false;
    } else {
      if (!fixture) rejectCode="GROUND_BREAKAWAY_REQUIRED";
      return false;
    }
    if (!fixture && !FLOOR_TRIAL_APPROVED) {rejectCode="BLOCKED_SAFETY";return false;}
    rejectCode="GROUND_STATE";
    if (ground.owns() || !ROS2_ENABLE_BENCH_MOTION || !rosEStop || rosMotionActive || armed ||
        motion.mode!=Mode::IDLE || usbBenchOwner || bench.active || ramPi.enabled || calVel.armed() ||
        pTrialOverride || faultAck.active || !mkeOK ||
        (strcmp(rosFault,"NONE") && strcmp(rosFault,"STARTUP_ESTOP"))) return false;
    rejectCode="GROUND_CONFIG";
    if (!validControl(control) || wheelDiameterM!=.065f || motorASign!=1 || motorBSign!=-1 ||
        pidLeftSign!=1 || pidRightSign!=-1 || abs(encLSign)!=1 || abs(encRSign)!=1) return false;
    for (int i=0;i<2;++i) {
      if (loadedSide>=0 && loadedSide!=i) continue;
      const uint32_t required=loadedSide>=0?pulsePwm:std::max(pulsePwm,(uint32_t)GROUND_PI_MAX_PWM[i]);
      if (control.wheel[i].maximum<required) {
        if (loadedSide>=0) rejectCode="LOADED_SAVED_MAXPWM";
        return false;
      }
    }
    if (fixture) loadedStartUsed=true; // An accepted attempt consumes approval, even if pre-START I2C fails.
    beginGroundTrial(seq,pulsePwm,loadedSide,holdPwm);
    return true;
  }
  if (ground.owns() && strcmp(type,"GET") && strcmp(type,"STOP") &&
      (strcmp(type,"ESTOP") || !save || strcmp(save,"1"))) {
    // Ignore USB ownership requests; stop on a competing Pi motion source.
    rejectCode="GROUND_OWNER";
    if (!fromUsb) {rosFaultStop("GROUND_SOURCE_CONFLICT");return true;}
    return false;
  }
  if (!fromUsb && !strcmp(type, "FAULT_ACK")) {
    const char *expected = strtok_r(nullptr, ",", &save);
    if (!FaultAckState::ackable(expected) || strtok_r(nullptr, ",", &save)) {
      faultAckReply(seq, "FAULT_ACK_ARGUMENT"); return true;
    }
    if (faultAck.active) {
      faultAckReply(seq, "FAULT_ACK_BUSY"); return true;
    }
    snprintf(faultAck.fault, sizeof(faultAck.fault), "%s", expected);
    const char *reason = faultAckGuard();
    if (reason) { faultAckReply(seq, reason); return true; }
    stopMotors(); // Always confirm both channels on this explicit operator request.
    if (!stopSent || stopError) { faultAckReply(seq, "FAULT_ACK_STOP_I2C"); return true; }
    reason = faultAckVin();
    if (reason) { faultAckReply(seq, reason); return true; }
    faultAck = FaultAckState{};
    snprintf(faultAck.fault, sizeof(faultAck.fault), "%s", expected);
    faultAck.seq = seq;
    counts(faultAck.left, faultAck.right);
    encoderActivity(faultAck.activityL, faultAck.activityR);
    faultAck.startedMs = millis();
    faultAck.active = true;
    return true; // ACK/NACK follows only after the bounded encoder observation.
  }
  if (faultAck.active && strcmp(type, "GET")) {
    const uint32_t pendingSeq = faultAck.seq;
    faultAck.active = false;
    faultAckReply(pendingSeq, "FAULT_ACK_INTERRUPTED");
    if (strcmp(type, "STOP") && !(!strcmp(type, "ESTOP") && save && !strcmp(save, "1"))) {
      if (!fromUsb) faultAckReply(seq, "FAULT_ACK_COMMAND_CONFLICT");
      else queueUsbResult(seq, "DENIED_FAULT_ACK_PENDING");
      return true;
    }
  }
  if (!fromUsb && (!strcmp(type, "VEL") || !strcmp(type, "BENCH"))) {
    lastPiMotorRequestMs = millis();
    if (bench.active && (bench.directB || bench.closedLoop)) {
      rosFaultStop(bench.closedLoop ? "PID_TEST_PI_CONFLICT" : "MOTOR_DIAG_PI_CONFLICT"); return true;
    }
  }

  // The USB bench console can take motor ownership only while fully stopped.
  // Do not release a critical fault by taking ownership: restart and inspect first.
  if (strcmp(type, "USB") == 0) {
    if (!fromUsb) return true; // Unknown USB commands on Pi must not affect ROS.
    const char *action = strtok_r(nullptr, ",", &save);
    if (!action || strtok_r(nullptr, ",", &save)) return false;
    if (!strcmp(action, "TAKE")) {
      if (usbBenchOwner) { queueUsbResult(seq, "ALREADY_TAKEN"); return true; }
      const bool clean = !strcmp(rosFault, "NONE") || !strcmp(rosFault, "STARTUP_ESTOP");
      if (!rosEStop) {
        queueUsbResult(seq, "DENIED_STOP_AND_CHECK_FAULT,REJECT_ESTOP,LATCH_REQUIRED"); return true;
      }
      if (rosMotionActive) {
        queueUsbResult(seq, "DENIED_STOP_AND_CHECK_FAULT,REJECT_PI_ACTIVE,ROS_MOTION"); return true;
      }
      if (bench.active) {
        queueUsbResult(seq, "DENIED_STOP_AND_CHECK_FAULT,REJECT_BUSY,BENCH_ACTIVE"); return true;
      }
      if (!clean) {
        char result[112];
        snprintf(result, sizeof(result), "DENIED_STOP_AND_CHECK_FAULT,REJECT_FAULT,%s", rosFault);
        queueUsbResult(seq, result); return true;
      }
      // Driver power may arrive after ESP32 boot; retry only on an explicit stopped TAKE.
      if (!mkeOK) {
        mkeOK = probe(MKE_ADDR);
        if (!mkeOK) {
          queueUsbResult(seq, "DENIED_STOP_AND_CHECK_FAULT,REJECT_DRIVER,MKE_NOT_FOUND_0X40"); return true;
        }
        motor.begin(MKE_ADDR, Wire);
      }
      rosStop(true);
      if (!stopSent || stopError) {
        rosFaultStop("MKE_STOP_I2C_ERROR");
        queueUsbResult(seq, "DENIED_STOP_AND_CHECK_FAULT,REJECT_DRIVER,STOP_I2C_ERROR"); return true;
      }
      usbBenchOwner = true;
      queueUsbResult(seq, "TAKEN,V2_1_USB_BENCH");
      return true;
    }
    if (!strcmp(action, "RELEASE")) {
      if (!usbBenchOwner) { queueUsbResult(seq, "NOT_OWNER"); return true; }
      rosStop(true); // Even an interrupted bench must be stopped and latched.
      if (!stopSent || stopError) {
        rosFaultStop("MKE_STOP_I2C_ERROR");
        queueUsbResult(seq, "DENIED_STOP_ERROR,RELEASE_FAILED");
        return true;
      }
      usbBenchOwner = false;
      queueUsbResult(seq, "RELEASED,ESTOP_1");
      return true;
    }
    if (!strcmp(action, "STATUS")) {
      char status[112];
      snprintf(status, sizeof(status), "OWNER_%s,ESTOP_%d,%s,MKE_%d,MOTION_%d,BENCH_%d",
               usbBenchOwner ? "USB" : "PI", (int)rosEStop, rosFault,
               (int)mkeOK, (int)rosMotionActive, (int)bench.active);
      queueUsbResult(seq, status);
      return true;
    }
    return false;
  }

  // While USB owns motor output, Pi may still read telemetry or STOP/ESTOP.
  // Ignore Pi VEL/BENCH/CFG/ESTOP-release without corrupting an active USB test.
  if (usbBenchOwner && !fromUsb && strcmp(type, "GET") &&
      strcmp(type, "STOP") && strcmp(type, "ESTOP")) return true;
  if (fromUsb && strcmp(type, "GET") && strcmp(type, "STOP") &&
      strcmp(type, "ESTOP") && strcmp(type, "BENCH") && strcmp(type, "MOTOR_DIAG") && strcmp(type, "PID_TEST") &&
      strcmp(type, "ENC_CAPTURE") && strcmp(type, "CFG")) {
    queueUsbResult(seq, "DENIED_USB_BENCH_ONLY");
    return true;
  }
  if (fromUsb && !usbBenchOwner && !strcmp(type, "BENCH")) {
    queueUsbResult(seq, "DENIED_SEND_USB_TAKE_FIRST");
    return true;
  }

  if (!strcmp(type, "MOTOR_DIAG") || !strcmp(type, "PID_TEST")) {
    // USB tests share preflight; MOTOR_DIAG bypasses PID, PID_TEST uses the existing runner.
    if (!fromUsb) return true;
    const bool pidTest = !strcmp(type, "PID_TEST");
    const char *channel = strtok_r(nullptr, ",", &save);
    const char *direction = pidTest ? nullptr : strtok_r(nullptr, ",", &save);
    const char *pwmText = pidTest ? nullptr : strtok_r(nullptr, ",", &save);
    const char *msText = pidTest ? nullptr : strtok_r(nullptr, ",", &save);
    const char *targetText = pidTest ? strtok_r(nullptr, ",", &save) : nullptr;
    float targetMps = USB_PID_TARGET_MPS;
    uint32_t pwm = 0, duration = 0;
    // Parse pending Pi input before judging ownership; raw RX bytes alone are not a command.
    pollRosSerial();
    commandPort = source;
    const char *reason = nullptr, *detail = nullptr;
    if (pidTest) {
      if (!channel || strtok_r(nullptr, ",", &save)) {
        reason = "REJECT_ARGUMENTS"; detail = "FIELD_COUNT";
      } else if (strcmp(channel, "LEFT") && strcmp(channel, "RIGHT")) {
        reason = "REJECT_ARGUMENTS"; detail = "SIDE";
      } else if ((targetText && !parseRosFloat(targetText, targetMps)) ||
                 targetMps < USB_PID_MIN_MPS || targetMps > USB_PID_MAX_MPS ||
                 targetMps > ROS2_MAX_WHEEL_SPEED_MPS || targetMps > ROS2_BENCH_MAX_SPEED_MPS) {
        reason = "REJECT_ARGUMENTS"; detail = "TARGET";
      }
    } else if (!channel || !direction || !pwmText || !msText || strtok_r(nullptr, ",", &save)) {
      reason = "REJECT_ARGUMENTS"; detail = "FIELD_COUNT";
    } else if (strcmp(channel, "B")) { reason = "REJECT_ARGUMENTS"; detail = "CHANNEL"; }
    else if (strcmp(direction, "CW") && strcmp(direction, "CCW")) {
      reason = "REJECT_ARGUMENTS"; detail = "DIRECTION";
    } else if (!parseRosUint32(pwmText, pwm) || (pwm != 55 && pwm != 70 && pwm != 85)) {
      reason = "REJECT_ARGUMENTS"; detail = "PWM";
    } else if (!parseRosUint32(msText, duration) || duration < 200 || duration > 800) {
      reason = "REJECT_ARGUMENTS"; detail = "DURATION";
    }
    if (!reason) {
      if (!usbBenchOwner) { reason = "REJECT_OWNER"; detail = "USB_TAKE_REQUIRED"; }
      else if (!rosEStop) { reason = "REJECT_ESTOP"; detail = "LATCH_REQUIRED"; }
      else if (rosMotionActive) { reason = "REJECT_PI_ACTIVE"; detail = "ROS_MOTION"; }
      else if (bench.active) { reason = "REJECT_BUSY"; detail = "BENCH_ACTIVE"; }
      else if (!mkeOK) { reason = "REJECT_DRIVER"; detail = "MKE_NOT_READY"; }
      else if (!ROS2_ENABLE_BENCH_MOTION) { reason = "REJECT_DISABLED"; detail = "MOTION_DISABLED"; }
      else if (strcmp(rosFault, "NONE") && strcmp(rosFault, "STARTUP_ESTOP")) {
        reason = "REJECT_FAULT"; detail = rosFault;
      } else if (lastPiMotorRequestMs && millis() - lastPiMotorRequestMs < ROS2_CMD_TIMEOUT_MS) {
        reason = "REJECT_PI_ACTIVE"; detail = "PI_RECENT_MOTOR_COMMAND";
      } else if (Serial1.available()) { reason = "REJECT_PI_ACTIVE"; detail = "UART_PENDING_BYTES"; }
      else if (rosLineUsed) { reason = "REJECT_PI_ACTIVE"; detail = "UART_PARTIAL_LINE"; }
      else if (rosDiscardLine) { reason = "REJECT_PI_ACTIVE"; detail = "UART_DISCARDING_LINE"; }
    }
    if (reason) { rejectUsbTest(seq, type, reason, detail); return true; }
    stopMotors(); // Confirm both channels stopped before starting one selected motor.
    if (!stopSent || stopError) {
      rosFaultStop("MKE_STOP_I2C_ERROR");
      rejectUsbTest(seq, type, "REJECT_DRIVER", "STOP_I2C_ERROR"); return true;
    }
    rosVin = motor.getVin() / 1000.0f;
    mkeLastError = motor.lastError();
    if (mkeLastError) {
      rosFaultStop("MKE_I2C_ERROR");
      rejectUsbTest(seq, type, "REJECT_DRIVER", "VIN_I2C_ERROR"); return true;
    }
    if (!isfinite(rosVin) || rosVin < 8.0f || rosVin > 12.9f) {
      rosFaultStop("MOTOR_VIN_OUT_OF_RANGE");
      rejectUsbTest(seq, type, "REJECT_VIN", "VIN_OUT_OF_RANGE"); return true;
    }
    int32_t l, r; counts(l, r);
    bench = BenchState{};
    if (pidTest) {
      bench.active = bench.closedLoop = true;
      bench.side = !strcmp(channel, "LEFT") ? 0 : 1;
      bench.targetMps = targetMps;
      bench.requestedMs = USB_PID_TEST_MS;
      bench.startedMs = millis(); bench.state = "ACTIVE"; bench.vin = rosVin;
      bench.startCount = bench.side == 0 ?
        (int32_t)((uint32_t)l * (uint32_t)(encLSign * pidLeftSign)) :
        (int32_t)((uint32_t)r * (uint32_t)(encRSign * pidRightSign));
      resetRosPid();
      bench.rawStartCount = bench.side == 0 ? l : r;
      pidRawCount[0] = l; pidRawCount[1] = r;
      rosLeftMps = bench.side == 0 ? targetMps : 0;
      rosRightMps = bench.side == 1 ? targetMps : 0;
      rosMotionStartMs = rosLastVelocityMs = rosLastVinCheckMs = millis();
      rosMotionActive = true; rosEStop = false;
      snprintf(rosFault, sizeof(rosFault), "%s", "NONE");
      queueUsbResult(seq, "PID_TEST_ACCEPTED");
      return true;
    }
    bench.directB = bench.active = true;
    bench.cw = !strcmp(direction, "CW");
    bench.pwm = (int)pwm; bench.requestedMs = duration;
    bench.startedMs = bench.lastSampleMs = bench.lastUsbMs = millis();
    bench.startCount = bench.prevCount = r; // Raw GPIO4/5 ticks, independent of wheel signs.
    bench.vin = rosVin; bench.state = "ACTIVE";
    rosEStop = false;
    snprintf(rosFault, sizeof(rosFault), "%s", "NONE");
    if (bench.cw) motor.motorB_CW((uint8_t)pwm, (uint16_t)duration);
    else motor.motorB_CCW((uint8_t)pwm, (uint16_t)duration);
    mkeLastPwm[1] = bench.cw ? (int)pwm : -(int)pwm; mkeChannelError[1] = motor.lastError();
    mkeLastError = motor.lastError();
    if (mkeLastError) {
      rosFaultStop("MKE_I2C_ERROR");
      rejectUsbTest(seq, type, "REJECT_DRIVER", "RUN_I2C_ERROR"); return true;
    }
    queueUsbResult(seq, "MOTOR_DIAG_ACCEPTED");
    return true;
  }

  if (strcmp(type, "STOP") == 0) {
    if (strtok_r(nullptr, ",", &save)) return false;
    // Preserve Pi STOP semantics normally; always latch for the USB bench.
    rosStop(fromUsb || usbBenchOwner);
    if (fromUsb) queueUsbResult(seq, stopSent && !stopError
      ? "STOP_ACK,ESTOP_1" : "STOP_UNCONFIRMED,ESTOP_1");
    return true;
  }
  if (strcmp(type, "ESTOP") == 0) {
    rejectCode="ESTOP_STATE";
    const char *state = strtok_r(nullptr, ",", &save);
    const char *mode=strtok_r(nullptr,",",&save);
    const bool production=mode && !strcmp(mode,"PROD");
    const float ramTarget=mode && !strcmp(mode,"PI08")?.08f:mode && !strcmp(mode,"PI10")?.10f:0.0f;
    if (!state || (mode && ((!production && !ramTarget) || strcmp(state,"0") || strtok_r(nullptr,",",&save)))) return false;
    if (!strcmp(state, "1")) {
      // Explicit safe STOP may precede motor power; recover the stale boot probe here.
      // Never release the latch or clear a fault while confirming driver STOP.
      if (!mkeOK) {
        mkeOK = probe(MKE_ADDR);
        if (mkeOK) motor.begin(MKE_ADDR, Wire);
      }
      rosStop(true);
      if (fromUsb) queueUsbResult(seq, "ESTOP_1");
      return true;
    }
    if (!strcmp(state, "0")) {
      if (!fromUsb) lastPiMotorRequestMs = millis();
      if (ramPi.enabled) {rosFaultStop("RAM_PI_ESTOP_REARM");return true;}
      if (calVel.armed()) {rosFaultStop("CAL_VEL_ESTOP_REARM");return true;}
      if (!fromUsb && bench.active && (bench.directB || bench.closedLoop)) {
        rosFaultStop(bench.closedLoop ? "PID_TEST_PI_CONFLICT" : "MOTOR_DIAG_PI_CONFLICT"); return true;
      }
      // USB is bench-only: never leave the robot armed between typed commands.
      // Pi cannot release ESTOP while USB holds exclusive control.
      if (fromUsb || usbBenchOwner) {
        if (fromUsb) queueUsbResult(seq, "DENIED_USB_BENCH_AUTO_ARMS");
        return true;
      }
      if ((production || ramTarget) && (!rosEStop || rosMotionActive || bench.active || pTrialOverride || !ROS2_ENABLE_BENCH_MOTION ||
          wheelDiameterM!=.065f || wheelTrackM!=.25f || motorASign!=1 || motorBSign!=-1 ||
          pidLeftSign!=1 || pidRightSign!=-1)) {rejectCode="PROD_VEL_STATE";return false;}
      if (ramTarget && (armed || motion.mode!=Mode::IDLE || control.wheel[0].maximum<RAM_PI_CAP[0] ||
          control.wheel[1].maximum<RAM_PI_CAP[1])) {
        rejectCode="RAM_PI_PWM_CAP";return false;
      }
      // A late-powered MKE can answer GET VIN while the boot probe remains false.
      const bool clean = !strcmp(rosFault, "NONE") || !strcmp(rosFault, "STARTUP_ESTOP");
      rosStop(true);
      if (!clean) return true; // Preserve the actual latched fault, never clear it by arming.
      if (!mkeOK) {
        mkeOK = probe(MKE_ADDR);
        if (!mkeOK) { rosFaultStop("MKE_NOT_FOUND_0X40"); return true; }
        motor.begin(MKE_ADDR, Wire);
        stopMotors();
      }
      if (!stopSent || stopError) { rosFaultStop("MKE_STOP_I2C_ERROR"); return true; }
      if (motorASign == 0 || motorBSign == 0) {
        rosFaultStop("MOTOR_CONFIG_UNSAFE"); return true;
      }
      rosVin = motor.getVin() / 1000.0f;
      mkeLastError = motor.lastError();
      if (mkeLastError) { rosFaultStop("MKE_I2C_ERROR"); return true; }
      if (!isfinite(rosVin) || rosVin < 8.0f || rosVin > 12.9f) {
        rosFaultStop("MOTOR_VIN_OUT_OF_RANGE"); return true;
      }
      rosEStop = false;
      snprintf(rosFault, sizeof(rosFault), "%s", "NONE");
      if (production) {
        calVel=CalVelRun{};
        calVel.seq=seq;calVel.production=true;calVel.state=CalVelState::READY;
        rosLastVelocityMs=millis();
      }
      if (ramTarget) {
        ramPi=RamPiTrial{};
        ramPi.target=ramTarget;ramPi.enabled=true;rosLastVelocityMs=millis();
      }
      return true;
    }
    return false;
  }
  if (strcmp(type, "CAL_VEL") == 0) {
    rejectCode="CAL_VEL_STATE";
    if (fromUsb || strtok_r(nullptr,",",&save) || rosEStop || rosMotionActive || bench.active || calVel.armed() || ramPi.enabled ||
        pTrialOverride || strcmp(rosFault,"NONE") || !mkeOK || !stopSent || stopError ||
        !ROS2_ENABLE_BENCH_MOTION || wheelDiameterM!=.065f || wheelTrackM!=.25f ||
        motorASign!=1 || motorBSign!=-1 || pidLeftSign!=1 || pidRightSign!=-1) return false;
    calVel=CalVelRun{};
    calVel.seq=seq;
    calVel.state=CalVelState::READY;
    rosLastVelocityMs=millis();
    return true;
  }
  if (strcmp(type, "VEL") == 0) {
    rejectCode="VEL_PARAMS";
    if (fromUsb) { queueUsbResult(seq, "DENIED_USB_BENCH_ONLY"); return true; }
    const char *left = strtok_r(nullptr, ",", &save);
    const char *right = strtok_r(nullptr, ",", &save);
    float l = 0, r = 0;
    if (!parseRosFloat(left, l) || !parseRosFloat(right, r) ||
        strtok_r(nullptr, ",", &save) ||
        fabsf(l) > ROS2_MAX_WHEEL_SPEED_MPS ||
        fabsf(r) > ROS2_MAX_WHEEL_SPEED_MPS) return false;
    if (rosEStop) { rejectCode="ESTOP_ACTIVE"; return false; }
    if (!mkeOK) return false;
    if (bench.active) {
      if (!bench.velTrial) return false;
      if (!renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS")) return true;
      if (l==0 && r==0) {rosStop(true);return true;}
      rejectCode=bench.side==0?"LEFT_VEL_TRIAL_TARGET":"RIGHT_VEL_TRIAL_TARGET";
      if (bench.side==0 ? (l!=PWM_CONTROL_TARGET || r!=0) : (r!=PWM_CONTROL_TARGET || l!=0)) return false;
      rosLeftMps=l;rosRightMps=r;
      return true;
    }
    if (ramPi.enabled) {
      if (l==0 && r==0) {rosStop(true);return true;}
      if (l!=ramPi.target || r!=ramPi.target) {rosFaultStop("RAM_PI_TARGET");return true;}
    }
    if ((rosMotionActive || calVel.armed() || ramPi.enabled) && !renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS")) return true;
    if (calVel.armed()) {
      if (l==0 && r==0) {rosStop(true);return true;}
      rejectCode="CAL_VEL_TARGET";
      if ((l!=0 && l!=PWM_CONTROL_TARGET) || (r!=0 && r!=PWM_CONTROL_TARGET)) return false;
      const float targets[2]={l,r};
      for (int i=0;i<2;++i) {
        if (calVel.active() ? (calVel.wheel[i].enabled()!=(targets[i]!=0)) :
            (targets[i]!=0 && control.wheel[i].maximum<60)) return false;
      }
      if (!calVel.active()) {
        calVel.state=CalVelState::ACTIVE;
        calVel.startedMs=millis();
        for (int i=0;i<2;++i) {
          calVel.saved[i]=control.wheel[i];
          if (targets[i]==0) continue;
          calVel.wheel[i].stage=CalWheelStage::START;
          auto &c=control.wheel[i];
          c.kp=65;c.ki=35;c.kd=0;c.minimum=CAL_VEL_FF[i];c.maximum=60;c.kv=0;
        }
      }
    }
    if (!rosMotionActive) {
      resetRosPid();
      rosLastVelocityMs = millis();
      if (fabsf(l) > 0.001f || fabsf(r) > 0.001f) {
        rosMotionStartMs = millis();
        if (!calVel.active()) {++velTraceRun; velTraceTotal=0;}
        if (ramPi.enabled) ramPi.run=velTraceRun;
      }
    }
    rosLeftMps = l; rosRightMps = r;
    rosMotionActive = fabsf(l) > 0.001f || fabsf(r) > 0.001f;
    if (!rosMotionActive) rosStop(false);
    return true;
  }
  if (strcmp(type, "BENCH") == 0) {
    rejectCode="BENCH_PARAMS_OR_STATE";
    // BENCH,seq,L|R,pwm,duration_ms: one wheel only; auto-latches ESTOP.
    // Requires an explicit ESTOP,seq,0 immediately beforehand.
    const char *side = strtok_r(nullptr, ",", &save);
    const char *pwmTxt = strtok_r(nullptr, ",", &save);
    const char *msTxt = strtok_r(nullptr, ",", &save);
    const char *profile = strtok_r(nullptr, ",", &save);
    const bool sysidBreakaway=profile && !strcmp(profile,"SYSID_START");
    const bool sysid3s=profile && !strcmp(profile,"SYSID_HOLD_3S");
    const bool sysid=sysidBreakaway || sysid3s || (profile && !strcmp(profile,"SYSID_HOLD"));
    uint32_t sysidHold=0;
    if (sysid && (!parseRosUint32(strtok_r(nullptr,",",&save),sysidHold) || !sysidHold)) return false;
    const bool rightPOnly = profile && !strcmp(profile,"RIGHT_P_ONLY010");
    const bool rightPOnlyStart60 = profile && !strcmp(profile,"RIGHT_P_ONLY_START60_010");
    const bool rightAdaptiveStart = profile && !strcmp(profile,"R_H40V2");
    const bool rightStart60Hold45 = profile && !strcmp(profile,"RIGHT_START60_HOLD45");
    const bool leftTrim38 = profile && !strcmp(profile,"LEFT_START60_TRIM38_FIRST");
    const bool leftHold35Long = profile && !strcmp(profile,"LEFT_START50_HOLD35_LONG");
    const bool rightVelTrial = profile && !strcmp(profile,"RIGHT_VEL_TRIAL010");
    const bool velTrial = rightVelTrial || (profile && !strcmp(profile,"LEFT_VEL_TRIAL010"));
    uint32_t trialKp=0, trialKi=0, trialFf=0;
    if (velTrial) {
      rejectCode=rightVelTrial?"RIGHT_PI_TRIAL_GAINS":"LEFT_PI_TRIAL_GAINS";
      if (!parseRosUint32(strtok_r(nullptr,",",&save),trialKp) || trialKp<1 || trialKp>100 ||
          !parseRosUint32(strtok_r(nullptr,",",&save),trialKi) || trialKi<1 || trialKi>60 ||
          !parseRosUint32(strtok_r(nullptr,",",&save),trialFf) || trialFf<20 ||
          trialFf>(uint32_t)VEL_TRIAL_MAX_PWM[rightVelTrial])
        return false;
      rejectCode="BENCH_PARAMS_OR_STATE";
    }
    const bool firstTrim38 = leftTrim38 || (profile && !strcmp(profile,"RIGHT_START60_TRIM38_FIRST"));
    const bool pwmControl = firstTrim38 || (profile && !strcmp(profile,"RIGHT_PWM3839_CONTROL010"));
    const bool hold38Long = pwmControl || (profile && !strcmp(profile,"RIGHT_START60_HOLD38_LONG"));
    const bool longHold = sysid || leftHold35Long || hold38Long || (profile && !strcmp(profile,"RIGHT_START60_HOLD39_LONG"));
    const bool timedHold = longHold || (profile && !strcmp(profile,"RIGHT_START60_HOLD39"));
    const bool rightStart60StopRef = profile && !strcmp(profile,"RIGHT_START60_STOP_REF");
    const bool rightStart60Profile = rightStart60Hold45 || (timedHold && !sysid && !leftTrim38 && !leftHold35Long) || rightStart60StopRef;
    const bool rightStart60Requested = rightStart60Profile || rightPOnlyStart60 || rightAdaptiveStart;
    const bool pOnly = profile && (!strcmp(profile,"LEFT_P_ONLY010") || rightPOnly || rightPOnlyStart60 || rightAdaptiveStart || velTrial);
    const bool stopReference = profile && !strcmp(profile,"START_STOP_REF");
    const bool hold35 = leftHold35Long || (profile && !strcmp(profile,"START_HOLD35"));
    const bool hold40 = profile && !strcmp(profile,"START_HOLD40");
    const bool startHold = profile && (sysid || !strcmp(profile,"START_HOLD") || hold40 || hold35 || stopReference || pOnly || rightStart60Profile || leftTrim38);
    uint32_t level = 0, length = 0;
    if (!side || !pwmTxt || !msTxt || strtok_r(nullptr, ",", &save) ||
        !parseRosUint32(pwmTxt, level) || !parseRosUint32(msTxt, length) ||
        (strcmp(side, "L") && strcmp(side, "R")) ||
        level < 1 || level > ROS2_BENCH_MAX_PWM ||
        level > control.wheel[!strcmp(side, "L") ? 0 : 1].maximum ||
        (profile && !sysid && (!startHold || strcmp(side,(rightPOnly || rightStart60Requested || rightVelTrial)?"R":"L") ||
                     level!=((rightStart60Requested || leftTrim38 || velTrial)?60u:rightPOnly?45u:50u) ||
                      length!=(pOnly?3000u:longHold?LONG_BENCH_LIMIT_MS:800u))) ||
        ((rightPOnly || rightStart60Requested || rightVelTrial) && (motorBSign!=-1 || pidRightSign!=-1)) ||
        (velTrial && fromUsb) ||
        length < ROS2_BENCH_MIN_MS || (!pOnly && !longHold && length > ROS2_BENCH_MAX_MS) ||
        (fromUsb ? (!usbBenchOwner || !rosEStop ||
                    (strcmp(rosFault, "NONE") && strcmp(rosFault, "STARTUP_ESTOP")))
                 : rosEStop) ||
        rosMotionActive || bench.active || calVel.armed() || ramPi.enabled || !mkeOK ||
        !ROS2_ENABLE_BENCH_MOTION) return false;
    if (sysid) {
      const bool right=!strcmp(side,"R");
      if (fromUsb || length!=(sysidBreakaway?250u:sysid3s?SYSID_3S_LIMIT_MS:LONG_BENCH_LIMIT_MS) || sysidHold>level ||
          level!=(sysidBreakaway?sysidHold:right?60u:50u) || wheelDiameterM!=.065f ||
          motorASign!=1 || motorBSign!=-1 || pidLeftSign!=1 || pidRightSign!=-1) return false;
    }
    const float vin = motor.getVin() / 1000.0f;
    mkeLastError = motor.lastError();
    rosVin = vin;
    if (mkeLastError || !isfinite(vin) || vin < 8.0f || vin > 12.9f) return false;
    if (fromUsb) {
      // One-shot USB bench: clear the latch only for this timed transaction.
      // runRosBench() re-latches it when the test completes or any fault occurs.
      rosEStop = false;
      snprintf(rosFault, sizeof(rosFault), "%s", "NONE");
    }
    int32_t rawL, rawR;
    counts(rawL, rawR);
    bench = BenchState{};
    bench.active = true;
    bench.startHold = startHold;
    bench.qualifiedStart = sysid || rightStart60Requested || leftTrim38 || velTrial;
    bench.sysid=sysid;
    bench.sysidBreakaway=sysidBreakaway;
    bench.sysid3s=sysid3s;
    bench.rightPOnlyStart60 = rightPOnlyStart60 || rightAdaptiveStart;
    bench.rightAdaptiveStart = rightAdaptiveStart;
    bench.pOnly = pOnly;
    bench.velTrial=bench.waitingVel=velTrial;
    bench.side = !strcmp(side,"L") ? 0 : 1;
    if (sysid) bench.otherStartCount=bench.side?rawL:rawR;
    if (pOnly) {
      pTrialSide=bench.side;pBeforeTrial=control.wheel[pTrialSide];pTrialOverride=true;
      auto &trial=control.wheel[pTrialSide];trial.kp=65;trial.ki=trial.kd=0;
      trial.minimum=(rightPOnly || rightPOnlyStart60 || rightAdaptiveStart)?40:35;
      if (velTrial) {trial.kp=trialKp;trial.ki=trialKi;trial.minimum=trialFf;}
      trial.kv=0;
      // The MKE writer clamps by trial.maximum. START must actually transmit PWM60.
      // Reduce to the FEEDBACK cap45 ONLY after START qualification.
      trial.maximum=(rightPOnlyStart60 || rightAdaptiveStart || velTrial)?60:rightPOnly?45:50;
    }
    bench.holdPwm = pOnly ? ((rightPOnly || rightPOnlyStart60 || rightAdaptiveStart)?40:35) : (stopReference || rightStart60StopRef) ? 0 : hold35 ? 35 : hold40 ? 40 : 45;
    if (timedHold) {
      bench.holdPwm=sysid?static_cast<int>(sysidHold):leftHold35Long?35:hold38Long?38:39;bench.hold39.seq=seq;
      bench.longHold=longHold;
      bench.pwmControl=pwmControl;
      bench.firstTrim38=firstTrim38;
    }
    if (velTrial) {bench.firstTrim38=true;bench.holdPwm=38;bench.hold39.seq=seq;}
    bench.pwm = static_cast<int>(level);
    bench.requestedMs = length;
    bench.startedMs = millis();
    rosLastVelocityMs = bench.startedMs;
    bench.lastSampleMs = bench.startedMs;
    bench.lastDriveMs = bench.startedMs;
    bench.startCount = bench.prevCount = bench.side == 0 ?
      (int32_t)((uint32_t)rawL * (uint32_t)(encLSign * pidLeftSign)) :
      (int32_t)((uint32_t)rawR * (uint32_t)(encRSign * pidRightSign));
    bench.state = "ACTIVE";
    bench.vin = vin;
    if (velTrial) beginStartTrace(seq,pOnly,"WAIT_VEL");
    else if (bench.side==1 || leftTrim38 || leftHold35Long || sysid) beginStartTrace(seq,pOnly);
    if (startHold && !velTrial && !writeMkeChannels(bench.side==0?bench.pwm:0,bench.side==1?bench.pwm:0,ROS2_MKE_RUN_MS)) {
      if (bench.active) rosFaultStop("MKE_I2C_ERROR");
      return true;
    }
    if (fromUsb) queueUsbResult(seq, "BENCH_ACCEPTED,READ_GET_BENCH");
    return true;
  }
  if (strcmp(type, "CFG") == 0) {
    rejectCode="CFG_REJECTED";
    const char *key = strtok_r(nullptr, ",", &save);
    const char *value = strtok_r(nullptr, ",", &save);
    if (!key || !value || strtok_r(nullptr, ",", &save)) return false;
    const bool ok = configureRos(key, value);
    char reply[96];
    snprintf(reply, sizeof(reply), "ACK,%lu,%s,%s\n", (unsigned long)seq,
             key, ok ? "OK" : "REJECTED");
    queueRosReply(reply);
    return ok;
  }
  if (strcmp(type, "GET") == 0) {
    rejectCode="GET_SELECTOR";
    const char *selector = strtok_r(nullptr, ",", &save);
    const char *traceIndex=strtok_r(nullptr, ",", &save);
    if (traceIndex && (!selector || (strcmp(selector,"START_TRACE") && strcmp(selector,"CAL_TRACE") &&
                       strcmp(selector,"VEL_TRACE") && strcmp(selector,"RAM_PI_TRACE") &&
                       strcmp(selector,"GROUND") && strcmp(selector,"LOADED") && strcmp(selector,"ENC_CAPTURE") &&
                       strcmp(selector,"FLOOR_PROBE_V1") && strcmp(selector,"FLOOR_PROBE_V2")) ||
                       strtok_r(nullptr,",",&save))) return false;
    if (selector) {
      char reply[256];
      const char *decision[]={"UNSAMPLED","PI","ZERO_TARGET","REVERSAL","ENTER_RAW","ENTER_FILTERED",
        "ENTER_PERSISTENT","COAST_HOLD","EXIT_HYSTERESIS","EXIT_ROLLING","EXIT_TRIAL","PI_HANDOFF",
        "RECOVERY_WAIT","RECOVERY_STARTUP","RESTART","RESTART_TIMEOUT","RESTART_EXHAUSTED","STALL_NO_PROGRESS","RESTART_BEGIN"};
      if (!strcmp(selector,"CPR")) {
        snprintf(reply,sizeof(reply),"CPR,%lu,%.2f,%.2f\n",(unsigned long)seq,WHEEL_CPR[0],WHEEL_CPR[1]);
      } else if (!strcmp(selector,"FLOOR_PROBE_V2_TIMING")) {
        snprintf(reply,sizeof(reply),"FLOOR_PROBE_V2_TIMING,%lu,%lu,%u,%u,%lu,%lu,%lu,%lu,%d,%lu,%lu,%lu,%d,%lu\n",
          (unsigned long)seq,(unsigned long)floorProbe.run,(unsigned)floorProbe.stage,(unsigned)floorProbe.shortPulseMs,
          (unsigned long)floorProbe.started,
          (unsigned long)floorProbe.leaseStart[0],(unsigned long)floorProbe.leaseAck[0],(unsigned long)floorProbe.leaseMs[0],(int)floorProbe.pulseDone[0],
          (unsigned long)floorProbe.leaseStart[1],(unsigned long)floorProbe.leaseAck[1],(unsigned long)floorProbe.leaseMs[1],(int)floorProbe.pulseDone[1],
          (unsigned long)floorProbe.pulseCoastAt);
      } else if (!strcmp(selector,"FLOOR_PROBE_V1") || !strcmp(selector,"FLOOR_PROBE_V2")) {
        const unsigned version=selector[strlen(selector)-1]=='2'?2:1;
        rejectCode="FLOOR_VERSION";
        if (floorProbe.version && floorProbe.version!=version) return false;
        if (!traceIndex) {
          char extra[35]{};
          if (version==2) snprintf(extra,sizeof(extra),",%lu,%lu,%u,%u",(unsigned long)floorProbe.stopCommandMs,
            (unsigned long)floorProbe.stopped,(unsigned)floorProbe.sustain[0],(unsigned)floorProbe.sustain[1]);
          snprintf(reply,sizeof(reply),"%s,%lu,META,%u,%lu,%lu,%u,%s,%lu,%d,%d,%d,%s,%u%s\n",
            selector,(unsigned long)seq,version,(unsigned long)rosBootId,(unsigned long)floorProbe.run,(unsigned)floorProbe.stage,
            FloorProbe::name(floorProbe.phase),(unsigned long)floorProbe.count,
            (int)floorProbe.stopSent,(int)floorProbe.stopAck,(int)floorProbe.encoderQuiet,floorProbe.fault,(unsigned)floorProbe.pwm,extra);
        } else {
          uint32_t i=0;
          if (!rosEStop || floorProbe.owns() || !parseRosUint32(traceIndex,i) || i>=floorProbe.count) return false;
          const auto &r=floorProbeTrace[i];
          char extra[85]{};
          if (version==2) {
            const char *reasons[]={"UNCHANGED","START","REFRESH","RAW_LEAD","ABOVE_TARGET","BELOW_TARGET","STOP","RECOVERY","PEER_STOP","TREND_TRIM"};
            snprintf(extra,sizeof(extra),",%u,%.5f,%s,%.5f,%s,%u,%u",(unsigned)r.estimateMs,r.estimate[0],reasons[(unsigned)r.reason[0]],
              r.estimate[1],reasons[(unsigned)r.reason[1]],(unsigned)r.noProgressMs[0],(unsigned)r.noProgressMs[1]);
          }
          const int n=snprintf(reply,sizeof(reply),"%s,%lu,ROW,%lu,%lu,%lu,%s,%u,%d,%d,%d,%u,%ld,%.5f,%.5f,%.5f,%d,%d,%d,%u,%ld,%.5f,%.5f,%.5f%s\n",
            selector,(unsigned long)seq,(unsigned long)floorProbe.run,(unsigned long)i,(unsigned long)r.at,
            FloorProbe::name(r.phase),(unsigned)r.writes,
            r.requested[0],r.acknowledged[0],r.i2c[0],(unsigned)r.lease[0],(long)r.ticks[0],r.raw[0],r.filtered[0],
            r.ticks[0]*metresPerTick(0,wheelDiameterM),
            r.requested[1],r.acknowledged[1],r.i2c[1],(unsigned)r.lease[1],(long)r.ticks[1],r.raw[1],r.filtered[1],
            r.ticks[1]*metresPerTick(1,wheelDiameterM),extra);
          if (n<0 || (size_t)n>=sizeof(reply)) return false;
        }
      } else if (!strcmp(selector,"GROUND_SAFETY")) {
        snprintf(reply,sizeof(reply),"GROUND_SAFETY,%lu,1,%s,BLOCKED_SAFETY\n",(unsigned long)seq,
                 FLOOR_TRIAL_APPROVED?"ENABLED":"BLOCKED_SAFETY");
      } else if (!strcmp(selector,"PI_TRIAL_FAULT")) {
        snprintf(reply,sizeof(reply),"PI_TRIAL_FAULT,%lu,1,%lu,%c,%s,%lu,%lu,%s,%d,%ld,%ld,%lu,%.5f,%.5f,%.3f,%.5f,%d,%d\n",
                 (unsigned long)seq,(unsigned long)(bench.velTrial?bench.hold39.seq:0),bench.side==0?'L':bench.side==1?'R':'-',
                 bench.piFault,(unsigned long)bench.piFaultAt,(unsigned long)bench.elapsedMs,
                 bench.sampleHold?"FEEDBACK":"START",bench.samplePwm,(long)bench.ticks,(long)bench.benchDelta,
                 (unsigned long)bench.benchDtMs,bench.lastMps,bench.benchFilteredMps,bench.vin,bench.piIntegralPwm,
                 (int)bench.piCoasting,(int)bench.stopConfirmed);
      } else if (!strcmp(selector,"LOADED_CAPS")) {
        snprintf(reply,sizeof(reply),"LOADED_CAPS,%lu,%u,%lu,0,%lu,%d\n",(unsigned long)seq,LOADED_CAPS_VERSION,
                 (unsigned long)LOADED_START_CEILING,(unsigned long)rosBootId,(int)loadedStartUsed);
      } else if (!strcmp(selector,"LOADED_STOP")) {
        rejectCode="GROUND_TRACE_STATE";
        if (!rosEStop || ground.owns() || rosMotionActive) return false;
        const auto &a=ground.stopWrites[0], &b=ground.stopWrites[1];
        if (!ground.stopTraceCaptured) snprintf(reply,sizeof(reply),"LOADED_STOP,%lu,%lu,0\n",
                                               (unsigned long)seq,(unsigned long)ground.run);
        else snprintf(reply,sizeof(reply),"LOADED_STOP,%lu,%lu,1,%lu,%ld,%ld,%lu,%ld,%ld,%u,%lu,%ld,%ld,%lu,%ld,%ld,%u\n",
          (unsigned long)seq,(unsigned long)ground.run,
          (unsigned long)a.before.at,(long)a.before.ticks[0],(long)a.before.ticks[1],
          (unsigned long)a.after.at,(long)a.after.ticks[0],(long)a.after.ticks[1],(unsigned)a.error,
          (unsigned long)b.before.at,(long)b.before.ticks[0],(long)b.before.ticks[1],
          (unsigned long)b.after.at,(long)b.after.ticks[0],(long)b.after.ticks[1],(unsigned)b.error);
      } else if (!strcmp(selector,"GROUND") || !strcmp(selector,"LOADED")) {
        const bool loaded=!strcmp(selector,"LOADED");
        if (!traceIndex) {
          char details[64]{};
          if (loaded) snprintf(details,sizeof(details),",%c,%lu",ground.loadedSide<0?'-':ground.loadedSide?'R':'L',
                               (unsigned long)ground.holdPwm);
          else snprintf(details,sizeof(details),",%d,%d,%lu,%lu,%d",ground.stopI2c[0],ground.stopI2c[1],
                        (unsigned long)ground.vinAt,(unsigned long)ground.vinMv,ground.vinI2c);
          snprintf(reply,sizeof(reply),"%s,%lu,META,%lu,%s,%lu,%lu,%lu,%d,%d,%d,%d,%s,%d,%lu,%lu%s\n",
            selector,(unsigned long)seq,(unsigned long)ground.run,ground.state(),(unsigned long)ground.count,
            (unsigned long)ground.started,(unsigned long)ground.stopMs,(int)rosEStop,(int)ground.stopSent,
            (int)ground.stopAck,(int)ground.encoderStopConfirmed,ground.fault,loaded?3:7,
            (unsigned long)ground.pulsePwm,(unsigned long)ground.pulseVinMv,details);
        } else {
          uint32_t i=0;
          rejectCode="GROUND_TRACE_STATE";
          if (!rosEStop || ground.owns() || rosMotionActive || (loaded && !ground.loaded()) ||
              !parseRosUint32(traceIndex,i) || i>=ground.count) return false;
          const auto &s=groundTrace[i];
          const float distances[]={s.ticks[0]*metresPerTick(0,wheelDiameterM),
                                   s.ticks[1]*metresPerTick(1,wheelDiameterM)};
          const float distance=loaded?distances[ground.loadedSide]:(distances[0]+distances[1])*.5f;
          const int n=snprintf(reply,sizeof(reply),"%s,%lu,ROW,%lu,%lu,%lu,%s,%d,%ld,%ld,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%.5f,%.5f,%lu,%lu,%d,%u,%u,%d,%u,%u,%u,%d,%u,%u,%u%s\n",
            selector,(unsigned long)seq,(unsigned long)ground.run,(unsigned long)i,(unsigned long)s.at,
            s.trimmed?"TRIM":s.handoff?(loaded?"QUALIFIED":"HANDOFF"):GroundTest::name(s.phase),
            (int)s.estop,(long)s.ticks[0],(long)s.ticks[1],
            s.raw[0],s.raw[1],s.filtered[0],s.filtered[1],s.applied[0],s.applied[1],s.i2c[0],s.i2c[1],
            distance,s.filtered[0]-s.filtered[1],(unsigned long)s.vinAt,(unsigned long)s.vinMv,s.vinI2c,
            (unsigned)s.driveMs[0],(unsigned)s.driveMs[1],
            (int)s.piDeciPwm[0],(unsigned)s.requested[0],(unsigned)s.noProgressMs[0],(unsigned)s.pwmFlags[0],
            (int)s.piDeciPwm[1],(unsigned)s.requested[1],(unsigned)s.noProgressMs[1],(unsigned)s.pwmFlags[1],
            loaded?(s.loadedCovered?",1":",0"):"");
          if (n<0 || (size_t)n>=sizeof(reply)) {rejectCode="GROUND_TRACE_FORMAT";return false;}
        }
      } else if (!strcmp(selector,"RAM_PI_TRACE")) {
        const uint32_t total=ramPi.run && ramPi.run==velTraceRun?velTraceTotal:0;
        const uint32_t count=std::min(total,VEL_TRACE_CAPACITY);
        if (!traceIndex) {
          const char *state=ramPi.enabled?(rosMotionActive?"ACTIVE":"READY"):
            strcmp(ramPi.fault,"NONE")?"FAULT":ramPi.done?"DONE":ramPi.target>0?"ABORTED":"IDLE";
          snprintf(reply,sizeof(reply),"RAM_PI_TRACE,%lu,META,%s,%.2f,%lu,%lu,%lu,%lu,%d,%s,4\n",
                   (unsigned long)seq,state,ramPi.target,(unsigned long)ramPi.run,(unsigned long)total,
                   (unsigned long)count,(unsigned long)ramPi.stopMs,(int)ramPi.stopAck,ramPi.fault);
        } else {
          if (!rosEStop || ramPi.enabled || rosMotionActive || bench.active || calVel.armed()) {
            rejectCode="TRACE_REQUIRES_STOP";return false;
          }
          uint32_t index=0;
          if (!parseRosUint32(traceIndex,index) || index>=count) {rejectCode="TRACE_INDEX";return false;}
          const uint32_t ordinal=total-count+index;
          const auto &row=velTrace[ordinal%VEL_TRACE_CAPACITY];
          const auto &l=row.wheel[0], &r=row.wheel[1];
          const auto stage=[](const VelTraceWheel &w) {
            return w.decision==WheelDecision::UNSAMPLED?"UNSAMPLED":w.coast?"COAST":
              w.decision==WheelDecision::RECOVERY_WAIT?"RECOVERY":w.restarting?"RESTART":w.tracking?"FEEDBACK":"STARTUP";
          };
          const int n=snprintf(reply,sizeof(reply),"RAM_PI_TRACE,%lu,ROW,%lu,%lu,%lu,%.2f,"
            "%.5f,%.5f,%.3f,%d,%d,%.3f,%.3f,%.3f,%ld,%s,%d,%d,%s,%lu,"
            "%.5f,%.5f,%.3f,%d,%d,%.3f,%.3f,%.3f,%ld,%s,%d,%d,%s,%lu,%u,%u,%u,%u\n",
            (unsigned long)seq,(unsigned long)ramPi.run,(unsigned long)ordinal,(unsigned long)row.at,ramPi.target,
            l.raw,l.filtered,l.requested,l.applied,l.i2c,l.ff,l.p,l.integral,(long)l.ticks,stage(l),(int)l.rawAlert,l.priorPwm,
            decision[(int)l.decision],(unsigned long)l.progressAgeMs,
            r.raw,r.filtered,r.requested,r.applied,r.i2c,r.ff,r.p,r.integral,(long)r.ticks,stage(r),(int)r.rawAlert,r.priorPwm,
            decision[(int)r.decision],(unsigned long)r.progressAgeMs,
            (unsigned)l.lowerDeciPwm,(unsigned)l.upperDeciPwm,
            (unsigned)r.lowerDeciPwm,(unsigned)r.upperDeciPwm);
          if (n<0 || (size_t)n>=sizeof(reply)) {rejectCode="TRACE_FORMAT";return false;}
        }
      } else if (!strcmp(selector,"VEL_TRACE")) {
        if (!rosEStop || rosMotionActive || bench.active || calVel.armed() || armed || motion.mode!=Mode::IDLE) {
          rejectCode="TRACE_REQUIRES_STOP";return false;
        }
        const uint32_t count=std::min(velTraceTotal,VEL_TRACE_CAPACITY);
        if (!traceIndex) {
          snprintf(reply,sizeof(reply),"VEL_TRACE,%lu,META,1,%lu,%lu,%lu\n",(unsigned long)seq,
                   (unsigned long)velTraceRun,(unsigned long)velTraceTotal,(unsigned long)count);
        } else {
          uint32_t index=0;
          if (!parseRosUint32(traceIndex,index) || index>=count) {rejectCode="TRACE_INDEX";return false;}
          const uint32_t ordinal=velTraceTotal-count+index;
          const auto &row=velTrace[ordinal%VEL_TRACE_CAPACITY];
          const auto &l=row.wheel[0], &r=row.wheel[1];
          snprintf(reply,sizeof(reply),"VEL_TRACE,%lu,ROW,%lu,%lu,%lu,"
            "%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%s,%.5f\n",
            (unsigned long)seq,(unsigned long)velTraceRun,(unsigned long)ordinal,(unsigned long)row.at,
            l.target,l.raw,l.filtered,l.requested,l.applied,l.i2c,(int)l.coast,decision[(int)l.decision],l.integral,
            r.target,r.raw,r.filtered,r.requested,r.applied,r.i2c,(int)r.coast,decision[(int)r.decision],r.integral);
        }
      } else if (!strcmp(selector,"CAL_TRACE")) {
        if (calVel.armed()) {rejectCode="TRACE_REQUIRES_STOP";return false;}
        if (!traceIndex) {
          snprintf(reply,sizeof(reply),"CAL_TRACE,%lu,META,%lu,%u,%s,%lu,%d\n",(unsigned long)seq,
                   (unsigned long)calVel.seq,calVel.traceCount,calVel.rootFault,(unsigned long)calVel.faultMs,(int)calVel.stopAck);
        } else {
          uint32_t index=0;
          if (!parseRosUint32(traceIndex,index) || index>=calVel.traceCount) {rejectCode="TRACE_INDEX";return false;}
          const auto &e=calVel.history[index];
          const char *stage=e.stage==CalWheelStage::FEEDBACK?"FEEDBACK":e.stage==CalWheelStage::TRIM?"TRIM":
            e.stage==CalWheelStage::START?"START":"OFF";
          snprintf(reply,sizeof(reply),"CAL_TRACE,%lu,ROW,%lu,%lu,%s,%c,%s,%lu,%lu,%lu,%ld,%.5f,%d,%u,%d\n",
                   (unsigned long)seq,(unsigned long)calVel.seq,(unsigned long)index,e.event,e.side?'R':'L',stage,
                   (unsigned long)e.at,(unsigned long)e.ack,(unsigned long)(e.at-calVel.startedMs),
                   (long)e.delta,e.raw,e.pwm,e.timer,e.error);
        }
      } else if (!strcmp(selector,"CAL_VEL")) {
        const auto &l=calVel.wheel[0], &r=calVel.wheel[1];
        snprintf(reply,sizeof(reply),"CAL_VEL,%lu,%s,%lu,%d,%s,%.3f,%u,%d,%s,%.5f,%.5f,%d,%ld,%.5f,%d,%s,%.5f,%.5f,%d,%ld,%.5f,%d,%lu\n",
          (unsigned long)seq,calVel.stateName(),(unsigned long)calVel.sampleMs,(int)rosEStop,
          calVel.state==CalVelState::FAULT?calVel.rootFault:rosFault,rosVin,
          (unsigned)mkeLastError,(int)calVel.stopAck,
          l.stageName(),l.raw,l.filtered,l.pwm,(long)l.delta,l.integral,(int)l.coast,
          r.stageName(),r.raw,r.filtered,r.pwm,(long)r.delta,r.integral,(int)r.coast,
          (unsigned long)(uint32_t)(calVel.startedMs+calVel.sampleMs));
      } else if (!strcmp(selector,"BUILD")) {
        snprintf(reply,sizeof(reply),"BUILD,%lu,START_TRACE_V1_R_H40_CONTINUOUS_V2_RAM_PI_422,%s,%s,%lu\n",(unsigned long)seq,__DATE__,__TIME__,(unsigned long)rosBootId);
      } else if (!strcmp(selector,"START_TRACE")) {
        if(!rosEStop || rosMotionActive || bench.active || armed || motion.mode!=Mode::IDLE) {
          rejectCode="TRACE_REQUIRES_STOP";return false;
        }
        if(!traceIndex && startTrace.velTrial) {
          snprintf(reply,sizeof(reply),"START_TRACE,%lu,META,2,%lu,%s,%u,%lu,%d,%lu\n",(unsigned long)seq,
            (unsigned long)startTrace.seq,startTrace.kind(),startTrace.count,(unsigned long)(startTrace.total-startTrace.count),
            (int)startTrace.frozen,(unsigned long)startTrace.startedMs);
        } else if(!traceIndex) {
          snprintf(reply,sizeof(reply),"START_TRACE,%lu,META,1,%lu,%s,%u,%lu,%d\n",(unsigned long)seq,
            (unsigned long)startTrace.seq,startTrace.kind(),startTrace.count,
            (unsigned long)(startTrace.total-startTrace.count),(int)startTrace.frozen);
        } else {
          uint32_t index=0;
          if(!parseRosUint32(traceIndex,index) || index>=startTrace.count) {rejectCode="TRACE_INDEX";return false;}
          const auto &e=startTrace.rows[(startTrace.head+START_TRACE_CAPACITY-startTrace.count+index)%START_TRACE_CAPACITY];
          const int n=snprintf(reply,sizeof(reply),"START_TRACE,%lu,ROW,%lu,%lu,%lu,%s,%lu,%lu,%c,%u,%d,%lu,%d,%lu,%ld,%ld,%s,%s",
            (unsigned long)seq,(unsigned long)index,(unsigned long)e.ordinal,(unsigned long)startTrace.seq,startTrace.kind(),
            (unsigned long)e.sentMs,(unsigned long)e.ageMs,e.channel,e.mode,e.pwm,(unsigned long)e.duration,e.error,
            (unsigned long)e.sampledMs,(long)e.count,(long)e.delta,e.event,e.fault[0]?e.fault:"NONE");
          if (n<0 || (size_t)n>=sizeof(reply)-1) {rejectCode="TRACE_FORMAT";return false;}
          const int length=startTrace.velTrial
            ?snprintf(reply+n,sizeof(reply)-n,",%lu,%lu,%.5f,%.5f\n",(unsigned long)e.i2cDoneMs,
                      (unsigned long)e.sampleDtMs,e.rawMps,e.filteredMps)
            :snprintf(reply+n,sizeof(reply)-n,"\n");
          if (length<0 || (size_t)length>=sizeof(reply)-n) {rejectCode="TRACE_FORMAT";return false;}
        }
      } else if (!strcmp(selector,"HOLD39_DIAG") || !strcmp(selector,"TRIM38_DIAG")) {
        const bool trimDiag=!strcmp(selector,"TRIM38_DIAG");
        if (!rosEStop || rosMotionActive || bench.active || armed || motion.mode!=Mode::IDLE) {
          rejectCode="TRACE_REQUIRES_STOP";return false;
        }
        if ((trimDiag ? !bench.firstTrim38 || bench.side!=1 : bench.holdPwm!=39) || !bench.hold39.stopCaptured) {
          rejectCode=trimDiag?"NO_TRIM38_DIAG":"NO_HOLD39_DIAG";return false;
        }
        const auto &d=bench.hold39;
        snprintf(reply,sizeof(reply),"%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%d,%lu,%lu,%d\n",
          selector,(unsigned long)seq,(unsigned long)d.seq,(unsigned long)d.bOk,
          (unsigned long)d.aFailures,(unsigned long)d.bFailures,(unsigned long)d.maxGapMs,
          (unsigned long)d.maxWriteMs,(unsigned long)d.minTimerMs,(unsigned long)d.lastTimerMs,
          (unsigned long)d.lastOkSendMs,(unsigned long)d.lastOkMs,(unsigned long)d.gapOverrunMs,
          (unsigned long)d.stopSendMs[0],(unsigned long)d.stopReturnMs[0],d.stopError[0],
          (unsigned long)d.stopSendMs[1],(unsigned long)d.stopReturnMs[1],d.stopError[1]);
      } else if (!strcmp(selector,"BENCH_PROFILE") || !strcmp(selector,"BENCH_PROFILE_LONG") ||
                 !strcmp(selector,"BENCH_SYSID") || !strcmp(selector,"BENCH_SYSID_3S") ||
                 !strcmp(selector,"BENCH_PROFILE_LONG38") || !strcmp(selector,"BENCH_PROFILE_L35_LONG") || !strcmp(selector,"BENCH_PWM3839") ||
                 !strcmp(selector,"BENCH_TRIM38_FIRST") || !strcmp(selector,"BENCH_L60_TRIM38_FIRST") ||
                 !strcmp(selector,"LEFT_PI_TRIAL") || !strcmp(selector,"RIGHT_PI_TRIAL")) {
        const bool rightVelFrame=!strcmp(selector,"RIGHT_PI_TRIAL");
        const bool velFrame=rightVelFrame || !strcmp(selector,"LEFT_PI_TRIAL");
        const bool longFrame=!velFrame && strcmp(selector,"BENCH_PROFILE")!=0;
        const bool leftHold35Frame=!strcmp(selector,"BENCH_PROFILE_L35_LONG");
        const bool leftTrimFrame=!strcmp(selector,"BENCH_L60_TRIM38_FIRST");
        const bool firstTrimFrame=leftTrimFrame || !strcmp(selector,"BENCH_TRIM38_FIRST");
        const bool controlFrame=firstTrimFrame || !strcmp(selector,"BENCH_PWM3839");
        const bool sysid3sFrame=!strcmp(selector,"BENCH_SYSID_3S");
        const bool sysidFrame=sysid3sFrame || !strcmp(selector,"BENCH_SYSID");
        const bool frameMatches=sysidFrame?(bench.sysid && bench.sysid3s==sysid3sFrame):!bench.sysid && (velFrame ? (bench.velTrial && bench.side==(rightVelFrame?1:0)) : !bench.velTrial && longFrame==bench.longHold &&
          controlFrame==bench.pwmControl && firstTrimFrame==bench.firstTrim38 &&
          (!firstTrimFrame || bench.side==(leftTrimFrame?0:1)) &&
          (!longFrame || controlFrame || (leftHold35Frame==(bench.side==0) &&
           (!strcmp(selector,"BENCH_PROFILE_LONG38"))==(bench.holdPwm==38))));
        if (bench.startHold && bench.active && fromUsb==usbBenchOwner && frameMatches && !velFrame)
          renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS");
        const int n=snprintf(reply,sizeof(reply),"%s,%lu,%s,%s,%lu,%lu,%d,%ld,%ld,%lu,%.5f,%.5f,%.3f,%s,%d,%u,%lu",
          selector,(unsigned long)seq,bench.startHold && frameMatches?bench.state:"IDLE",bench.sampleHold?(bench.holdPwm==0?"STOP_REF":"HOLD"):"START",
          (unsigned long)bench.elapsedMs,(unsigned long)(bench.sampleHold?bench.elapsedMs-bench.holdStartMs:bench.elapsedMs),
          bench.samplePwm,(long)bench.ticks,(long)bench.benchDelta,(unsigned long)bench.benchDtMs,
          bench.lastMps,bench.benchFilteredMps,bench.vin,rosFault,(int)rosEStop,(unsigned)mkeLastError,
          (unsigned long)bench.holdStartMs);
        if (n<0 || (size_t)n>=sizeof(reply)) return false;
        if (longFrame) {
          const int extra=snprintf(reply+n,sizeof(reply)-n,",%lu,%lu,%lu,%lu",
            (unsigned long)bench.sampleFrom,(unsigned long)bench.sampleAt,
            (unsigned long)bench.sampleCoverageFrom,(unsigned long)bench.sampleCoverageUntil);
          if (extra<0 || (size_t)extra>=sizeof(reply)-n) return false;
          if (controlFrame) {
            const auto &d=bench.hold39;
            const int size=snprintf(reply+n+extra,sizeof(reply)-n-extra,",%.3f,%.5f,%lu,%lu,%lu,%lu,%lu\n",
              PWM_CONTROL_TARGET,PWM_CONTROL_TARGET-bench.benchFilteredMps,
              (unsigned long)bench.sampleSwitches,(unsigned long)d.bOk,(unsigned long)d.maxGapMs,
              (unsigned long)d.maxWriteMs,(unsigned long)d.lastTimerMs);
            if (size<0 || (size_t)size>=sizeof(reply)-n-extra) return false;
          } else snprintf(reply+n+extra,sizeof(reply)-n-extra,"\n");
        } else if (velFrame) {
          const int extra=snprintf(reply+n,sizeof(reply)-n,",%.5f,%d\n",bench.piIntegralPwm,(int)bench.piCoasting);
          if (extra<0 || (size_t)extra>=sizeof(reply)-n) return false;
        } else snprintf(reply+n,sizeof(reply)-n,"\n");
      } else if (!strcmp(selector,"ENC_EDGE_COUNTS")) {
        serviceEncoderCapture();
        if (encCapture.active) {rejectCode="ENC_CAPTURE_BUSY";return false;}
        const bool counted=encCapture.edgeMode!=EncoderEdgeMode::OFF;
        const char *modes[]={"NONE","BOTH","RISE","FALL"};
        const auto &a=encCapture.edgeCounts[0], &b=encCapture.edgeCounts[1];
        snprintf(reply,sizeof(reply),"ENC_EDGE_COUNTS,%lu,1,%lu,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%d,%d\n",
          (unsigned long)seq,(unsigned long)(counted?encCapture.run:0),modes[(uint8_t)encCapture.edgeMode],
          (unsigned long)(counted?b.irq[0]-a.irq[0]:0),(unsigned long)(counted?b.irq[1]-a.irq[1]:0),
          (unsigned long)(counted?b.valid-a.valid:0),(unsigned long)(counted?b.invalid-a.invalid:0),
          (unsigned long)(counted?b.same-a.same:0),
          (unsigned long)(counted?uint32_t(b.hardware[0])-uint32_t(a.hardware[0]):0),
          (unsigned long)(counted?uint32_t(b.hardware[1])-uint32_t(a.hardware[1]):0),
          counted?(a.error[0]?a.error[0]:b.error[0]):0,counted?(a.error[1]?a.error[1]:b.error[1]):0);
      } else if (!strcmp(selector,"ENC_CAPTURE")) {
        serviceEncoderCapture();
        if (!traceIndex) {
          const bool frozen=encCapture.run && !encCapture.active;
          snprintf(reply,sizeof(reply),"ENC_CAPTURE,%lu,META,1,%lu,%s,%c,%lu,%lu,%lu,%u,%u,%lu,%lu,%ld,%ld,%ld,%ld,%d,%d,%d\n",
            (unsigned long)seq,(unsigned long)encCapture.run,encCapture.state,encCapture.run?(encCapture.right?'R':'L'):'-',
            (unsigned long)encCapture.durationMs,(unsigned long)encCapture.elapsedUs,(unsigned long)encCapture.clockHz,
            (unsigned)encCapture.ab[0],(unsigned)(frozen?encCapture.ab[1]:0),
            (unsigned long)(frozen?encCapture.count:0),(unsigned long)(frozen?encCapture.dropped:0),
            (long)encCapture.isrTicks[0],(long)(frozen?encCapture.isrTicks[1]:0),
            (long)encCapture.pcntTicks[0],(long)(frozen?encCapture.pcntTicks[1]:0),
            encCapture.pcntError[0],frozen?encCapture.pcntError[1]:0,encCapture.driverError);
        } else {
          uint32_t index=0;
          rejectCode="ENC_CAPTURE_TRACE_STATE";
          if (encCapture.active || !encoderCaptureStopped() || !parseRosUint32(traceIndex,index) || index>=encCapture.count)
            return false;
          int used=snprintf(reply,sizeof(reply),"ENC_CAPTURE,%lu,ROW,%lu,%lu",(unsigned long)seq,
                            (unsigned long)encCapture.run,(unsigned long)index);
          const uint32_t end=std::min(index+ENC_CAPTURE_BLOCK,encCapture.count);
          for (;index<end;++index) {
            const auto &edge=encCapture.edges[index];
            const int n=snprintf(reply+used,sizeof(reply)-used,",%lu,%u,%u",(unsigned long)edge.ticks,
                                 (unsigned)edge.channel,(unsigned)edge.level);
            if (n<0 || (size_t)n>=sizeof(reply)-used-1) return false;
            used+=n;
          }
          snprintf(reply+used,sizeof(reply)-used,"\n");
        }
      } else if (!strcmp(selector,"ENC_R_DIAG") || !strcmp(selector,"ENC_L_DIAG") ||
                 !strcmp(selector,"ENC_R_AB") || !strcmp(selector,"ENC_L_AB")) {
        const bool right=selector[4]=='R';
        EncoderSnapshot snapshot;
        encoderDiagnostics(right,snapshot);
        const auto &edges=snapshot.edges;
        const int n=snprintf(reply,sizeof(reply),"%s,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%lu",
          selector,(unsigned long)seq,(unsigned long)edges.irq[0],(unsigned long)edges.irq[1],
          (unsigned long)edges.valid,(unsigned long)edges.invalid,(unsigned long)edges.same,
          (long)snapshot.ticks,(unsigned long)millis());
        if (n<0 || (size_t)n>=sizeof(reply)-1) return false;
        if (selector[6]=='A') {
          int pcntTicks=0;
          const auto pcntError=getEncoderPcnt(right,pcntTicks);
          char matrix[16*8+1];
          for (int i=0;i<16;++i) snprintf(matrix+i*8,9,"%08lx",(unsigned long)edges.transition[i]);
          const int extra=snprintf(reply+n,sizeof(reply)-n,",%u,%ld,%d,%s\n",
            (unsigned)snapshot.ab,(long)pcntError,pcntTicks,matrix);
          if (extra<0 || (size_t)extra>=sizeof(reply)-n) return false;
        } else snprintf(reply+n,sizeof(reply)-n,"\n");
      } else if (!strcmp(selector,"BENCH_TRACE")) {
        snprintf(reply,sizeof(reply),"BENCH_TRACE,%lu,%c,%d,%ld,%ld,%lu,%.5f,%.5f,%.5f,%.5f,%s,%d,%d,%d,%u\n",
          (unsigned long)seq,bench.side==0?'L':bench.side==1?'R':'-',bench.pwm,
          (long)bench.ticks,(long)bench.benchDelta,(unsigned long)bench.benchDtMs,
          bench.lastMps,bench.benchFilteredMps,bench.maxMps,ROS2_BENCH_MAX_SPEED_MPS,
          rosFault,mkeLastPwm[0],mkeLastPwm[1],(int)stopSent,(unsigned)stopError);
      } else if (!strcmp(selector,"DIAG")) {
        snprintf(reply,sizeof(reply),"DIAG,%lu,%lu,%s,%d,%d,%d,%s,%d,%u,%lu,%lu\n",
          (unsigned long)seq,(unsigned long)lastRejectSeq,lastRejectCode,(int)rosEStop,
          (int)rosMotionActive,(int)bench.active,rosFault,(int)stopSent,(unsigned)stopError,
          (unsigned long)replyDrops,(unsigned long)replyTimeouts);
      } else if (!strcmp(selector, "VIN")) {
        // Keep this read's result/error local; TEL and motion safety state are unchanged.
        const float vin = motor.getVin() / 1000.0f;
        const uint8_t error = motor.lastError();
        const bool valid = !error && isfinite(vin) && vin >= 8.0f && vin <= 12.9f;
        snprintf(reply, sizeof(reply), "VIN,%lu,%.3f,%d,%u\n",
          (unsigned long)seq, vin, (int)valid, (unsigned int)error);
      } else if (!strcmp(selector, "PID_TRACE")) {
        if (!fromUsb) return true;
        captureUsbPidSample(); // Read-only: trace alone must not refresh the USB watchdog.
        snprintf(reply, sizeof(reply),
          "PID_TRACE,%lu,%s,%ld,%ld,%ld,%ld,%ld,%ld,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%d,%d,%lu,%.5f,%d,%u,%u\n",
          (unsigned long)seq, bench.closedLoop ? (bench.side == 0 ? "LEFT" : "RIGHT") : "-",
          (long)bench.rawL, (long)bench.rawR, (long)bench.rawTotal, (long)bench.sourceDelta,
          (long)bench.encoderDelta, (long)bench.lastDelta, bench.sourceMps, bench.encoderMps,
          bench.rawMps, bench.lastMps, bench.pwm, bench.sentPwm[0], bench.sentPwm[1],
          bench.encoderSign, bench.pidSign, bench.motorSign, (unsigned long)bench.sampleMs,
          bench.referenceMps, (int)bench.coasting, bench.sentError[0], bench.sentError[1]);
      } else if (!strcmp(selector, "PID_TEST")) {
        if (!fromUsb) return true;
        if (bench.active && bench.closedLoop && usbBenchOwner)
          renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS");
        captureUsbPidSample();
        snprintf(reply, sizeof(reply),
          "PID_TEST,%lu,%s,%s,%.4f,%.5f,%.5f,%d,%ld,%ld,%lu,%lu,%.3f,%u,%s,%d,%s\n",
          (unsigned long)seq, bench.closedLoop ? bench.state : "IDLE",
          bench.closedLoop ? (bench.side == 0 ? "LEFT" : "RIGHT") : "-",
          bench.closedLoop ? bench.targetMps : USB_PID_TARGET_MPS,
          bench.closedLoop ? bench.lastMps : 0, bench.closedLoop ? bench.rawMps : 0,
          bench.closedLoop ? bench.pwm : 0, (long)(bench.closedLoop ? bench.lastDelta : 0),
          (long)(bench.closedLoop ? bench.ticks : 0), (unsigned long)(bench.closedLoop ? bench.elapsedMs : 0),
          (unsigned long)USB_PID_TEST_MS, rosVin, bench.closedLoop ? bench.i2cError : mkeLastError,
          bench.closedLoop && bench.stopConfirmed ? "STOP_ACK" : "UNCONFIRMED", (int)rosEStop, rosFault);
      } else if (!strcmp(selector, "MOTOR_DIAG")) {
        if (!fromUsb) return true; // Keep new diagnostic frames off the Pi UART.
        if (bench.active && bench.directB) renewHeartbeat(bench.lastUsbMs,"MOTOR_DIAG_USB_TIMEOUT");
        snprintf(reply, sizeof(reply),
          "MOTOR_DIAG,%lu,%s,B,%s,%d,%lu,%lu,%ld,%.5f,%.3f,%u,%s,%d,%s\n",
          (unsigned long)seq, bench.directB ? bench.state : "IDLE",
          bench.directB ? (bench.cw ? "CW" : "CCW") : "-",
          bench.directB ? bench.pwm : 0, (unsigned long)(bench.directB ? bench.requestedMs : 0),
          (unsigned long)(bench.directB ? bench.elapsedMs : 0), (long)(bench.directB ? bench.ticks : 0),
          bench.directB ? bench.maxMps : 0, bench.directB ? bench.vin : rosVin,
          bench.directB ? bench.i2cError : mkeLastError,
          bench.directB && bench.stopConfirmed ? "STOP_ACK" : "UNCONFIRMED",
          (int)rosEStop, rosFault);
      } else if (!strcmp(selector, "TEL")) {
        snprintf(reply, sizeof(reply),
          "TEL,%lu,%.5f,%.5f,%.5f,%.5f,%d,%d,%ld,%ld,%d,%s,%.3f,%u,%lu,%.5f,%.5f\n",
          (unsigned long)seq, rosLeftMps, rosRightMps, pidMeasuredMps[0], pidMeasuredMps[1],
          pidOutput[0], pidOutput[1], (long)pidDelta[0], (long)pidDelta[1],
          (int)rosEStop, rosFault, rosVin, mkeLastError, (unsigned long)millis(),
          pidRawMps[0], pidRawMps[1]);
      } else if (!strcmp(selector, "BENCH")) {
        if (bench.active && !bench.directB && !bench.closedLoop && !bench.velTrial && fromUsb == usbBenchOwner)
          renewHeartbeat(rosLastVelocityMs,"CMD_TIMEOUT_500MS");
        const float mean = bench.elapsedMs > 0 && bench.side >= 0 ?
          bench.ticks * metresPerTick(bench.side, wheelDiameterM) / (bench.elapsedMs * 0.001f) : 0.0f;
        snprintf(reply, sizeof(reply),
          "BENCH,%lu,%s,%c,%d,%lu,%lu,%ld,%.5f,%.5f,%.3f,%d,%s\n",
          (unsigned long)seq, bench.state, bench.side == 0 ? 'L' :
          bench.side == 1 ? 'R' : '-', bench.pwm,
          (unsigned long)bench.requestedMs, (unsigned long)bench.elapsedMs,
          (long)bench.ticks, mean, bench.maxMps, bench.vin,
          (int)rosEStop, rosFault);
      } else if (!strcmp(selector, "FW")) {
        snprintf(reply, sizeof(reply), "FW,%lu,V2_1_BENCH,%d,%lu,MOTOR_DIAG,PID_TEST,PID_TARGET,PID_TRACE,PWM210,START_HOLD,START_HOLD40,START_HOLD35,START_STOP_REF,LEFT_P_ONLY010,RIGHT_P_ONLY010,RIGHT_START60_HOLD45,RIGHT_START60_STOP_REF,RIGHT_P_ONLY_START60_010,R_H40V2,R_H39\n",
          (unsigned long)seq, (int)rosEStop,
          (unsigned long)ROS2_STALL_STARTUP_GUARD_MS);
      } else if (!strcmp(selector, "PID")) {
        const auto &l = control.wheel[0]; const auto &r = control.wheel[1];
        snprintf(reply, sizeof(reply),
          "PID,%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f\n",
          (unsigned long)seq, l.kp, l.ki, l.kd, l.minimum, l.maximum, l.kv,
          r.kp, r.ki, r.kd, r.minimum, r.maximum, r.kv, control.filterMs, control.slew);
      } else return false;
      queueRosReply(reply);
      return true;
    }
    // GET is safe while active but a direct serial client should be used only at rest.
    char reply[256];
    snprintf(reply, sizeof(reply),
      "STAT,%lu,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%s\n",
      (unsigned long)seq, MEAN_WHEEL_CPR, wheelDiameterM, wheelTrackM,
      motorASign, motorBSign, encLSign, encRSign,
      pidLeftSign, pidRightSign, pidKp, pidKi, pidKd,
      pidMinPwm, pidMaxPwm, (int)imuOK, (int)rosEStop, rosFault);
    queueRosReply(reply);
    return true;
  }
  return false;
}

bool handleRosLine(char *line, CommandPort source) {
  char original[96]; snprintf(original,sizeof(original),"%s",line?line:"");
  rejectCode="FORMAT";
  char previousFault[60]; snprintf(previousFault,sizeof(previousFault),"%s",rosFault);
  bool accepted=executeRosLine(line,source);
  const char *releaseMode=strstr(original,",0,PROD");
  const char *ramRelease=strstr(original,",0,PI");
  const bool releaseRequested=!strncmp(original,"ESTOP,",6) &&
    (!strcmp(strrchr(original,','),",0") || (releaseMode && !strcmp(releaseMode,",0,PROD")) ||
     (ramRelease && (!strcmp(ramRelease,",0,PI08") || !strcmp(ramRelease,",0,PI10"))));
  if (accepted && (!strcmp(previousFault,rosFault) || !strcmp(rosFault,"NONE")) &&
      !(releaseRequested && rosEStop)) return true;
  if (accepted) rejectCode=strcmp(rosFault,"NONE")?rosFault:"OWNER_OR_ESTOP_STATE";
  uint32_t seq=0;
  char *first=strchr(original,',');
  if (first) { char *end=strchr(first+1,','); if(end)*end=0; parseRosUint32(first+1,seq); }
  lastRejectSeq=seq; snprintf(lastRejectCode,sizeof(lastRejectCode),"%s",rejectCode);
  if (!accepted && strncmp(original,"GET,",4) && strncmp(original,"ENC_CAPTURE,",12) && strncmp(original,"OTA,",4) &&
      (rosMotionActive || bench.active || calVel.armed() || ramPi.enabled || ground.owns() || floorProbe.owns()) &&
      (source==CommandPort::PiUart || usbBenchOwner))
    rosFaultStop("PROTOCOL_WHILE_ACTIVE");
  char reply[100]; snprintf(reply,sizeof(reply),"NACK,%lu,%s\n",(unsigned long)seq,lastRejectCode);
  commandPort=source; queueRosReply(reply);
  return accepted;
}

bool rosLineHasCommandPrefix() {
  const char *prefixes[] = {"VEL,", "CAL_VEL,", "STOP,", "ESTOP,", "BENCH,", "GET,", "CFG,", "USB,", "MOTOR_DIAG,", "PID_TEST,", "FAULT_ACK,","GROUND_TEST,","FLOOR_PROBE_V1,","FLOOR_PROBE_V2,","ENC_CAPTURE,","OTA,"};
  for (const char *prefix : prefixes) {
    const size_t length = strlen(prefix);
    const size_t compared = rosLineUsed < length ? rosLineUsed : length;
    if (compared && !strncmp(rosLine, prefix, compared)) return true;
  }
  return false;
}

void pollRosSerial() {
  // Never let incomplete UART lines stall the motor watchdog.
  const uint32_t now = millis();
  bool tolerateNoise = usbBenchOwner || (rosEStop && !rosMotionActive && !bench.active && !ground.owns() && !floorProbe.owns());
  if ((rosLineUsed || rosDiscardLine) &&
      (now - rosLineLastByteMs >= ROS2_LINE_IDLE_MS || now - rosLineStartedMs >= ROS2_LINE_MAX_MS)) {
    rosLineUsed = 0;
    rosDiscardLine = false;
    if (!tolerateNoise) rosFaultStop("UART_PARTIAL_TIMEOUT");
  }
  for (unsigned i = 0; i < 256 && Serial1.available(); ++i) {
    tolerateNoise = usbBenchOwner || (rosEStop && !rosMotionActive && !bench.active && !ground.owns() && !floorProbe.owns());
    const char ch = static_cast<char>(Serial1.read());
    rosLineLastByteMs = now;
    if (ch == '\n') {
      if (!rosDiscardLine && rosLineUsed) {
        rosLine[rosLineUsed] = '\0';
        handleRosLine(rosLine, CommandPort::PiUart);
      }
      rosLineUsed = 0;
      rosDiscardLine = false;
    } else if (ch == '\r') {
      continue;
    } else if (rosDiscardLine) {
      continue;
    } else if ((ch < ' ' || ch > '~') && tolerateNoise) {
      rosLineUsed = 0; // Disconnected RX noise cannot create a persistent command fragment.
    } else if (ch != '\0' && rosLineUsed < sizeof(rosLine) - 1) {
      if (!rosLineUsed) rosLineStartedMs = now;
      rosLine[rosLineUsed++] = ch;
      if (tolerateNoise && !rosLineHasCommandPrefix()) rosLineUsed = 0;
    } else {
      rosLineUsed = 0;
      rosDiscardLine = true;
      snprintf(lastRejectCode,sizeof(lastRejectCode),"UART_LINE_OVERFLOW"); lastRejectSeq=0;
      if (rosMotionActive || bench.active || calVel.armed() || ground.owns() || floorProbe.owns()) rosFaultStop("UART_LINE_OVERFLOW");
      commandPort=CommandPort::PiUart; queueRosReply("NACK,0,UART_LINE_OVERFLOW\n");
    }
  }
}

// Non-blocking USB CDC/Serial input: supports the same GET/BENCH packets as Pi,
// but only after USB,seq,TAKE; USB does not accept VEL or configuration writes.
void pollUsbSerial() {
  for (unsigned i = 0; i < 128 && Serial.available(); ++i) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n') {
      if (!usbDiscardLine && usbLineUsed) {
        usbLine[usbLineUsed] = '\0';
        handleRosLine(usbLine, CommandPort::UsbConsole);
      }
      usbLineUsed = 0;
      usbDiscardLine = false;
    } else if (ch == '\r' || usbDiscardLine) {
      continue;
    } else if (ch != '\0' && usbLineUsed < sizeof(usbLine) - 1) {
      usbLine[usbLineUsed++] = ch;
    } else {
      usbLineUsed = 0;
      usbDiscardLine = true;
      if (usbBenchOwner) rosFaultStop("USB_LINE_OVERFLOW");
      else Serial.println("[USB] LINE_OVERFLOW");
    }
  }
}

void serviceRosTx() {
  checkReplyTimeout(CommandPort::PiUart);
  const uint32_t now = millis();
  if (rosPacketSent >= rosPacketLength) {
    rosPacketSent = rosPacketLength = 0;
    if ((uint32_t)(now - rosLastEncoderMs) >= ROS2_ENCODER_PERIOD_MS) {
      rosLastEncoderMs = now;
      int32_t rawLeft = 0, rawRight = 0;
      counts(rawLeft, rawRight);
      const int32_t left = (int32_t)((uint32_t)rawLeft * (uint32_t)encLSign);
      const int32_t right = (int32_t)((uint32_t)rawRight * (uint32_t)encRSign);
      const int len = snprintf(rosPacket, sizeof(rosPacket),
        "ENC,%lu,%lu,%ld,%ld,%lu\n",
        (unsigned long)rosBootId, (unsigned long)(++rosEncoderSeq),
        (long)left, (long)right, (unsigned long)now);
      if (len > 0 && len < (int)sizeof(rosPacket)) rosPacketLength = (size_t)len;
    } else if (rosReplyQueued) {
      const size_t len = strlen(rosPendingReply);
      if (len < sizeof(rosPacket)) {
        memcpy(rosPacket, rosPendingReply, len);
        rosPacketLength = len;
      }
      promoteReply(piBacklog,rosPendingReply,rosReplyQueued);
    } else if (imuStreamEnabled &&
               (uint32_t)(now - rosLastImuMs) >= ROS2_IMU_PERIOD_MS) {
      rosLastImuMs = now;
      ImuRaw s;
      if (imuOK && readImu(s)) {
        lastImuOK = now;
        const int len = snprintf(rosPacket, sizeof(rosPacket),
          "IMU,%lu,%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%lu\n",
          (unsigned long)rosBootId, (unsigned long)(++rosImuSeq),
          s.ax * G_MPS2, s.ay * G_MPS2, s.az * G_MPS2,
          s.gx * DEG_TO_RAD_F, s.gy * DEG_TO_RAD_F,
          (s.gz - biasZ) * yawSign * DEG_TO_RAD_F, (unsigned long)now);
        if (len > 0 && len < (int)sizeof(rosPacket)) rosPacketLength = (size_t)len;
      } else imuErrors++;
    } else if (motStreamEnabled &&
               (uint32_t)(now - rosLastMotMs) >= ROS2_MOT_PERIOD_MS) {
      rosLastMotMs = now;
      const int len = snprintf(rosPacket, sizeof(rosPacket),
        "MOT,%lu,%lu,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%lu\n",
        (unsigned long)rosBootId, (unsigned long)(++rosMotSeq),
        rosLeftMps, rosRightMps, pidMeasuredMps[0], pidMeasuredMps[1],
        pidOutput[0], pidOutput[1], (int)rosEStop, (unsigned long)now);
      if (len > 0 && len < (int)sizeof(rosPacket)) rosPacketLength = (size_t)len;
    }
  }
  const int available = Serial1.availableForWrite();
  if (available > 0 && rosPacketSent < rosPacketLength) {
    const size_t remain = rosPacketLength - rosPacketSent;
    const size_t n = remain < (size_t)available ? remain : (size_t)available;
    rosPacketSent += Serial1.write((const uint8_t *)(rosPacket + rosPacketSent), n);
  }
}
