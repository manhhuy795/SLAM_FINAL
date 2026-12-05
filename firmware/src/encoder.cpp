#include "firmware_state.h"
#include "encoder.h"
#include "control.h"

#include <driver/gpio.h>
#include <driver/mcpwm_cap.h>
#include <driver/pulse_cnt.h>
#include <soc/gpio_reg.h>

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE encCaptureMux = portMUX_INITIALIZER_UNLOCKED;
EncoderCapture encCapture;
volatile int32_t countL = 0, countR = 0;
volatile uint8_t abL = 0, abR = 0;
volatile EncoderEdges encoderEdges[2];
DRAM_ATTR const int8_t QUAD[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
uint8_t IRAM_ATTR encoderAB(uint32_t inputs, int pinA, int pinB) {
  return (((inputs >> pinA) & 1u) << 1) | ((inputs >> pinB) & 1u);
}
void IRAM_ATTR encoderEdge(bool right, bool channelB) {
  portENTER_CRITICAL_ISR(&encMux);
  const uint32_t inputs=REG_READ(GPIO_IN_REG); // Both phases are in the low GPIO bank.
  const uint8_t ab=right?encoderAB(inputs,PIN_RA,PIN_RB):encoderAB(inputs,PIN_LA,PIN_LB);
  auto &previous=right?abR:abL;
  const uint8_t transition=(previous << 2) | ab;
  auto &edges=encoderEdges[right];
  edges.irq[channelB]=edges.irq[channelB]+1;
  edges.transition[transition]=edges.transition[transition]+1;
  const int8_t step=QUAD[transition];
  if (step) {
    edges.valid=edges.valid+1;
    auto &ticks=right?countR:countL;
    ticks=static_cast<int32_t>(static_cast<uint32_t>(ticks)+static_cast<uint32_t>(step));
  } else if (previous==ab) edges.same=edges.same+1;
  else edges.invalid=edges.invalid+1;
  previous=ab;
  portEXIT_CRITICAL_ISR(&encMux);
}
void IRAM_ATTR encoderL6() { encoderEdge(false,false); }
void IRAM_ATTR encoderL7() { encoderEdge(false,true); }
void IRAM_ATTR encoderR4() { encoderEdge(true,false); }
void IRAM_ATTR encoderR5() { encoderEdge(true,true); }

void encoderDiagnostics(bool right, EncoderSnapshot &snapshot) {
  portENTER_CRITICAL(&encMux);
  const auto &edges=encoderEdges[right];
  snapshot.edges.irq[0]=edges.irq[0];snapshot.edges.irq[1]=edges.irq[1];
  snapshot.edges.valid=edges.valid;snapshot.edges.invalid=edges.invalid;snapshot.edges.same=edges.same;
  for (int i=0;i<16;++i) snapshot.edges.transition[i]=edges.transition[i];
  snapshot.ticks=right?countR:countL;
  snapshot.ab=right?abR:abL;
  portEXIT_CRITICAL(&encMux);
}
void counts(int32_t &l, int32_t &r) {
  portENTER_CRITICAL(&encMux);
  l = countL; r = countR;
  portEXIT_CRITICAL(&encMux);
}
void encoderActivity(uint32_t &l, uint32_t &r) {
  portENTER_CRITICAL(&encMux);
  l = encoderEdges[0].valid; r = encoderEdges[1].valid;
  portEXIT_CRITICAL(&encMux);
}
void zeroPose() {
  portENTER_CRITICAL(&encMux);
  countL = 0;
  countR = 0;
  const uint32_t inputs=REG_READ(GPIO_IN_REG);
  abL=encoderAB(inputs,PIN_LA,PIN_LB);
  abR=encoderAB(inputs,PIN_RA,PIN_RB);
  portEXIT_CRITICAL(&encMux);
  prevL = prevR = 0;
  xM = yM = yawRad = unwrappedYaw = 0;
  lastOdom = 0;
}

pcnt_unit_handle_t encoderPcnt[2]{};
esp_err_t encoderPcntError[2]={ESP_ERR_INVALID_STATE,ESP_ERR_INVALID_STATE};

void initEncoderPcnt(bool right, int pinA, int pinB) {
  constexpr int low=-32768, high=32767;
  pcnt_unit_config_t unitConfig{};
  unitConfig.low_limit=low;unitConfig.high_limit=high;unitConfig.flags.accum_count=1;
  pcnt_unit_handle_t unit=nullptr;
  pcnt_channel_handle_t a=nullptr,b=nullptr;
  pcnt_chan_config_t channelA{},channelB{};
  channelA.edge_gpio_num=pinA;channelA.level_gpio_num=pinB;
  channelB.edge_gpio_num=pinB;channelB.level_gpio_num=pinA;
  auto &error=encoderPcntError[right];
  if ((error=pcnt_new_unit(&unitConfig,&unit))==ESP_OK &&
      (error=pcnt_new_channel(unit,&channelA,&a))==ESP_OK &&
      (error=pcnt_new_channel(unit,&channelB,&b))==ESP_OK &&
      // Match QUAD: 00 -> 10 -> 11 -> 01 -> 00 counts positive.
      (error=pcnt_channel_set_edge_action(a,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_DECREASE))==ESP_OK &&
      (error=pcnt_channel_set_edge_action(b,PCNT_CHANNEL_EDGE_ACTION_DECREASE,PCNT_CHANNEL_EDGE_ACTION_INCREASE))==ESP_OK &&
      (error=pcnt_channel_set_level_action(a,PCNT_CHANNEL_LEVEL_ACTION_INVERSE,PCNT_CHANNEL_LEVEL_ACTION_KEEP))==ESP_OK &&
      (error=pcnt_channel_set_level_action(b,PCNT_CHANNEL_LEVEL_ACTION_INVERSE,PCNT_CHANNEL_LEVEL_ACTION_KEEP))==ESP_OK &&
      (error=pcnt_unit_add_watch_point(unit,low))==ESP_OK &&
      (error=pcnt_unit_add_watch_point(unit,high))==ESP_OK &&
      (error=pcnt_unit_enable(unit))==ESP_OK) {
    if ((error=pcnt_unit_clear_count(unit))==ESP_OK && (error=pcnt_unit_start(unit))==ESP_OK) {
      encoderPcnt[right]=unit;
      return;
    }
    pcnt_unit_disable(unit);
  }
  if (b) pcnt_del_channel(b);
  if (a) pcnt_del_channel(a);
  if (unit) pcnt_del_unit(unit);
}

esp_err_t getEncoderPcnt(bool right, int &ticks) {
  if (!encoderPcnt[right]) return encoderPcntError[right];
  return pcnt_unit_get_count(encoderPcnt[right],&ticks);
}

struct EncoderEdgeCounter {
  pcnt_unit_handle_t unit=nullptr;
  pcnt_channel_handle_t channel=nullptr;
  bool enabled=false, running=false;
} encoderEdgeCounters[2];
int encoderEdgeCounterError=ESP_ERR_INVALID_STATE;

void initEncoderEdgeCounters() {
  // The other two PCNT units already serve LEFT/RIGHT quadrature.
  constexpr int limit=32767;
  pcnt_unit_config_t unit{};
  unit.low_limit=-limit;unit.high_limit=limit;unit.flags.accum_count=1;
  const int pins[]={PIN_RA,PIN_RB};
  auto &error=encoderEdgeCounterError;
  for (int i=0;i<2;++i) {
    auto &counter=encoderEdgeCounters[i];
    pcnt_chan_config_t channel{};
    channel.edge_gpio_num=pins[i];channel.level_gpio_num=-1;
    if ((error=pcnt_new_unit(&unit,&counter.unit)) ||
        (error=pcnt_new_channel(counter.unit,&channel,&counter.channel)) ||
        (error=pcnt_unit_add_watch_point(counter.unit,limit))) break;
  }
  if (error) for (auto &counter : encoderEdgeCounters) {
    if (counter.channel) pcnt_del_channel(counter.channel);
    if (counter.unit) pcnt_del_unit(counter.unit);
  }
}

int stopEncoderEdgeCounters() {
  int error=0;
  for (auto &counter : encoderEdgeCounters) {
    const int stop=counter.running?pcnt_unit_stop(counter.unit):0;
    const int disable=counter.enabled?pcnt_unit_disable(counter.unit):0;
    if (!stop) counter.running=false;
    if (!disable) counter.enabled=false;
    if (!error) error=stop?stop:disable;
  }
  if (error) encoderEdgeCounterError=error;
  return error;
}

int startEncoderEdgeCounters(EncoderEdgeMode mode) {
  if (encoderEdgeCounterError) return encoderEdgeCounterError;
  const auto rising=mode==EncoderEdgeMode::FALL?PCNT_CHANNEL_EDGE_ACTION_HOLD:PCNT_CHANNEL_EDGE_ACTION_INCREASE;
  const auto falling=mode==EncoderEdgeMode::RISE?PCNT_CHANNEL_EDGE_ACTION_HOLD:PCNT_CHANNEL_EDGE_ACTION_INCREASE;
  int error=0;
  for (auto &counter : encoderEdgeCounters) {
    if ((error=pcnt_channel_set_edge_action(counter.channel,rising,falling)) ||
        (error=pcnt_unit_enable(counter.unit))) break;
    counter.enabled=true;
    if ((error=pcnt_unit_clear_count(counter.unit)) || (error=pcnt_unit_start(counter.unit))) break;
    counter.running=true;
  }
  if (error) stopEncoderEdgeCounters();
  return error;
}

int getEncoderEdgeCount(unsigned pin, int &count) {
  return pcnt_unit_get_count(encoderEdgeCounters[pin].unit,&count);
}

void IRAM_ATTR recordEncoderCapture(bool right, uint8_t channel, bool high, uint32_t ticks) {
  portENTER_CRITICAL_ISR(&encCaptureMux);
  if (encCapture.active && encCapture.edgeMode==EncoderEdgeMode::OFF && encCapture.right==right &&
      uint32_t(micros()-encCapture.startedUs)<encCapture.durationMs*1000) {
    if (encCapture.count<ENC_CAPTURE_CAPACITY) encCapture.edges[encCapture.count++]={ticks,channel,uint8_t(high)};
    else if (encCapture.dropped<UINT32_MAX) ++encCapture.dropped;
  }
  portEXIT_CRITICAL_ISR(&encCaptureMux);
}

struct EncoderCaptureHardware {
  mcpwm_cap_timer_handle_t timer=nullptr;
  mcpwm_cap_channel_handle_t channels[2]{};
  uint32_t hz=0;
  esp_err_t error=ESP_ERR_INVALID_STATE;
} encoderCaptureHardware[2];
struct EncoderCaptureInput {bool right;uint8_t channel;};
EncoderCaptureInput encoderCaptureInputs[2][2]={{{false,0},{false,1}},{{true,0},{true,1}}};

bool IRAM_ATTR onEncoderCapture(mcpwm_cap_channel_handle_t, const mcpwm_capture_event_data_t *event, void *data) {
  const auto &input=*static_cast<EncoderCaptureInput *>(data);
  recordEncoderCapture(input.right,input.channel,event->cap_edge==MCPWM_CAP_EDGE_POS,event->cap_value);
  return false;
}

void initEncoderCapture(bool right, int pinA, int pinB) {
  auto &hw=encoderCaptureHardware[right];
  mcpwm_capture_timer_config_t timer{};
  timer.group_id=right;timer.clk_src=MCPWM_CAPTURE_CLK_SRC_APB;
  hw.error=mcpwm_new_capture_timer(&timer,&hw.timer);
  if (hw.error) return;
  const int pins[]={pinA,pinB};
  mcpwm_capture_event_callbacks_t callbacks{};
  callbacks.on_cap=onEncoderCapture;
  for (unsigned i=0;i<2;++i) {
    mcpwm_capture_channel_config_t channel{};
    channel.gpio_num=pins[i];channel.prescale=1;
    channel.flags.pos_edge=channel.flags.neg_edge=channel.flags.pull_up=1;
    hw.error=mcpwm_new_capture_channel(hw.timer,&channel,&hw.channels[i]);
    if (hw.error) break;
    hw.error=mcpwm_capture_channel_register_event_callbacks(hw.channels[i],&callbacks,&encoderCaptureInputs[right][i]);
    if (hw.error) break;
  }
  if (!hw.error) hw.error=mcpwm_capture_timer_get_resolution(hw.timer,&hw.hz);
  if (hw.error) {
    for (auto channel:hw.channels) if (channel) mcpwm_del_capture_channel(channel);
    mcpwm_del_capture_timer(hw.timer);
  }
}

int stopEncoderCaptureHardware(bool right) {
  auto &hw=encoderCaptureHardware[right];
  const int a=mcpwm_capture_channel_disable(hw.channels[0]);
  const int b=mcpwm_capture_channel_disable(hw.channels[1]);
  const int stopped=mcpwm_capture_timer_stop(hw.timer);
  const int disabled=mcpwm_capture_timer_disable(hw.timer);
  hw.error=a?a:b?b:stopped?stopped:disabled;
  return hw.error;
}

int startEncoderCaptureHardware(bool right, uint32_t &hz) {
  auto &hw=encoderCaptureHardware[right];
  if (hw.error) return hw.error;
  hw.error=mcpwm_capture_timer_enable(hw.timer);
  if (hw.error) return hw.error;
  hw.error=mcpwm_capture_timer_start(hw.timer);
  if (!hw.error) {
    hw.error=mcpwm_capture_channel_enable(hw.channels[0]);
    if (!hw.error) {
      hw.error=mcpwm_capture_channel_enable(hw.channels[1]);
      if (!hw.error) {hz=hw.hz;return 0;}
      mcpwm_capture_channel_disable(hw.channels[0]);
    }
    mcpwm_capture_timer_stop(hw.timer);
  }
  mcpwm_capture_timer_disable(hw.timer);
  return hw.error;
}

void encoderCaptureSnapshot(unsigned endpoint) {
  portENTER_CRITICAL(&encMux);
  const uint32_t inputs=REG_READ(GPIO_IN_REG);
  encCapture.ab[endpoint]=encCapture.right?encoderAB(inputs,PIN_RA,PIN_RB):encoderAB(inputs,PIN_LA,PIN_LB);
  encCapture.isrTicks[endpoint]=encCapture.right?countR:countL;
  auto &edgeCounts=encCapture.edgeCounts[endpoint];
  if (encCapture.edgeMode!=EncoderEdgeMode::OFF) {
    const auto &edges=encoderEdges[1];
    edgeCounts.irq[0]=edges.irq[0];edgeCounts.irq[1]=edges.irq[1];
    edgeCounts.valid=edges.valid;edgeCounts.invalid=edges.invalid;edgeCounts.same=edges.same;
  }
  portEXIT_CRITICAL(&encMux);
  int ticks=0;
  encCapture.pcntError[endpoint]=getEncoderPcnt(encCapture.right,ticks);
  encCapture.pcntTicks[endpoint]=ticks;
  if (encCapture.edgeMode!=EncoderEdgeMode::OFF) {
    for (unsigned i=0;i<2;++i) edgeCounts.error[i]=getEncoderEdgeCount(i,edgeCounts.hardware[i]);
  }
}

void finishEncoderCapture(const char *state) {
  if (!encCapture.active) return;
  portENTER_CRITICAL(&encCaptureMux);
  encCapture.active=false;
  encCapture.elapsedUs=micros()-encCapture.startedUs;
  portEXIT_CRITICAL(&encCaptureMux);
  encoderCaptureSnapshot(1);
  encCapture.driverError=encCapture.edgeMode==EncoderEdgeMode::OFF?
    stopEncoderCaptureHardware(encCapture.right):stopEncoderEdgeCounters();
  encCapture.state=encCapture.driverError?"ERROR":state;
}

void serviceEncoderCapture() {
  if (!encCapture.active) return;
  portENTER_CRITICAL(&encCaptureMux);
  const bool overflow=encCapture.dropped!=0;
  portEXIT_CRITICAL(&encCaptureMux);
  if (!encoderCaptureStopped()) finishEncoderCapture("ABORTED");
  else if (overflow) finishEncoderCapture("OVERFLOW");
  else if (uint32_t(micros()-encCapture.startedUs)>=encCapture.durationMs*1000) finishEncoderCapture("DONE");
}
bool encoderCaptureStopped() {
  return rosEStop && !rosMotionActive && !armed && motion.mode==Mode::IDLE && !bench.active &&
    (!usbBenchOwner || commandPort == CommandPort::UsbConsole) && !ground.owns() &&
    !ramPi.enabled && !calVel.armed() && !faultAck.active &&
    mkeOK && stopSent && !stopError && !mkeLastPwm[0] && !mkeLastPwm[1];
}
void initEncoders() {
  // Configure the passive PCNT inputs before installing GPIO interrupts, even on PCNT init failure.
  initEncoderPcnt(false,PIN_LA,PIN_LB);
  initEncoderPcnt(true,PIN_RA,PIN_RB);
  if (ROS2_SERIAL_MODE) {
    initEncoderEdgeCounters();
    initEncoderCapture(false,PIN_LA,PIN_LB);initEncoderCapture(true,PIN_RA,PIN_RB);
  }
  pinMode(PIN_LA,INPUT_PULLUP); pinMode(PIN_LB,INPUT_PULLUP);
  pinMode(PIN_RA,INPUT_PULLUP); pinMode(PIN_RB,INPUT_PULLUP);
  const uint32_t encoderInputs=REG_READ(GPIO_IN_REG);
  abL=encoderAB(encoderInputs,PIN_LA,PIN_LB);
  abR=encoderAB(encoderInputs,PIN_RA,PIN_RB);
  attachInterrupt(digitalPinToInterrupt(PIN_LA),encoderL6,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_LB),encoderL7,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RA),encoderR4,CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RB),encoderR5,CHANGE);
}
