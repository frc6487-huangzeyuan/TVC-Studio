// MotorControl.ino：方位 PWM、LX-824 俯仰总线、电调和重心舵机输出层。
// 这是 TVC_Electronics 工程的一个标签页，不是另一块主控的独立程序。
// 不要单独运行本文件，也不要直接绕过主程序的控制条件。
//
// 通道 0 → GPIO4 → 360°方位位置舵机，50 Hz LEDC PWM。
// 通道 1 → GPIO5 → LX-824 半双工总线舵机，UART2 只发送（115200 8N1），不使用 PWM。
// 通道 2 → GPIO6 → 电调细信号线；电调信号地需与 ESP32 的 GND 共地。
// 通道 3 → GPIO7 → 可动重心位置舵机；独立于云台方向标定。
//
// LX-824 的位置 0～1000 对应实体 0～240°，中位 120°→500。
// 控制代码仍用逻辑 500～2500 µs；输出层线性换算到实体角，方向沿用标定。
// 手动单目标用 800 ms；自动闭环和逐拍扫程用 10 ms，匹配 100 Hz 更新周期。

#include "LX824.h"

constexpr int PWM_PINS[] = {SERVO_PINS[0], -1, ESC_PIN, CG_SERVO_PIN};
bool pwmAttached[CG_SERVO_CHANNEL + 1] = {};
extern bool actuatorBusFault;

struct ElevationBusOutput {
  bool initialized=false;
  bool enabled=false; // 最近一次输出会话是否仍允许发送。
  bool moving=false;  // 已下发移动且尚未停止。
  bool needsStop=false; // 已初始化或尝试发送移动帧，关闭输出前必须补发 0x0C。
  float angleDeg=LX824_CENTER_DEG;
  uint16_t position=500;
  uint16_t moveMs=0;
  int outputUs=LX824_OUTPUT_CENTER_US;
};
ElevationBusOutput elevationBus;

int pwmPin(int channel) { return PWM_PINS[channel]; }

void beginActuatorOutputs() {
  // UART2 显式不分配 RX：rxPin=-1、txPin=GPIO5；GPIO16 不参与俯仰舵机。
  Serial2.begin(LX824_BAUD,SERIAL_8N1,-1,LX824_TX_PIN);
  if(!Serial2)actuatorBusFault=true;
  elevationBus={};
  elevationBus.initialized=true;
  // 上电后先登记停止需求：setup() 关闭输出时会发送 0x0C，
  // 取消主控复位前可能仍在执行的定时运动。
  elevationBus.needsStop=true;
  elevationBus.angleDeg=LX824_CENTER_DEG;
  elevationBus.position=500;
  elevationBus.outputUs=LX824_OUTPUT_CENTER_US;
}

int servoOutputUs(int channel, int commandUs) {
  const int bounded=automaticPid.config().travel.clamp(channel,commandUs);
  const int output=servoCalibration.outputUs(channel,bounded,servoCenterUs[channel]);
  if(channel==1)return limitServoUs(1,output);
  return limitServoUs(0,output);
}

bool sendElevationMove(float angleDeg,uint16_t moveMs,bool force) {
  if(!elevationBus.initialized || !Serial2){actuatorBusFault=true;return false;}
  const uint16_t position=Lx824Protocol::angleToPosition(angleDeg);
  const uint16_t duration=Lx824Protocol::clampMoveMs(moveMs);
  // 自动限速每 10 ms 内可能保持同一位置；同位置同时间不重复占用总线。
  if(!force && elevationBus.enabled && elevationBus.moving &&
     elevationBus.position==position && elevationBus.moveMs==duration)return true;
  // 写入前登记停止需求：即使 UART 只写入了部分帧，关闭输出时仍会尝试补发停止帧。
  elevationBus.needsStop=true;
  uint8_t frame[10];
  Lx824Protocol::moveFrame(angleDeg,duration,frame);
  const size_t written=Serial2.write(frame,sizeof(frame));
  if(written!=sizeof(frame)){
    actuatorBusFault=true;
    elevationBus.enabled=false;
    elevationBus.moving=false;
    return false;
  }
  elevationBus.enabled=true;
  elevationBus.moving=true;
  elevationBus.position=position;
  elevationBus.angleDeg=Lx824Protocol::positionToAngle(position);
  elevationBus.moveMs=duration;
  elevationBus.outputUs=Lx824Protocol::angleToOutputPulse(elevationBus.angleDeg);
  return true;
}

bool sendElevationOutputPulse(int outputUs,uint16_t moveMs) {
  return sendElevationMove(Lx824Protocol::outputPulseToAngle(outputUs),moveMs,false);
}

void stopElevationBus() {
  if(elevationBus.initialized &&
     (elevationBus.enabled || elevationBus.moving || elevationBus.needsStop)) {
    if(!Serial2){
      actuatorBusFault=true;
    } else {
      // 仅停止重发不能取消 800 ms 定时运动；必须显式下发协议 0x0C。
      uint8_t frame[6];
      Lx824Protocol::stopFrame(frame);
      if(Serial2.write(frame,sizeof(frame))!=sizeof(frame))actuatorBusFault=true;
    }
  }
  elevationBus.enabled=false;
  elevationBus.moving=false;
  elevationBus.needsStop=false;
}

bool elevationBusOutputEnabled() { return elevationBus.enabled; }
float elevationBusAngleDeg() { return elevationBus.angleDeg; }
uint16_t elevationBusPosition() { return elevationBus.position; }
uint16_t elevationBusMoveMs() { return elevationBus.moveMs; }
int elevationBusOutputUs() { return elevationBus.enabled?elevationBus.outputUs:0; }

void writePwmUs(int channel, int us) {
  if(channel==1) {
    sendElevationOutputPulse(us,LX824_CONTINUOUS_MOVE_MS);
    return;
  }
  if (!pwmAttached[channel]) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if(!ledcAttachChannel(pwmPin(channel),PWM_HZ,PWM_BITS,channel)){actuatorPwmFault=true;return;}
#else
    ledcSetup(channel, PWM_HZ, PWM_BITS);
    ledcAttachPin(pwmPin(channel), channel);
#endif
    pwmAttached[channel] = true;
  }
  const uint32_t duty=uint32_t((uint64_t(us)*(1u<<PWM_BITS)+10000)/20000);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if(!ledcWriteChannel(channel,duty))actuatorPwmFault=true;
#else
  ledcWrite(channel, duty);
#endif
}

void pulse(int channel, int us) {
  if(channel==1) {
    sendElevationOutputPulse(servoOutputUs(1,us),LX824_CONTINUOUS_MOVE_MS);
    return;
  }
  writePwmUs(channel,channel==0?servoOutputUs(0,us):us);
}

bool pulseWithMove(int channel,int us,uint16_t moveMs) {
  if(channel==1) {
    return sendElevationOutputPulse(servoOutputUs(1,us),moveMs);
  }
  pulse(channel,us);
  return true;
}

void disablePulse(int channel) {
  if(channel==1) {
    stopElevationBus();
    return;
  }
  if (pwmAttached[channel]) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteChannel(channel,0);
    ledcDetach(pwmPin(channel));
#else
    ledcWrite(channel, 0);
    ledcDetachPin(pwmPin(channel));
#endif
    pwmAttached[channel] = false;
  }
  pinMode(pwmPin(channel), OUTPUT);
  digitalWrite(pwmPin(channel), LOW);
}
