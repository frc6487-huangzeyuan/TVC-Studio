#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>


#define ESP_ARDUINO_VERSION_MAJOR 3

struct HardwareSerial {
  bool begun=false;
  uint32_t baud=0;
  int config=-1,rxPin=-1,txPin=-1;
  std::vector<uint8_t> tx;
  int writeLimit=-1; // <0 表示完整写入。
  uint64_t writeCalls=0;
  void begin(uint32_t speed,int cfg,int rx,int txPinValue){
    begun=true;baud=speed;config=cfg;rxPin=rx;txPin=txPinValue;
  }
  size_t write(const uint8_t *p,size_t n){
    ++writeCalls;
    const size_t accepted=writeLimit<0?n:(size_t(writeLimit)<n?size_t(writeLimit):n);
    tx.insert(tx.end(),p,p+accepted);
    return accepted;
  }
  HardwareSerial(int=0){}
  explicit operator bool()const{return begun;}
};
HardwareSerial Serial2(2);

bool actuatorPwmFault=false;
bool actuatorBusFault=false;

static int attachedPin[4]={-1,-1,-1,-1};
static uint32_t duty[4]={0,0,0,0};
static int pinModes[64]={};
static int pinLevels[64]={};

bool ledcAttachChannel(int pin,uint32_t hz,uint8_t bits,uint8_t channel){
  (void)hz;(void)bits;
  if(channel>=4)return false;
  attachedPin[channel]=pin;duty[channel]=0;return true;
}
bool ledcWriteChannel(uint8_t channel,uint32_t value){
  if(channel>=4||attachedPin[channel]<0)return false;
  duty[channel]=value;return true;
}
bool ledcDetach(int pin){
  for(int ch=0;ch<4;++ch)if(attachedPin[ch]==pin)attachedPin[ch]=-1;
  return true;
}
void pinMode(int pin,int mode){pinModes[pin]=mode;}
void digitalWrite(int pin,int level){pinLevels[pin]=level;}

#include "../bench_config.h"
#include "../GimbalControl.h"
#include "../ServoCalibration.h"

GimbalConfig motorTestConfig(){
  GimbalConfig c{{AUTO_PITCH_KP,AUTO_PITCH_KI,AUTO_PITCH_KD},
    {AUTO_ROLL_KP,AUTO_ROLL_KI,AUTO_ROLL_KD},
    AUTO_MAX_CORRECTION_DEG,AUTO_INTEGRAL_LIMIT_DEG,AUTO_D_FILTER_SECONDS,
    GIMBAL_AZIMUTH_ZERO_DEG,GIMBAL_VECTOR_X_SIGN,GIMBAL_VECTOR_Y_SIGN,
    SERVO_SLEW_US_PER_TICK,PID_MAX_TICK_GAP_US};
  c.travel=GimbalTravel{};
  return c;
}
GimbalPid automaticPid(motorTestConfig());
ServoCalibration servoCalibration{DEFAULT_AZIMUTH_SERVO_CENTER_TENTHS,
  DEFAULT_ELEVATION_SERVO_CENTER_DEG,0,ELEVATION_SERVO_REVERSED};
int servoCenterUs[2]={SERVO_CENTER_US,SERVO_CENTER_US};

#include "../MotorControl.ino"

static int checks=0;
static void expect(bool ok,const char *message){
  ++checks;
  if(!ok){std::fprintf(stderr,"FAIL %s\n",message);std::exit(1);}
}
static void expectBytes(const std::vector<uint8_t> &actual,const uint8_t *expected,size_t n){
  expect(actual.size()==n,"frame length");
  for(size_t i=0;i<n;++i)expect(actual[i]==expected[i],"frame bytes");
}
static void clearTx(){Serial2.tx.clear();Serial2.writeCalls=0;}

int main(){
  const uint8_t stopFrame[6]={0x55,0x55,0xFE,0x03,0x0C,0xF2};
  const uint8_t center800[10]={0x55,0x55,0xFE,0x07,0x01,0xF4,0x01,0x20,0x03,0xE1};
  const uint8_t zero800[10]={0x55,0x55,0xFE,0x07,0x01,0x00,0x00,0x20,0x03,0xD6};
  const uint8_t center10[10]={0x55,0x55,0xFE,0x07,0x01,0xF4,0x01,0x0A,0x00,0xFA};

  // 启动时只配置 UART2 的 TX，不占用 RX；关闭输出时先补发停止帧。
  beginActuatorOutputs();
  expect(Serial2.begun&&Serial2.baud==LX824_BAUD&&Serial2.config==SERIAL_8N1,"UART2 configured");
  expect(Serial2.rxPin==-1&&Serial2.txPin==LX824_TX_PIN,"UART2 uses TX GPIO5 only");
  expect(!actuatorBusFault,"UART2 ready after begin");
  expect(Serial2.writeCalls==0,"begin does not write a frame");
  disablePulse(1);
  expect(Serial2.writeCalls==1,"setup stop emits one stop frame");
  expectBytes(Serial2.tx,stopFrame,6);
  clearTx();

  // 已停止且没有新的停止需求时，重复关闭不重复占用总线。
  disablePulse(1);
  expect(Serial2.writeCalls==0&&Serial2.tx.empty(),"duplicate stop is suppressed");

  // 手动移动帧、同位置同时间去重以及停止帧。
  expect(sendElevationMove(120,LX824_MANUAL_MOVE_MS,false),"center move accepted");
  expectBytes(Serial2.tx,center800,10);
  expect(elevationBus.enabled&&elevationBus.moving&&elevationBus.position==500&&
         elevationBus.moveMs==800&&elevationBus.outputUs==1500,"center bus state");
  clearTx();
  expect(sendElevationMove(120,LX824_MANUAL_MOVE_MS,false),"duplicate move accepted");
  expect(Serial2.writeCalls==0,"duplicate move does not resend");
  expect(sendElevationMove(0,LX824_MANUAL_MOVE_MS,false),"zero move accepted");
  expectBytes(Serial2.tx,zero800,10);
  clearTx();
  stopElevationBus();
  expectBytes(Serial2.tx,stopFrame,6);
  expect(!elevationBus.enabled&&!elevationBus.moving&&!elevationBus.needsStop,"stop clears bus state");
  clearTx();
  stopElevationBus();
  expect(Serial2.writeCalls==0,"second stop after clean state is suppressed");

  // 自动控制每拍使用 10 ms 连续帧；pulseWithMove 保持手动 800 ms。
  expect(pulseWithMove(1,SERVO_CENTER_US,LX824_MANUAL_MOVE_MS),"manual move via pulseWithMove");
  expectBytes(Serial2.tx,center800,10);
  clearTx();
  pulse(1,SERVO_CENTER_US);
  expectBytes(Serial2.tx,center10,10);
  expect(elevationBus.moveMs==10,"pulse uses 100 Hz move time");
  clearTx();
  expect(pulseWithMove(1,SERVO_CENTER_US,LX824_MANUAL_MOVE_MS),"manual move changes move time");
  expectBytes(Serial2.tx,center800,10);
  clearTx();

  // 部分写入后必须进入故障态，并且仍能在关闭输出时补发停止帧。
  Serial2.writeLimit=4;
  actuatorBusFault=false;
  expect(!sendElevationMove(0,LX824_MANUAL_MOVE_MS,false),"partial write rejected");
  expect(actuatorBusFault,"partial write latches bus fault");
  expect(!elevationBus.enabled&&!elevationBus.moving,"partial write disables bus");
  expect(elevationBus.needsStop,"partial write keeps stop obligation");
  Serial2.writeLimit=-1;
  clearTx();
  stopElevationBus();
  expectBytes(Serial2.tx,stopFrame,6);
  expect(!elevationBus.needsStop,"stop after partial write clears obligation");
  clearTx();
  actuatorBusFault=false;

  // UART 未就绪时拒绝发送并记录故障，不产生伪成功。
  Serial2.begun=false;
  expect(!sendElevationMove(120,LX824_MANUAL_MOVE_MS,false),"unbegun UART rejected");
  expect(actuatorBusFault,"unbegun UART latches fault");
  Serial2.begun=true;
  actuatorBusFault=false;

  // 通道 1 不占用 LEDC，通道 0 仍走 GPIO4 PWM。
  expect(attachedPin[1]<0,"elevation never attaches LEDC");
  pulse(0,SERVO_CENTER_US);
  expect(attachedPin[0]==SERVO_PINS[0],"azimuth attaches GPIO4 LEDC");
  expect(duty[0]>0,"azimuth PWM written");

  std::printf("PASS %d LX-824 output-layer checks (startup stop, dedupe, manual/auto timing, partial-write cleanup, UART readiness, LEDC isolation).\n",checks);
  return 0;
}
