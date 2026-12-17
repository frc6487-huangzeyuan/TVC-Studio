// 使用 Arduino 构建器生成的 sketch，旧版启动流程由 Python 构建入口适配。
// Windows Fiber 只在 vTaskDelay/delay 让出，不改写 for(;;) 任务体。
#define NOMINMAX
#include <windows.h>
#undef DUPLICATE
#undef ERROR
#include <stdexcept>
#include <memory>
#include "Arduino.h"
#include "Wire.h"
#include "Preferences.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
namespace sil {
 uint64_t now=0;
 void* root=nullptr;
 struct Task {void* fiber=nullptr;void(*fn)(void*)=nullptr;void*arg=nullptr;uint64_t wake=0;uint32_t priority=0;};
 std::vector<std::unique_ptr<Task>> tasks;
 Task* current=nullptr;
 void(*irq[64])()={};
 int levels[64]={},pins[4]={-1,-1,-1,-1};
 uint32_t duty[4]={},hz[4]={},bits[4]={};
 bool attached[4]={};
 std::string error;
 void sleepUntil(uint64_t time){if(!current){now=std::max(now,time);return;}current->wake=time;SwitchToFiber(root);}
 void WINAPI taskEntry(void*p){auto*t=static_cast<Task*>(p);try{t->fn(t->arg);}catch(const std::exception&e){error=e.what();}catch(...){error="SIL task exception";}t->wake=UINT64_MAX;SwitchToFiber(root);}
 void runUntil(uint64_t until){for(int guard=0;;++guard){if(guard>100000)throw std::runtime_error("SIL task did not yield");Task*next=nullptr;for(auto&t:tasks)if(t->wake<=until&&(!next||t->wake<next->wake||(t->wake==next->wake&&t->priority>next->priority)))next=t.get();if(!next)break;now=std::max(now,next->wake);current=next;SwitchToFiber(next->fiber);current=nullptr;if(!error.empty())throw std::runtime_error(error);}now=until;}
}
HardwareSerial Serial,Serial2;
TwoWire Wire;
std::map<std::string,std::vector<uint8_t>> silPreferences;
uint32_t millis(){return uint32_t(sil::now/1000);}
int64_t esp_timer_get_time(){return sil::now;}
void delay(uint32_t ms){sil::sleepUntil(sil::now+uint64_t(ms)*1000);}
TickType_t xTaskGetTickCount(){return millis();}
void vTaskDelay(TickType_t t){delay(t);}
void vTaskDelayUntil(TickType_t*last,TickType_t step){*last+=step;sil::sleepUntil(uint64_t(*last)*1000);}
int xTaskCreatePinnedToCore(void(*fn)(void*),const char*,uint32_t,void*arg,uint32_t priority,void*,int){auto t=std::make_unique<sil::Task>();t->fn=fn;t->arg=arg;t->priority=priority;t->wake=sil::now;t->fiber=CreateFiber(1024*1024,sil::taskEntry,t.get());if(!t->fiber)throw std::runtime_error("CreateFiber failed");sil::tasks.push_back(std::move(t));return 1;}
SemaphoreHandle_t xSemaphoreCreateMutex(){return new bool(false);}
int xSemaphoreTake(SemaphoreHandle_t p,uint32_t){if(*p)throw std::runtime_error("SIL mutex blocked; unsupported task interleaving");*p=true;return 1;}
int xSemaphoreGive(SemaphoreHandle_t p){*p=false;return 1;}
void pinMode(int,int){}
void digitalWrite(int p,int v){sil::levels[p]=v;}
int digitalRead(int p){return sil::levels[p];}
void attachInterrupt(int p,void(*fn)(),int){sil::irq[p]=fn;}
bool ledcAttachChannel(int p,uint32_t hz,uint8_t bits,uint8_t ch){if(ch>=4)return false;sil::pins[ch]=p;sil::hz[ch]=hz;sil::bits[ch]=bits;sil::attached[ch]=true;return true;}
bool ledcWriteChannel(uint8_t ch,uint32_t duty){if(ch>=4||!sil::attached[ch])return false;sil::duty[ch]=duty;return true;}
bool ledcDetach(int p){for(int ch=0;ch<4;++ch)if(sil::pins[ch]==p){sil::attached[ch]=false;sil::duty[ch]=0;}return true;}
uint32_t esp_random(){static uint32_t x=0x65a31a77;x^=x<<13;x^=x>>17;x^=x<<5;return x;}

#include "TVC_Electronics.ino.cpp"

// 网络传输止于虚拟线路；命令鉴权、CRC、会话、epoch 都留在原 handleFrame 内。
bool beginNetwork(){return true;}
void pollNetwork(){}
bool sendNetworkFrame(uint8_t,const String&frame){Serial.output+=frame;return true;}
void disconnectNetworkClient(uint8_t client){onNetworkDisconnect(client);}
const char* getNetworkToken(){return "sil-local-token";}
const char* getNetworkApName(){return "TVC-SIL";}

#define SIL_API extern "C" __declspec(dllexport)
SIL_API const char* sil_error(){return sil::error.c_str();}
SIL_API int sil_boot(const char* preferences){try{
 if(sil::root)throw std::runtime_error("Each SIL boot requires a fresh process");
 sil::root=IsThreadAFiber()?GetCurrentFiber():ConvertThreadToFiber(nullptr);
 if(!sil::root)throw std::runtime_error("ConvertThreadToFiber failed");
 JsonDocument doc;if(deserializeJson(doc,preferences))throw std::runtime_error("Invalid virtual NVS JSON");
 for(JsonPair p:doc.as<JsonObject>()){std::vector<uint8_t> b;for(JsonVariant v:p.value().as<JsonArray>())b.push_back(v.as<uint8_t>());silPreferences[p.key().c_str()]=b;}
 for(int i=0;i<2;++i)Wire.regs[i][0x75]=0x68;
 setup();
 xTaskCreatePinnedToCore([](void*){for(;;)loop();},"loop",8192,nullptr,1,nullptr,0);
 sil::runUntil(sil::now);return 0;
 }catch(const std::exception&e){sil::error=e.what();return -1;}}
SIL_API int sil_advance(uint64_t until){try{if(until<sil::now)throw std::runtime_error("SIL time cannot move backwards");sil::runUntil(until);return 0;}catch(const std::exception&e){sil::error=e.what();return -1;}}
SIL_API uint64_t sil_time(){return sil::now;}
SIL_API void sil_imu(int source,const double* a,const double* g,int available,int readError,int interrupt){
 int i=source-1;if(i<0||i>1)return;Wire.present[i]=available;Wire.readError[i]=readError;
 int16_t raw[7];for(int k=0;k<3;++k){raw[k]=int16_t(std::lround(std::clamp(a[k]*8192.,-32768.,32767.)));raw[k+4]=int16_t(std::lround(std::clamp(g[k]*65.5,-32768.,32767.)));}raw[3]=int16_t((30.-36.53)*340.);
 for(int k=0;k<7;++k){Wire.regs[i][0x3b+2*k]=uint16_t(raw[k])>>8;Wire.regs[i][0x3c+2*k]=uint16_t(raw[k])&255;}
 int pin=source==1?IMU1_INT_PIN:IMU2_INT_PIN;
 if(interrupt&&available&&sil::irq[pin]){sil::levels[pin]=HIGH;sil::irq[pin]();sil::levels[pin]=LOW;}
}
SIL_API void sil_receive(const char*line){for(const char*p=line;*p;++p)Serial.input.push_back(*p);}
SIL_API const char* sil_drain(){static std::string result;result.swap(Serial.output);Serial.output.clear();return result.c_str();}
SIL_API const char* sil_drain_serial2(){static std::string result;result.clear();static const char hex[]="0123456789abcdef";for(unsigned char byte:Serial2.output){result.push_back(hex[byte>>4]);result.push_back(hex[byte&15]);}Serial2.output.clear();return result.c_str();}
SIL_API const char* sil_nvs(){static std::string result;JsonDocument doc;for(const auto&p:silPreferences){auto a=doc[p.first].to<JsonArray>();for(uint8_t b:p.second)a.add(b);}result.clear();serializeJson(doc,result);return result.c_str();}
SIL_API const char* sil_observe(){static std::string result;JsonDocument d;
 d["time_us"]=sil::now;d["fault"]=fault;d["world_ready"]=worldReady;d["calibrating"]=calibrating;d["epoch"]=epoch;d["boot"]=bootId;d["config_rev"]=configRevision;
 d["tilt_throttle_enabled"]=tiltThrottleEnabled;d["tilt_throttle_rate_dps"]=tiltThrottle.rate;d["tilt_throttle_target_pct"]=tiltThrottle.requested;d["tilt_throttle_output_pct"]=tiltThrottle.percent;
 d["control_source"]=controlSource;d["calibrated"]=calibrated;d["servo_enabled"]=servoEnabled;d["esc_armed"]=escArmed;d["esc_arming"]=escArming;d["auto_enabled"]=autoEnabled;d["heartbeat_warning"]=heartbeatWarning;d["control_owner"]=controlOwner;d["bad_frames"]=badFrames;
 d["samples1"]=primaryImu.count;d["samples2"]=imu2Monitor.samples;d["sample_age_us"]=sil::now-imu.t;
 auto serial2=d["serial2"].to<JsonObject>();
 serial2["begun"]=Serial2.begun;serial2["baud"]=Serial2.baud;serial2["config"]=Serial2.config;
 serial2["rx"]=Serial2.rxPin;serial2["tx"]=Serial2.txPin;serial2["write_calls"]=Serial2.writeCalls;
#if __has_include("LX824.h")
 auto bus=d["elevation_bus"].to<JsonObject>();
 bus["initialized"]=elevationBus.initialized;bus["enabled"]=servoEnabled&&elevationBusOutputEnabled();
 bus["moving"]=elevationBus.moving;bus["angle_deg"]=elevationBusAngleDeg();
 bus["position"]=elevationBusPosition();bus["move_ms"]=elevationBusMoveMs();
 bus["equivalent_us"]=elevationBusOutputUs();
#endif
 auto pwm=d["pwm_us"].to<JsonArray>();for(int ch=0;ch<3;++ch)pwm.add(sil::attached[ch]?double(sil::duty[ch])*1e6/(double(1u<<sil::bits[ch])*sil::hz[ch]):0.);
 // pwm_us 是 LEDC 量化后的实物输出；下面保留固件交给舵机层的逻辑舵角。
 auto command=d["servo_command_us"].to<JsonArray>();
 for(int ch=0;ch<2;++ch)command.add(servoEnabled?servoActual[ch]:0);
 // 模型把真实舵机角度还原成喷口转角时需要固件当前的舵机中位和反向设置。
 auto center=d["servo_center_us"].to<JsonArray>();
 auto direction=d["servo_direction"].to<JsonArray>();
 for(int ch=0;ch<2;++ch){center.add(servoCenterUs[ch]);direction.add(servoCalibration.direction(ch));}
 auto est=d["lean_deg"].to<JsonArray>();est.add(autoErrorPitch);est.add(autoErrorRoll);
 // 单独导出估计姿态的重力方向，实验台可用与 MuJoCo 真值相同的轴序绘图。
 const auto rotation=controlAttitude.rotation();
 auto up=d["estimated_up"].to<JsonArray>();
 for(int i=0;i<3;++i)up.add(rotation.m[2][i]);
 auto p=d["pid"].to<JsonArray>();for(const auto*axis:{&automaticPid.x(),&automaticPid.y()}){const auto&t=axis->terms();p.add(t.p);p.add(t.i);p.add(t.d);}
 d["limited"]=automaticPid.limited();d["model_enabled"]=automaticPid.config().model.enabled;
 auto cfg=d["firmware_config"].to<JsonObject>();const auto&c=automaticPid.config();
#if __has_include("Compensation.h")
 auto comp=d["compensation_config"].to<JsonObject>();
 // 直接读固件的 cfg.compensation，绝不读取配重舵机或仿真真值。
 const auto&cc=c.compensation;comp["enabled"]=cc.enabled;comp["gain"]=cc.gain;
 comp["limit_deg"]=cc.limitDeg;comp["deadband_deg"]=cc.deadbandDeg;comp["leak_per_s"]=cc.leakPerSecond;comp["rate_limit_dps"]=cc.rateLimitDps;
#else
 // 旧固件快照没有补偿成员，保持原遥测结构。
#endif
 cfg["kp_x"]=c.x.kp;cfg["ki_x"]=c.x.ki;cfg["kd_x"]=c.x.kd;cfg["kp_y"]=c.y.kp;cfg["ki_y"]=c.y.ki;cfg["kd_y"]=c.y.kd;cfg["correction_limit_deg"]=c.limit;cfg["slew_us"]=SERVO_SLEW_US_PER_TICK;
 result.clear();serializeJson(d,result);return result.c_str();}
SIL_API int sil_servo_output_us(int channel,int commandUs){
 return channel==0 || channel==1 ? servoOutputUs(channel,commandUs) : commandUs;
}
