#pragma once
// 软件在环的硬件边界。飞控 .ino 原样编译；这里不实现控制决策。
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <string>
#include <deque>
#include <vector>
using String=std::string;
using std::isfinite;
using std::min;
using std::max;
template<class T> T constrain(T x,T low,T high){return std::min(high,std::max(low,x));}
inline size_t strlcpy(char* dst,const char* src,size_t n){size_t k=std::strlen(src);if(n){std::memcpy(dst,src,std::min(k,n-1));dst[std::min(k,n-1)]=0;}return k;}
#define IRAM_ATTR
#define OUTPUT 1
#define INPUT_PULLDOWN 2
#define LOW 0
#define HIGH 1
#define RISING 1
#define SERIAL_8N1 0
uint32_t millis();
void delay(uint32_t ms);
void pinMode(int,int);
void digitalWrite(int,int);
int digitalRead(int);
inline int digitalPinToInterrupt(int p){return p;}
void attachInterrupt(int,void(*)(),int);
bool ledcAttachChannel(int pin,uint32_t hz,uint8_t bits,uint8_t channel);
bool ledcWriteChannel(uint8_t channel,uint32_t duty);
bool ledcDetach(int pin);
class HardwareSerial {
public:
 std::deque<uint8_t> input;
 std::string output;
 bool begun=false;
 uint32_t baud=0;
 int config=-1,rxPin=-1,txPin=-1;
 uint64_t writeCalls=0;
 explicit HardwareSerial(int=0){}
 void begin(uint32_t speed,int cfg=0,int rx=-1,int tx=-1){begun=true;baud=speed;config=cfg;rxPin=rx;txPin=tx;}
 void setRxBufferSize(size_t){}
 int available(){return int(input.size());}
 int availableForWrite(){return 65536;}
 int read(){if(input.empty())return -1;int v=input.front();input.pop_front();return v;}
 size_t write(const uint8_t*p,size_t n){++writeCalls;output.append(reinterpret_cast<const char*>(p),n);return n;}
 size_t write(uint8_t b){return write(&b,1);}
 size_t print(const String&s){output+=s;return s.size();}
 template<class... T> int printf(const char*format,T...args){char b[2048];int n=std::snprintf(b,sizeof b,format,args...);if(n>0)output.append(b,std::min(n,2047));return n;}
 explicit operator bool()const{return true;}
};
extern HardwareSerial Serial,Serial2;
