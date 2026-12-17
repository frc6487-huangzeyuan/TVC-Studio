#pragma once
#include "Arduino.h"
#include <array>
// 两个独立寄存器组，保留真实 WHO_AM_I、量程配置和 14 字节原始样本路径。
class TwoWire {
public:
 std::array<std::array<uint8_t,128>,2> regs{};
 bool present[2]={true,true},readError[2]={false,false};
 uint8_t address=0,position[2]={0,0};
 std::vector<uint8_t> tx;
 std::deque<uint8_t> rx;
 void begin(int,int,uint32_t){}
 void setTimeOut(int){}
 void beginTransmission(uint8_t a){address=a;tx.clear();}
 size_t write(uint8_t b){tx.push_back(b);return 1;}
 uint8_t endTransmission(bool=true){int i=address-0x68;if(i<0||i>1||!present[i])return 2;if(!tx.empty()){position[i]=tx[0];for(size_t k=1;k<tx.size();++k)regs[i][(tx[0]+k-1)&127]=tx[k];}return 0;}
 size_t requestFrom(uint8_t a,uint8_t n){rx.clear();int i=a-0x68;if(i<0||i>1||!present[i]||readError[i])return 0;for(int k=0;k<n;++k)rx.push_back(regs[i][(position[i]+k)&127]);return n;}
 int available(){return int(rx.size());}
 int read(){int b=rx.front();rx.pop_front();return b;}
};
extern TwoWire Wire;
