#include "../ServoCalibration.h"
#include "../ThrustTorqueControl.h"
#include <cassert>
#include <cstdio>

// 检查手动刻度及有符号俯仰等效解，不能据此推断实物轴角。
int main() {
  const int centers[2]={1500,1796};
  ServoCalibration servo{1800,175,0,1};
  auto travel=servo.commandTravel(centers);
  assert(travel.calibrated&&travel.low[0]==1500&&travel.high[0]==2500);
  assert(GimbalPid::usToAngle(travel.low[0],0)==180);
  assert(GimbalPid::usToAngle(travel.high[0],0)==360);
  assert(servo.outputUs(0,1500,1500)==1500&&servo.outputUs(0,2500,1500)==2500);
  for(int reverse=0;reverse<2;++reverse) {
    servo.azimuthReversed=reverse;
    servo.travel[0]={900,1500,2200};
    travel=servo.commandTravel(centers);
    assert(travel.low[0]==1500&&travel.high[0]==(reverse?2100:2200));
    // 端点取交集，三点记录与原来的脉宽比例保留。
    assert(servo.travel[0].min==900&&servo.travel[0].max==2200);
    for(int command=1500;command<=travel.high[0];++command)
      assert(servo.outputUs(0,command,1500)==1500+(reverse?-1:1)*(command-1500));
  }
  servo.travel[0]={};servo.azimuthReversed=0;
  GimbalConfig g{{1,0,0},{1,0,0},15,3,.03f,180,1,1,25,50000};
  g.travel=servo.commandTravel(centers);
  constexpr float rad=.0174532925199433f;
  // 全部纠偏方向均可在半圈方位内借助正负俯仰表示。
  for(int tenth=0;tenth<3600;++tenth) {
    const float a=tenth*.1f*rad,x=8*std::cos(a),y=8*std::sin(a);
    float az,el;
    assert(!GimbalPid::correctionAngles(g,x,y,270,az,el));
    assert(az>=179.999f&&az<=360.001f);
    const float heading=(az-180)*rad;
    assert(std::hypot((el-135)*std::cos(heading)-x,(el-135)*std::sin(heading)-y)<.001f);
  }
  // 真实普通 PID 和推力力矩输出在多次步进期间均受同一范围约束。
  AttitudeMatrix upright{};for(int k=0;k<3;++k)upright.m[k][k]=1;
  const float gyro[3]={};
  for(int axis=0;axis<2;++axis)for(int sign:{-1,1}) {
    GimbalPid pid(g);int sent[2]={1500,1500},goal[2]={1500,1500};
    for(uint64_t t=10000;t<=1000000;t+=10000) {
      assert(pid.update(t,axis==0?sign*5:0,axis==1?sign*5:0,sent,goal)!=GimbalPid::INVALID);
      for(int k=0;k<2;++k)assert(g.travel.clamp(k,goal[k])==goal[k]);
      sent[0]=goal[0];sent[1]=goal[1];
    }
    ThrustTorqueControl torque;ThrustTorqueConfig config;
    config.fullTorqueNm=3;config.basePct=50;config.maximumPct=75;
    config.gains[0]=config.gains[1]={.2f,.1f,.01f};config.trimNm[axis]=sign*.05f;
    assert(torque.configure(config));sent[0]=sent[1]=1500;
    for(uint64_t t=10000;t<=1000000;t+=10000) {
      assert(torque.update(g,t,upright,gyro,sent,goal));
      for(int k=0;k<2;++k)assert(g.travel.clamp(k,goal[k])==goal[k]);
      sent[0]=goal[0];sent[1]=goal[1];
    }
  }
  std::puts("PASS 180-360 command scale, saved/reversed travel, 3600 directions, PID and thrust-torque bounds");
}
