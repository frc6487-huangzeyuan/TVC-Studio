#include "GimbalControl.h"
#include "ThrustTorqueControl.h"
#include "TiltThrottle.h"
#include <cstdio>

// 固定输入的新旧源码对照，不模拟台架运动，也不访问设备。
int main() {
  GimbalConfig c{{.6f,0,.12f},{.6f,0,.12f},15,3,.03f,180,1,1,25,50000};
  const int sent[2]={1500,1500};int goal[2]={1500,1500};
  GimbalPid small(c);
  small.update(10000,.5f,0,sent,goal);
  small.update(20000,.5f,0,sent,goal);
  const int smallPwm=goal[1];
  GimbalPid braking(c);
  braking.update(10000,-.2f,0,sent,goal);
  braking.update(20000,0,0,sent,goal);
  const int brakingPwm=goal[1];
  const float d=braking.x().terms().d;
  c.x={0,.2f,0};c.y={0,0,0};c.thrustSign=-1;
  c.travel={{1500,1500},{1500,1500},true};
  GimbalPid integral(c);
  for(int tick=1;tick<=1000;++tick)integral.update(tick*10000,-1,0,sent,goal);
  const float blockedI=integral.x().terms().i;
  ThrustTorqueConfig torque;
  torque.fullTorqueNm=4;torque.basePct=25;torque.maximumPct=60;
  torque.gains[0]=torque.gains[1]={.2f,0,.01f};
  ThrustTorqueControl controller;
  if(!controller.configure(torque))return 1;
  AttitudeMatrix upright={{{1,0,0},{0,1,0},{0,0,1}}};
  const float gyro[3]={4,0,0};
  if(!controller.update(c,10000,upright,gyro,sent,goal))return 2;
  TiltThrottle throttle;throttle.config={20,1,60,1,100,1};
  if(!throttle.updateTarget(10000,10,-50,true))return 3;
  std::printf("{\"small_error_elevation_us\":%d,\"braking_elevation_us\":%d,"
    "\"braking_d_deg\":%.6f,\"intake_blocked_integral_deg\":%.6f,"
    "\"gyro_x_only_torque_d_nm\":[%.6f,%.6f],\"converging_throttle_request_pct\":%.6f}\n",
    smallPwm,brakingPwm,d,blockedI,controller.terms[0].d,controller.terms[1].d,throttle.requested);
}
