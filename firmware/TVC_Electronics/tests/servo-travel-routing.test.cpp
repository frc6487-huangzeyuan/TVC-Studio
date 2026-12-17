#include "../ServoCalibration.h"
#include "../StartupPreposition.h"
#include "../ThrustTorqueControl.h"
#include <cassert>
#include <cstdio>

constexpr float RAD=.0174532925199433f;

static ThrustTorqueControl torqueAt(float azimuth,float demand){
  ThrustTorqueControl controller;
  ThrustTorqueConfig cfg;
  cfg.fullTorqueNm=3;cfg.basePct=50;cfg.maximumPct=75;
  cfg.gains[0]=cfg.gains[1]={.2f,.1f,.01f};
  cfg.trimNm[0]=demand*std::cos((azimuth-180)*RAD);
  cfg.trimNm[1]=demand*std::sin((azimuth-180)*RAD);
  assert(controller.configure(cfg));
  return controller;
}

static void checkBounds(const GimbalTravel &travel,const int goal[2]){
  for(int axis=0;axis<2;++axis)assert(travel.clamp(axis,goal[axis])==goal[axis]);
}

int main(){
  const int centers[2]={1500,1800};
  ServoCalibration servo{1800,176,1,1};
  servo.travel[0]={900,1500,2000};
  servo.travel[1]={1590,1800,1810};
  const auto travel=servo.commandTravel(centers);
  assert(travel.calibrated&&travel.low[0]==1000&&travel.high[0]==2100);
  assert(travel.low[1]==1493&&travel.high[1]==1593);
  for(int axis=0;axis<2;++axis){
    const auto applied=servo.outputRange(axis,centers[axis]);
    for(int input=0;input<=3000;++input){
      const int pulse=servo.outputUs(axis,input,centers[axis]);
      assert(pulse>=applied.min&&pulse<=applied.max);
      if(axis==0)assert(pulse==centers[axis]-(travel.clamp(axis,input)-1500));
    }
  }
  const int pitchCenter=GimbalPid::angleToUs(175,1);
  const ServoCalibration fullPitch{1800,175,0,1};
  assert(fullPitch.outputUs(1,GimbalPid::angleToUs(125,1),pitchCenter)==pitchCenter+111);
  assert(fullPitch.outputUs(1,GimbalPid::angleToUs(145,1),pitchCenter)==pitchCenter-167);

  const auto mirror=GimbalPid::selectTravel(std::cos(-170*RAD)*8,std::sin(-170*RAD)*8,
                                           140,180,90,260,-10,3);
  assert(!mirror.limited&&std::abs(mirror.azimuth-190)<.001f&&std::abs(mirror.radial+8)<.001f);
  const auto asymmetric=GimbalPid::selectTravel(std::cos(20*RAD)*8,std::sin(20*RAD)*8,
                                                199,180,0,260,-10,3);
  assert(!asymmetric.limited&&std::abs(asymmetric.azimuth-20)<.001f&&std::abs(asymmetric.radial+8)<.001f);
  const auto fallback=GimbalPid::selectTravel(std::cos(60*RAD)*8,std::sin(60*RAD)*8,
                                              180,180,160,200,-2,10);
  assert(fallback.limited&&std::abs(fallback.azimuth-200)<.001f&&
         std::abs(fallback.radial-8*std::cos(40*RAD))<.001f);

  GimbalConfig g{{1,0,0},{1,0,0},25,3,.03f,180,1,1,25,50000};
  g.travel={{1000,1400},{2200,1515},true};
  auto torque=torqueAt(10,.08f);
  AttitudeMatrix upright{};
  for(int k=0;k<3;++k)upright.m[k][k]=1;
  const float gyro[3]={};
  int sent[2]={1500,1500},goal[2];
  assert(torque.prepare(g,0,0,sent,goal));
  checkBounds(g.travel,goal);
  assert(std::abs(GimbalPid::usToAngle(goal[0],0)-190)<.2f&&goal[1]<1500);
  StartupPreposition start;
  assert(start.begin(g,8,0,sent));
  const int preposition[2]={start.goal(0),start.goal(1)};
  checkBounds(g.travel,preposition);
  for(uint64_t t=10000;t<=500000;t+=10000){
    assert(torque.update(g,t,upright,gyro,sent,goal));
    checkBounds(g.travel,goal);
    sent[0]=goal[0];sent[1]=goal[1];
  }
  assert(!torque.travelLimited && std::hypot(torque.requestedNm[0]-torque.allocatedNm[0],
                                            torque.requestedNm[1]-torque.allocatedNm[1])<.003f);

  g.travel={{1390,1450},{1610,1550},true};
  torque=torqueAt(65,.1f);
  sent[0]=1500;sent[1]=1500;
  for(uint64_t t=10000;t<=500000;t+=10000){
    assert(torque.update(g,t,upright,gyro,sent,goal));
    checkBounds(g.travel,goal);
    sent[0]=goal[0];sent[1]=goal[1];
  }
  assert(torque.travelLimited && torque.limited && !torque.rewinding());
  assert(sent[0]==g.travel.high[0] || sent[0]==g.travel.low[0]);

  g.travel={{1170,1420},{2388,1580},true};
  torque=torqueAt(350,.05f);
  sent[0]=g.travel.high[0];sent[1]=1500;
  const int home=GimbalPid::angleToUs(g.azimuthZero,0);
  bool rewind=false,resumed=false;
  int homeTicks=0;
  for(uint64_t t=10000;t<=3200000;t+=10000){
    assert(torque.update(g,t,upright,gyro,sent,goal));
    checkBounds(g.travel,goal);
    assert(torque.throttlePct>=50);
    if(torque.rewinding()){rewind=true;if(sent[0]==home)++homeTicks;}
    else if(rewind && sent[0]<home){resumed=true;break;}
    sent[0]=goal[0];sent[1]=goal[1];
  }
  assert(rewind&&resumed&&homeTicks>=15);
  std::puts("PASS direct calibration scale, reversed endpoints, mirrored route, constrained projection, preposition and home rewind");
}

