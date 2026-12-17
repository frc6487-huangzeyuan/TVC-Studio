#include "../ThrustTorqueControl.h"
#include <cassert>
#include <cstdio>
#include <chrono>

static constexpr float RAD=.0174532925199433f;
static ReachableTorqueConfig experimentConfig(int mode) {
  ReachableTorqueConfig c;c.mode=mode;c.inertia[0]=.02f;c.inertia[1]=.03f;
  c.disturbanceLimitNm=.2f;return c;
}
static GimbalConfig geometry() {
  GimbalConfig g{{1,0,0},{1,0,0},25,3,.03f,180,1,-1,3,50000};
  g.travel.calibrated=true;g.travel.low[0]=1500;g.travel.high[0]=2500;
  g.travel.low[1]=1315;g.travel.high[1]=1685;return g;
}
static ThrustTorqueConfig torqueConfig() {
  ThrustTorqueConfig c;c.fullTorqueNm=3;c.basePct=25;c.maximumPct=60;
  c.gains[0]=c.gains[1]={.02f,0,.01f};return c;
}
int main() {
  auto g=geometry();auto c=experimentConfig(2);
  assert(ReachableTorqueConfig{}.valid(0));assert(c.valid(3));
  auto bad=c;bad.inertia[0]=0;assert(!bad.valid(3));
  bad=c;bad.inertia[1]=NAN;assert(!bad.valid(3));
  bad=c;bad.horizonSeconds=.123f;assert(!bad.valid(3));
  bad=c;bad.mode=3;assert(!bad.valid(3));
  bad=c;bad.disturbanceLimitNm=4;assert(!bad.valid(3));
  puts("PASS experiment validation and explicit measured-inertia requirement");
  {
    ReachableTorque observer;observer.config=experimentConfig(1);
    int sent[2]={1500,1500};float rate[2]={},ff[2]={};
    assert(observer.observe(g,3,0,sent,0,rate,ff));
    for(int i=0;i<400;++i) {
      rate[0]+=.1f/.02f*.01f/RAD;rate[1]-=.05f/.03f*.01f/RAD;
      assert(observer.observe(g,3,.01f,sent,0,rate,ff));
    }
    assert(std::fabs(observer.disturbanceNm[0]-.1f)<.0001f);
    assert(std::fabs(observer.disturbanceNm[1]+.05f)<.0001f);
    assert(observer.compensationNm[0]<0&&observer.compensationNm[1]>0);
    observer.reset();assert(observer.disturbanceNm[0]==0&&observer.compensationNm[1]==0);
  }
  puts("PASS known two-axis residual, compensation sign and stop reset");
  {
    ReachableTorque observer;observer.config=experimentConfig(1);
    int sent[2]={1500,1500};float rate[2]={},ff[2]={.03f,-.02f};
    assert(observer.observe(g,3,0,sent,0,rate,ff));
    for(int i=0;i<250;++i) {
      // 命令持续限速且有滞后；“真实”响应只用于数学配对检查，不是实物模型验证。
      sent[0]=1500+std::min(i*3,400);sent[1]=1500+std::min(i*2,160);
      auto next=observer.state;float before[2],after[2];
      ReachableTorque::torque(g,3,next,before);observer.advance(next,sent,.4f,.01f);
      ReachableTorque::torque(g,3,next,after);
      for(int k=0;k<2;++k)rate[k]+=(.5f*(before[k]+after[k])-ff[k])/observer.config.inertia[k]*.01f/RAD;
      const bool fresh=i%3==2;
      float heldRate[2]={}; // 保持期间禁止更新速度观测，输入冲量继续累计。
      assert(observer.observe(g,3,.01f,sent,.4f,fresh?rate:heldRate,ff,fresh));
      assert(std::fabs(observer.disturbanceNm[0])<.00002f&&std::fabs(observer.disturbanceNm[1])<.00002f);
    }
    // 大扰动按向量幅度截断，不能积成恢复后待释放的队列。
    for(int i=0;i<100;++i){rate[0]+=500;assert(observer.observe(g,3,.01f,sent,.4f,rate,ff));}
    assert(observer.observerClipped&&std::hypot(observer.disturbanceNm[0],observer.disturbanceNm[1])<=.200001f);
  }
  puts("PASS applied-input timing, lag/slew not treated as external load, known feedforward and bounded residual");
  AttitudeMatrix upright{};for(int k=0;k<3;++k)upright.m[k][k]=1;
  unsigned searched=0,improved=0;double improvement=0;
  const auto start=std::chrono::steady_clock::now();
  for(int sign:{-1,1})for(int az:{1510,1700,2000,2300,2490})
    for(int el:{1330,1500,1670})for(int target:{-10,0,10}) {
      auto map=g;map.thrustSign=float(sign);
      ThrustTorqueControl controller;assert(controller.configure(torqueConfig()));
      assert(controller.configureExperiment(c));assert(controller.setTarget(float(target),float(10-target)));
      int sent[2]={az,el},goal[2];TorqueEscStep esc{1500,1700,1560,5};
      const float gyro[3]={-8,5,0};
      for(uint64_t time=10000;time<=60000;time+=10000) {
        assert(controller.update(map,time,upright,gyro,sent,goal,&esc));
        for(int k=0;k<2;++k) {
          assert(goal[k]>=map.travel.low[k]&&goal[k]<=map.travel.high[k]);
          assert(std::abs(goal[k]-sent[k])<=map.stepUs);
          assert(std::isfinite(controller.allocatedNm[k]));
        }
        assert(controller.throttlePct>=0&&controller.throttlePct<=60);
        const auto &e=controller.experiment();
        if(e.candidates) {
          ++searched;assert(e.candidates==16&&e.score<=e.baselineScore+1e-5f);
          if(e.baselineScore-e.score>1e-5f){++improved;improvement+=e.baselineScore-e.score;}
        }
        sent[0]=goal[0];sent[1]=goal[1];esc.sent=esc.nextUs(controller.throttlePct);
      }
      controller.reset();assert(controller.experiment().disturbanceNm[0]==0&&controller.experiment().candidates==0);
    }
  assert(searched>100&&improved>0);
  const auto micros=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
  printf("PASS direction matrix: %u searches, %u lower predicted costs, total cost reduction %.6f; host wall %.1f us/search including setup\n",searched,improved,improvement,micros/searched);
  {
    ThrustTorqueControl controller;assert(controller.configure(torqueConfig()));
    assert(controller.configureExperiment(experimentConfig(1)));
    auto invalid=c;invalid.inertia[0]=0;
    assert(!controller.configureExperiment(invalid)&&controller.experiment().config.mode==1);
    int sent[2]={1500,1500},goal[2];const float gyro[3]={};
    assert(!controller.update(g,10000,upright,gyro,sent,goal));
    TorqueEscStep esc{1500,1700,1500,5};
    assert(controller.update(g,10000,upright,gyro,sent,goal,&esc));
    assert(controller.experiment().candidates==0);
    assert(!controller.update(g,10000,upright,gyro,sent,goal,&esc));
    assert(!controller.update(g,70000,upright,gyro,sent,goal,&esc));
    assert(controller.configure(torqueConfig())&&controller.experiment().config.mode==1);
    assert(controller.configureExperiment(ReachableTorqueConfig{}));
    assert(controller.experiment().config.mode==0);
  }
  puts("PASS DOB-only ablation, config preservation, stale samples, missing actuator input and disable");
}
