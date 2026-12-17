#include "../GimbalControl.h"
#include "../ThrustTorqueControl.h"
#include <cassert>
#include <cstdio>

int main() {
  PhaseLeadConfig enabled{true,.08f,.04f};
  assert(enabled.valid());
  for(auto invalid:{PhaseLeadConfig{true,.01f,.02f},PhaseLeadConfig{true,.5f,.01f},
                    PhaseLeadConfig{true,NAN,.02f},PhaseLeadConfig{true,.02f,0}})assert(!invalid.valid());
  PhaseLeadFeedback lead;
  lead.prime(12);
  for(int k=0;k<100;++k){assert(lead.update(enabled,12,.01f));assert(lead.offset()==0);}
  lead.prime(0);
  for(int k=1;k<=500;++k)assert(lead.update(enabled,k*.1f,.01f));
  assert(std::fabs(lead.offset()-.4f)<.0001f); // 10°/s 匀速下超前量=(Tz-Tp)*10。
  lead.prime(179.9f);assert(lead.update(enabled,-179.9f,.01f));
  assert(std::fabs(lead.offset())<.2f); // 角度跨界只有0.2°变化，不能当作整圈脉冲。
  lead.reset();assert(lead.update(enabled,25,.01f)&&lead.offset()==0);
  assert(!lead.update(enabled,0,.1f));

  // 与独立的双线性变换频响核对；不使用台架物理仿真或硬件。
  for(double hz:{.5,2.8,10.}) {
    lead.prime(0);
    constexpr double dt=.01,pi=3.141592653589793;
    double sine=0,cosine=0;
    for(int k=1;k<=4000;++k) {
      const double angle=2*pi*hz*k*dt;
      const float measurement=std::sin(angle);
      assert(lead.update(enabled,measurement,dt));
      if(k>2000){const double feedback=measurement+lead.offset();sine+=feedback*std::sin(angle);cosine+=feedback*std::cos(angle);}
    }
    const double omega=2/dt*std::tan(pi*hz*dt);
    const double expectedGain=std::sqrt((1+std::pow(.08*omega,2))/(1+std::pow(.04*omega,2)));
    const double expectedPhase=std::atan(.08*omega)-std::atan(.04*omega);
    const double gain=std::hypot(sine,cosine)/1000,phase=std::atan2(cosine,sine);
    assert(std::fabs(gain-expectedGain)<.0001&&std::fabs(phase-expectedPhase)<.0001);
    std::printf("PASS %.1f Hz: gain %.5f, phase +%.3f deg (discrete feedback branch)\n",hz,gain,phase*180/pi);
  }

  AnglePid raw({.6f,.1f,.12f},50,3,.03f),ahead({.6f,.1f,.12f},50,3,.03f,enabled);
  raw.prime(0);ahead.prime(0);
  for(int k=1;k<=20;++k) {
    assert(raw.update(5,k*.1f,.01f,-50,50));
    assert(ahead.update(5,k*.1f,.01f,-50,50));
    assert(raw.terms().error==ahead.terms().error);
    assert(raw.terms().d==ahead.terms().d&&raw.terms().i==ahead.terms().i);
    assert(raw.measurementRate()==ahead.measurementRate()); // 推力联动不使用超前后的虚构速率。
    assert(ahead.terms().p<raw.terms().p);
  }
  ahead.prime(0);
  assert(ahead.update(10,0,.01f,-50,50)&&ahead.phaseLeadOffset()==0&&ahead.terms().d==0);
  GimbalConfig c{{.6f,0,.12f},{.6f,0,.12f},15,3,.03f,180,1,1,25,50000};
  c.phaseLead=enabled;
  GimbalPid gimbal(c);int sent[2]={1500,1500},goal[2]={1500,1500};
  assert(gimbal.update(10000,0,0,sent,goal)==GimbalPid::WAITING);
  assert(gimbal.update(20000,.1f,0,sent,goal)==GimbalPid::UPDATED);
  const float held=gimbal.x().phaseLeadOffset();
  assert(held>0&&gimbal.update(20000,20,0,sent,goal)==GimbalPid::WAITING&&gimbal.x().phaseLeadOffset()==held);
  gimbal.reset();assert(gimbal.x().phaseLeadOffset()==0);
  ThrustTorqueControl torque;ThrustTorqueConfig tc;
  tc.fullTorqueNm=4;tc.basePct=25;tc.maximumPct=60;tc.gains[0]=tc.gains[1]={.2f,0,0};
  assert(torque.configure(tc));
  Attitude a;assert(a.initializeFromAccel(0,0,1));const float gyro[3]={-10,0,0};
  assert(torque.update(c,10000,a.rotation(),gyro,sent,goal));
  assert(a.update(-10,0,0,0,0,1,.01f,false));
  assert(torque.update(c,20000,a.rotation(),gyro,sent,goal));
  assert(torque.phaseLeadOffset(0)>0&&std::fabs(torque.phaseLeadOffset(1))<.0001f);
  std::puts("PASS DC/ramp/wrap/reset/target step, unchanged I/D/raw rate, duplicate samples, both controller paths");
}
