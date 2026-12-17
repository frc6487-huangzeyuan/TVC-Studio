#include "../GimbalControl.h"
#include "../ThrustTorqueControl.h"
#include <cassert>
#include <cstdio>

bool near(float a,float b,float epsilon=.001f){return std::fabs(a-b)<epsilon;}
GimbalConfig config(){return {{.6f,0,.12f},{.6f,0,.12f},15,3,.03f,180,1,-1,100,50000};}
int main(){
  // 用姿态积分的数值差分独立核对陀螺→倾角速度，而不是重复被测公式。
  int directions=0;
  for(float ux:{-.3f,0.0f,.3f})for(float uy:{-.3f,0.0f,.3f})
    for(const auto gyro:{AttitudeVec3{10,0,0},AttitudeVec3{0,10,0},AttitudeVec3{3,-4,7}}){
      Attitude a;assert(a.initializeFromAccel(ux,uy,std::sqrt(1-ux*ux-uy*uy)));
      float x0,y0,x1,y1,vx,vy;const float g[3]={gyro.x,gyro.y,gyro.z};
      assert(gimbalLean(a.rotation(),x0,y0)&&gimbalLeanRates(a.rotation(),g,vx,vy));
      assert(a.update(g[0],g[1],g[2],0,0,1,.001f,false));
      assert(gimbalLean(a.rotation(),x1,y1));
      assert(near((x1-x0)/.001f,vx,.015f)&&near((y1-y0)/.001f,vy,.015f));++directions;
    }
  Attitude upright;assert(upright.initializeFromAccel(0,0,1));
  float x,y;const float gx[3]={10,0,0},gy[3]={0,10,0},bad[3]={NAN,0,0};
  assert(gimbalLeanRates(upright.rotation(),gx,x,y)&&near(x,-10)&&near(y,0));
  assert(gimbalLeanRates(upright.rotation(),gy,x,y)&&near(x,0)&&near(y,10));
  assert(!gimbalLeanRates(upright.rotation(),bad,x,y));

  CascadeConfig c;CascadeAxis a;
  assert(c.valid());a.prime(0,0);
  assert(a.update(c,0,{},10,0,0,.01f,15,true,0));
  assert(near(a.targetRate(),20)&&near(a.terms().output,6));
  a.prime(0,30);assert(a.update(c,0,{},10,0,30,.01f,15,true,0));
  assert(a.terms().output<0); // 尚未到目标，但速度超过期望，内环已经制动。
  a.prime(0,-30);assert(a.update(c,0,{},-10,0,-30,.01f,15,true,0));
  assert(a.terms().output>0);
  a.prime(0,400);assert(a.update(c,0,{},0,0,400,.01f,15,true,0));
  assert(a.terms().error<-300&&a.terms().output==-15); // 不错误环绕到正方向。
  c.rate[0].kd=.2f;a.prime(0,0);
  assert(a.update(c,0,{},10,0,0,.01f,15,true,0)&&a.terms().d==0);
  assert(a.update(c,0,{},-10,0,0,.01f,15,true,0)&&a.terms().d==0);
  c.rate[0]={.3f,1,0};a.prime(0,0);
  for(int k=0;k<300;++k)assert(a.update(c,0,{},5,0,0,.01f,15,true,1));
  assert(a.terms().i==0); // 正残差拒绝继续推大的积分。
  for(int k=0;k<300;++k)assert(a.update(c,0,{},-5,0,0,.01f,15,true,1));
  assert(near(a.terms().i,-3)); // 反方向仍可消除偏置，受独立积分限幅约束。
  const float saved=a.terms().i;
  for(int k=0;k<30;++k)assert(a.update(c,0,{},-5,0,0,.01f,15,false,0));
  assert(a.terms().i==saved);
  a.reset();assert(a.terms().output==0&&a.measurementRate()==0&&a.targetRate()==0);
  assert(!a.update(c,0,{},0,0,NAN,.01f,15,true,0));
  assert(!a.update(c,0,{},0,0,0,.06f,15,true,0));
  c.filterSeconds=0;assert(!c.valid());
  c=CascadeConfig{};c.maxRateDps=0;assert(!c.valid());
  c=CascadeConfig{};c.rate[1].kp=NAN;assert(!c.valid());

  auto cfg=config();cfg.cascade.enabled=true;
  GimbalPid p(cfg);assert(p.configurationValid());
  int actual[2]={1500,1500},goal[2]={1500,1500};
  assert(p.updateTargeted(10000,10,0,0,0,actual,goal,true)==GimbalPid::INVALID);
  assert(p.updateTargeted(10000,10,0,0,0,actual,goal,true,0,0)==GimbalPid::WAITING);
  assert(p.updateTargeted(20000,10,0,0,0,actual,goal,true,0,0)==GimbalPid::UPDATED);
  assert(near(p.cascade(0).terms().output,6)&&near(p.cascade(1).terms().output,0));
  assert(near(p.measurementRate(0),0)&&goal[1]>1500);
  p.reset();assert(p.cascade(0).terms().output==0&&p.dt()==0);
  cfg.model.enabled=true;cfg.model.inverse[0]=cfg.model.inverse[3]=1;
  assert(!GimbalPid(cfg).configurationValid());

  // 喷气/吸气沿既有向量分配镜像，不能在角速度反馈中再反一次。
  for(int sign:{-1,1})for(int axis:{0,1}){
    cfg=config();cfg.cascade.enabled=true;cfg.thrustSign=sign;
    GimbalPid pid(cfg);actual[0]=actual[1]=1500;
    const float tx=axis==0?5:0,ty=axis==1?5:0;
    pid.updateTargeted(10000,tx,ty,0,0,actual,goal,true,0,0);
    for(int k=2;k<=200;++k){
      assert(pid.updateTargeted(k*10000,tx,ty,0,0,actual,goal,true,0,0)==GimbalPid::UPDATED);
      actual[0]=goal[0];actual[1]=goal[1];
    }
    const float az=(GimbalPid::usToAngle(goal[0],0)-180)*.01745329252f;
    const float el=GimbalPid::usToAngle(goal[1],1)-135;
    assert(near(el*std::cos(az),sign*(axis==0?3:0),.15f));
    assert(near(el*std::sin(az),sign*(axis==1?-3:0),.15f));
  }
  std::printf("Cascade passed: %d independent gyro/tilt derivative cases; braking, no D kick, linear rate, antiwindup, reset, allocation and conflicts. No physical convergence test.\n",directions);
}
