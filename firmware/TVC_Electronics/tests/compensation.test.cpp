#include "../Compensation.h"
#include "../GimbalControl.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static bool near(float a,float b,float eps=.0005f){return std::fabs(a-b)<eps;}
int main(){
  CompensationConfig c;
  assert(c.valid()&&!c.enabled);
  // 非默认参数必须真正被估计器使用：限速1°/s、增益1/s、死区0.2°、0.01s。
  c.enabled=true;c.gain=1;c.limitDeg=3;c.deadbandDeg=.2f;c.leakPerSecond=0;c.rateLimitDps=1;
  assert(c.valid());
  CompensationEstimator e;e.configure(c);
  assert(e.update(2,0,.01f,0,0,true,false));
  assert(near(e.estimate[0],.01f)); // 错误2°减死区0.2°后需求1.8°/s，被限速截到0.01°
  assert(e.update(-1,0,.01f,0,0,true,false));
  assert(near(e.estimate[0],.002f)); // 下一拍误差-1°扣死区0.2°后为-0.008，从0.01减到0.002
  // 死区内不学习；饱和从零开始也必须冻结同向增量。
  e.reset();assert(e.update(.1f,0,.01f,0,0,true,false)&&near(e.estimate[0],0));
  assert(e.update(-5,0,.01f,-1,0,true,true)&&near(e.estimate[0],0));
  assert(e.update(-5,0,.01f,-1,0,true,true)&&near(e.estimate[0],0));
  // 解除饱和才允许学习；反向受限残差不阻止回退。
  assert(e.update(-5,0,.01f,0,0,true,false)&&e.estimate[0]<0);
  const float learned=e.estimate[0];
  assert(e.update(5,0,.01f,-1,0,true,true)&&e.estimate[0]>learned);
  const float positive=e.estimate[0];
  assert(e.update(-5,0,.01f,1,0,true,true)&&e.estimate[0]<positive);
  // 幅值上限与泄漏：无穷时长后不越过3°。
  e.reset();for(int i=0;i<20000;++i)assert(e.update(10,0,.01f,0,0,true,false));
  assert(near(std::hypot(e.estimate[0],e.estimate[1]),3,.01f));
  e.config.leakPerSecond=1;for(int i=0;i<10000;++i)assert(e.update(0,0,.01f,0,0,true,false));
  assert(near(std::hypot(e.estimate[0],e.estimate[1]),0,.001f));
  // 目标过渡期间只允许原有泄漏，不能把跟随误差学成新的配平。
  e.reset();e.config.leakPerSecond=0;
  assert(e.update(2,0,.01f,0,0,true,false));
  const float beforeHold=e.estimate[0];assert(beforeHold>0);
  e.config.leakPerSecond=1;
  for(int i=0;i<5;++i)assert(e.update(10,0,.01f,0,0,true,false,false));
  assert(e.estimate[0]<beforeHold&&e.estimate[0]>0);
  e.config.leakPerSecond=0;

  // 角度 PID 目标从 0 跳到 10°：未接近目标并静止前不新增补偿；
  // 达到新的静态工作点后，真实稳态误差仍能继续学习。
  {
    GimbalConfig g{{1,0,0},{1,0,0},15,3,.03f,180,1,1,10,50000};
    g.compensation=c;g.compensation.gain=10;g.compensation.rateLimitDps=10;
    g.compensation.limitDeg=3;g.compensation.deadbandDeg=.2f;g.compensation.leakPerSecond=0;
    GimbalPid pid(g);
    int actual[2]={1500,1500},goal[2]={1500,1500};
    assert(pid.updateTargeted(1000000,0,0,0,0,actual,goal)==GimbalPid::WAITING);
    assert(pid.updateTargeted(1010000,0,0,0,0,actual,goal)==GimbalPid::UPDATED);
    actual[0]=goal[0];actual[1]=goal[1];
    uint64_t t=1020000;
    for(int i=0;i<50;++i){
      assert(pid.updateTargeted(t,10,0,0,0,actual,goal)==GimbalPid::UPDATED);
      actual[0]=goal[0];actual[1]=goal[1];t+=10000;
    }
    assert(near(pid.compensationEstimate(0),0)&&near(pid.compensationEstimate(1),0));
    for(int i=0;i<20;++i){
      assert(pid.updateTargeted(t,10,0,8,0,actual,goal)==GimbalPid::UPDATED);
      actual[0]=goal[0];actual[1]=goal[1];t+=10000;
    }
    assert(near(pid.compensationEstimate(0),0));
    for(int i=0;i<150;++i){
      assert(pid.updateTargeted(t,10,0,8,0,actual,goal)==GimbalPid::UPDATED);
      actual[0]=goal[0];actual[1]=goal[1];t+=10000;
    }
    assert(pid.compensationEstimate(0)>.3f&&pid.compensationEstimate(0)<=3.01f);
  }

  // 真实 GimbalPid 路径：非默认估计参数生效，且 signX=±1 时输出方向翻转。
  for(float sign : {1.0f,-1.0f}){
    GimbalConfig g{{0,0,0},{0,0,0},15,0,.03f,180,sign,1,25,50000};
    g.compensation=c;g.compensation.gain=10;g.compensation.rateLimitDps=10;
    g.compensation.limitDeg=3;g.compensation.deadbandDeg=.2f;g.compensation.leakPerSecond=0;
    GimbalPid pid(g);
    int actual[2]={GimbalPid::angleToUs(180,0),GimbalPid::angleToUs(135,1)};
    int target[2]={actual[0],actual[1]};
    assert(pid.updateTargeted(10000,0,0,0,0,actual,target)==GimbalPid::WAITING);
    for(uint64_t t=20000;t<=500000;t+=10000){
      assert(pid.updateTargeted(t,0,0,-2,0,actual,target)==GimbalPid::UPDATED);
      actual[0]=target[0];actual[1]=target[1];
      if(std::fabs(pid.compensationEstimate(0))>=1.2f)break;
    }
    const float est=pid.compensationEstimate(0);
    assert(est>1.0f&&est<=3.01f); // 非默认参数加载，确实越过1°方向滞回
    if(sign>0)assert(target[1]>GimbalPid::angleToUs(135,1));
    else assert(target[1]<GimbalPid::angleToUs(135,1));
  }
  std::puts("PASS compensation non-default config, saturation freeze/recovery, bounds and both output signs");
}
