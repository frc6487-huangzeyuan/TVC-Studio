#pragma once
#include <cmath>
#include <cstdint>

// 重力方向 u 的机体 Z 分量导数为 (gyro × u) 的相反数。
inline float outwardTiltRateDps(const float up[3],const float gyroDps[3]) {
  const float horizontal=std::hypot(up[0],up[1]);
  return horizontal>.001f?std::fmax(0.f,(gyroDps[0]*up[1]-gyroDps[1]*up[0])/horizontal):0.f;
}

// 油门百分比是“停止脉宽→正向最大脉宽”的比例，不是测得的 RPM 或推力。
struct TiltThrottleConfig {float base=0,gain=1,maximum=30,deadband=2,ramp=10,rateGain=0;};
class TiltThrottle {
 public:
  TiltThrottleConfig config;
  float requested=0,percent=0,tilt=0,rate=0;
  bool valid()const{
    const auto &c=config;
    return std::isfinite(c.base)&&std::isfinite(c.gain)&&std::isfinite(c.maximum)&&std::isfinite(c.deadband)&&std::isfinite(c.ramp)&&std::isfinite(c.rateGain)&&
      c.base>=0&&c.base<=c.maximum&&c.maximum<=100&&c.maximum>0&&c.gain>=0&&c.gain<=5&&c.deadband>=0&&c.deadband<=30&&c.ramp>=1&&c.ramp<=100&&c.rateGain>=0&&c.rateGain<=5;
  }
  void reset(){requested=percent=tilt=rate=0;previousUs_=0;}
  // 使用合倾角向外增长的速率；回正、绕纵轴转动均不增加油门。
  bool update(uint64_t now,float bodyZWorldZ,bool fresh,float tiltRateDps=0){
    if(!valid()||!std::isfinite(bodyZWorldZ)||!std::isfinite(tiltRateDps)||tiltRateDps<0||!now)return false;
    const float z=bodyZWorldZ<-1?-1:bodyZWorldZ>1?1:bodyZWorldZ;
    tilt=std::acos(z)*57.29577951308232f;
    return updateMagnitude(now,tilt,tiltRateDps,fresh);
  }
  // 普通姿态模式的油门幅度调度，不是带推力传感器的牛顿单位闭环。
  // errorDeg=|目标-实测|，errorRate 为正表示误差扩大，负表示正在收敛。
  // 输入单位为度、度/秒；完整调用、两级限速和模式互斥见
  // docs/oscillation-review-20261129.md 的“推力控制逻辑”。
  bool updateTarget(uint64_t now,float errorDeg,float errorRateDps,bool fresh){
    if(!std::isfinite(errorDeg)||errorDeg<0||!std::isfinite(errorRateDps)||!now)return false;
    tilt=errorDeg;
    return updateMagnitude(now,errorDeg,errorRateDps,fresh);
  }
 private:
  bool updateMagnitude(uint64_t now,float errorDeg,float errorRateDps,bool fresh){
    if(!valid())return false;
    rate=errorRateDps;
    const float error=errorDeg>config.deadband?errorDeg-config.deadband:0;
    // 基础油门是联动运行时的请求下限。收敛可以减小增量，不能因负速率
    // 把请求降到基础值以下，否则需要 D 项制动时可能先失去推力控制能力。
    // 启动仍从零限速上升；停止、故障和复位仍可直接清零。
    requested=std::fmax(config.base,std::fmin(config.maximum,
      config.base+config.gain*error+config.rateGain*errorRateDps));
    if(!previousUs_){previousUs_=now;return true;}
    if(now<previousUs_||now-previousUs_>50000)return false;
    const float step=config.ramp*float(now-previousUs_)/1e6f;
    // 历史姿态可保持当前指令或降油门，但不能在缺少新测量时继续加油门。
    const float target=fresh?requested:std::fmin(requested,percent);
    percent+=std::fmax(-step,std::fmin(step,target-percent));
    previousUs_=now;return true;
  }
 public:
  int pulse(int stop,int forwardMax)const{return int(std::lround(stop+(forwardMax-stop)*percent/100.0f));}
 private:
  uint64_t previousUs_=0;
};
