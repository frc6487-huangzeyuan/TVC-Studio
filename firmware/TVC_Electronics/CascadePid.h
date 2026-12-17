#pragma once
#include "AutoLevelPid.h"
#include <algorithm>

// 角度外环 P（1/s）输出期望倾角速度（°/s），内环 PID 输出云台纠偏角（°）。
// 这里的速度必须是 gimbalLean 的导数，不能直接拿未转换的传感器 X/Y 陀螺轴。
struct CascadeConfig {
  bool enabled=false;
  float angleKp[2]={2,2};
  PidGains rate[2]={{.3f,0,0},{.3f,0,0}};
  float maxRateDps=20,filterSeconds=.03f,integralLimitDeg=3;
  bool valid() const {
    if(!std::isfinite(maxRateDps)||maxRateDps<1||maxRateDps>90 ||
       !std::isfinite(filterSeconds)||filterSeconds<.005f||filterSeconds>.2f ||
       !std::isfinite(integralLimitDeg)||integralLimitDeg<0||integralLimitDeg>15)return false;
    for(int k=0;k<2;++k) {
      const auto &g=rate[k];
      if(!std::isfinite(angleKp[k])||angleKp[k]<=0||angleKp[k]>10 ||
         !std::isfinite(g.kp)||g.kp<=0||g.kp>10 ||
         !std::isfinite(g.ki)||g.ki<0||g.ki>2 ||
         !std::isfinite(g.kd)||g.kd<0||g.kd>2)return false;
    }
    return true;
  }
};

class CascadeAxis {
 public:
  void reset() { terms_={};targetRate_=rate_=acceleration_=0;primed_=false;lead_.reset(); }
  void prime(float angle,float rate) {
    reset();rate_=rate;primed_=true;lead_.prime(angle);
  }
  bool update(const CascadeConfig &c,int axis,const PhaseLeadConfig &lead,float target,
              float angle,float measuredRate,float dt,float limit,bool allowIntegral,float residual) {
    if(!c.valid()||axis<0||axis>1||!std::isfinite(target)||!std::isfinite(angle)||
       !std::isfinite(measuredRate)||!std::isfinite(dt)||dt<.0001f||dt>.05f||
       !std::isfinite(limit)||limit<=0||!std::isfinite(residual))return false;
    if(!primed_)prime(angle,measuredRate);
    if(!lead_.update(lead,angle,dt))return false;
    const float alpha=dt/(c.filterSeconds+dt);
    const float nextRate=rate_+alpha*(measuredRate-rate_);
    // D 对测量角速度求导，目标角/目标速度跳变均不会造成 D 冲击。
    const float nextAcceleration=acceleration_+alpha*((nextRate-rate_)/dt-acceleration_);
    targetRate_=clamp(c.angleKp[axis]*AnglePid::angleDifference(target,angle+lead_.offset()),c.maxRateDps);
    const float error=targetRate_-nextRate; // 角速度差是线性量，不做 360° 环绕。
    const auto &g=c.rate[axis];
    const float p=g.kp*error,d=-g.kd*nextAcceleration;
    const float candidate=clamp(terms_.i+g.ki*error*dt,std::min(limit,c.integralLimitDeg));
    const float increment=candidate-terms_.i,requested=p+candidate+d;
    if(!std::isfinite(requested)||!std::isfinite(nextRate)||!std::isfinite(nextAcceleration))return false;
    float i=terms_.i;
    if((allowIntegral||std::fabs(candidate)<=std::fabs(i)||candidate*i<0) &&
       increment*residual<=0 && !((requested>limit&&increment>0)||(requested<-limit&&increment<0)))i=candidate;
    terms_={error,p,i,d,clamp(p+i+d,limit)};
    rate_=nextRate;acceleration_=nextAcceleration;
    return true;
  }
  const PidTerms &terms() const { return terms_; }
  float targetRate() const { return targetRate_; }
  float measurementRate() const { return rate_; }
  float phaseLeadOffset() const { return lead_.offset(); }
 private:
  static float clamp(float v,float limit) { return std::max(-limit,std::min(limit,v)); }
  PidTerms terms_{};
  float targetRate_=0,rate_=0,acceleration_=0;
  bool primed_=false;
  PhaseLeadFeedback lead_;
};
