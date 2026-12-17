#pragma once
#include <cmath>

// 角度比例反馈的一阶超前环节 H(s)=(1+Tz*s)/(1+Tp*s)，时间单位秒。
// 不对目标做超前，不改变姿态遥测；直流增益1，高频增益Tz/Tp。
struct PhaseLeadConfig {
  bool enabled=false;
  float zeroSeconds=.08f, poleSeconds=.04f;
  bool valid() const {
    return std::isfinite(zeroSeconds)&&std::isfinite(poleSeconds)&&
      poleSeconds>=.005f&&zeroSeconds>=poleSeconds&&zeroSeconds<=.5f&&
      zeroSeconds<=4*poleSeconds;
  }
};

class PhaseLeadFeedback {
 public:
  void reset() { previous_=rate_=offset_=0;primed_=false; }
  void prime(float angle) { reset();previous_=angle;primed_=true; }
  float offset() const { return offset_; }
  bool update(const PhaseLeadConfig &config,float angle,float dt) {
    if(!config.valid()||!std::isfinite(angle)||!std::isfinite(dt)||dt<=0||dt>.05f)return false;
    if(!primed_){prime(angle);return true;}
    // Tustin 离散化 s/(1+Tp*s)，角度差先解卷绕，避免±180°处的假脉冲。
    const float delta=std::remainder(angle-previous_,360.f);
    if(config.enabled) {
      const float denominator=2*config.poleSeconds+dt;
      rate_=((2*config.poleSeconds-dt)*rate_+2*delta)/denominator;
      offset_=(config.zeroSeconds-config.poleSeconds)*rate_;
    } else rate_=offset_=0;
    previous_=angle;
    return std::isfinite(offset_);
  }
 private:
  float previous_=0,rate_=0,offset_=0;
  bool primed_=false;
};
