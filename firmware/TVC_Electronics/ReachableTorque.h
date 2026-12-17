#pragma once
#include "GimbalControl.h"

// 实验：0 原分配器，1 同一观测器+原分配器，2 同一观测器+短时方向选择。
// 惯量是台架倾角广义坐标附近的实测等效惯量（kg·m²），不是仿真 CAD 默认值。
struct ReachableTorqueConfig {
  int mode=0;
  float inertia[2]={0,0}, disturbanceLimitNm=0;
  float observerSeconds=.15f,horizonSeconds=.12f;
  float servoSeconds=.06f,motorSeconds=.08f,servoSpeedDps=180;
  bool valid(float fullTorque) const {
    if(mode<0||mode>2||!range(observerSeconds,.03f,.5f)||!range(horizonSeconds,.04f,.24f)||
       !range(servoSeconds,.01f,.5f)||!range(motorSeconds,.01f,.5f)||
       !range(servoSpeedDps,1,720)||
       std::fabs(horizonSeconds*100-std::round(horizonSeconds*100))>.001f)return false;
    for(float j:inertia)if(!range(j,mode?1e-6f:0,100))return false;
    return range(disturbanceLimitNm,mode?1e-6f:0,mode?fullTorque:1000);
  }
 private:
  static bool range(float x,float lo,float hi) { return std::isfinite(x)&&x>=lo&&x<=hi; }
};

struct TorqueActuatorEstimate {
  float servoUs[2]={1500,1500},fraction=0;
};

class ReachableTorque {
 public:
  ReachableTorqueConfig config{};
  TorqueActuatorEstimate state{};
  float disturbanceNm[2]{},appliedNm[2]{},compensationNm[2]{};
  float predictedNm[2]{},score=0,baselineScore=0;
  unsigned candidates=0;
  bool observerClipped=false;

  void reset() {
    state={};primed_=false;elapsed_=0;score=baselineScore=0;candidates=0;observerClipped=false;
    for(int k=0;k<2;++k)disturbanceNm[k]=appliedNm[k]=compensationNm[k]=
      predictedNm[k]=previousRate_[k]=previousFeedforward_[k]=impulse_[k]=0;
  }

  // sent 是刚过去一个控制区间内已发送并保持的指令；不使用本拍未来的 goal。
  // appliedNm 为执行器模型估计，不是角度/转速/力矩传感器读数。
  bool observe(const GimbalConfig &g,float fullTorque,float dt,const int sent[2],float fraction,
               const float rateDps[2],const float feedforward[2],bool newMeasurement=true) {
    if(!primed_) {
      for(int k=0;k<2;++k) {
        state.servoUs[k]=float(sent[k]);previousRate_[k]=rateDps[k];
        previousFeedforward_[k]=feedforward[k];
      }
      state.fraction=fraction;primed_=true;
      torque(g,fullTorque,state,appliedNm);return true;
    }
    float before[2];torque(g,fullTorque,state,before);
    advance(state,sent,fraction,dt);torque(g,fullTorque,state,appliedNm);
    elapsed_+=dt;
    for(int k=0;k<2;++k) {
      impulse_[k]+=.5f*(before[k]+appliedNm[k]-previousFeedforward_[k]-feedforward[k])*dt;
      previousFeedforward_[k]=feedforward[k];
    }
    // 保持的陀螺样本不能当成“真实角加速度为零”。继续积分模型输入，等新样本到达。
    if(!newMeasurement)return true;
    const float a=std::exp(-elapsed_/config.observerSeconds);
    observerClipped=false;
    for(int k=0;k<2;++k) {
      // J*q¨ = tau_applied - ff + d_residual。ff 是已有配平/重力补偿的请求符号。
      // 对速度差分及同期已施加力矩一起滤波，避免把饱和后的请求缺额当成外扰。
      const float residual=(config.inertia[k]*(rateDps[k]-previousRate_[k])*RAD-impulse_[k])/elapsed_;
      if(!std::isfinite(residual))return false;
      disturbanceNm[k]=a*disturbanceNm[k]+(1-a)*residual;
      previousRate_[k]=rateDps[k];impulse_[k]=0;
    }
    elapsed_=0;
    const float length=std::hypot(disturbanceNm[0],disturbanceNm[1]);
    if(length>config.disturbanceLimitNm) {
      observerClipped=true;
      for(float &v:disturbanceNm)v*=config.disturbanceLimitNm/length;
    }
    for(int k=0;k<2;++k)compensationNm[k]=-disturbanceNm[k];
    // 未实现的补偿没有累积队列；方向恢复后仍按当前观测值重新分配。
    return std::isfinite(disturbanceNm[0])&&std::isfinite(disturbanceNm[1]);
  }

  void advance(TorqueActuatorEstimate &s,const int command[2],float fraction,float dt) const {
    for(int k=0;k<2;++k) {
      const float usPerDeg=2000.0f/(k==0?360:270);
      const float motion=(command[k]-s.servoUs[k])*(1-std::exp(-dt/config.servoSeconds));
      const float maxStep=config.servoSpeedDps*usPerDeg*dt;
      s.servoUs[k]+=std::max(-maxStep,std::min(maxStep,motion));
    }
    s.fraction+=(fraction-s.fraction)*(1-std::exp(-dt/config.motorSeconds));
  }

  static void torque(const GimbalConfig &g,float fullTorque,const TorqueActuatorEstimate &s,float out[2]) {
    const float heading=((s.servoUs[0]-500)*.18f-g.azimuthZero)*RAD;
    const float elevation=((s.servoUs[1]-500)*.135f-ELEVATION_CENTER_DEG)*RAD;
    const float magnitude=g.thrustSign*fullTorque*s.fraction*s.fraction*std::sin(elevation);
    out[0]=magnitude*std::cos(heading)*g.signX;out[1]=magnitude*std::sin(heading)*g.signY;
  }

  // 归一化力矩误差；沿当前运动方向超过所需力矩时增加权重，保护制动。
  // 这是候选动作评分规则，不是闭环 Lyapunov 证明或全局最优求解器。
  static float trackingCost(const float actual[2],const float demand[2],const float rate[2],float scale) {
    const float ex=(actual[0]-demand[0])/scale,ey=(actual[1]-demand[1])/scale;
    const float speed=std::hypot(rate[0],rate[1]);
    const float harmful=speed>.01f?std::max(0.0f,(ex*rate[0]+ey*rate[1])/speed):0;
    return ex*ex+ey*ey+4*harmful*harmful;
  }
 private:
  static constexpr float RAD=.0174532925199433f;
  bool primed_=false;
  float previousRate_[2]{},previousFeedforward_[2]{},impulse_[2]{},elapsed_=0;
};
