#pragma once
#include <cmath>

// 普通姿态控制可选的重心偏移等效配平估计（VECTOR_PID）。
// 观测量仅为机体系倾角和执行器受限残差；不读取配重舵机指令、位置或仿真真值。
// 属于慢速、泄漏式残差配平，不是完整重心坐标辨识，也不声称独立于原有 Ki。
struct CompensationConfig {
  bool enabled=false;
  float gain=0.2f;          // 1/s，误差到等效配平增量的学习增益
  float limitDeg=4;         // 度，二维幅值上限
  float deadbandDeg=0.8f;   // 度，低于此误差不学习
  float leakPerSecond=0.05f;// 1/s，无误差时向零平滑回收
  float rateLimitDps=0.5f;  // 度/秒，估计最大变化速率
  bool valid() const {
    return std::isfinite(gain) && gain>0 && gain<=10 &&
      std::isfinite(limitDeg) && limitDeg>0 && limitDeg<=15 &&
      std::isfinite(deadbandDeg) && deadbandDeg>=0 && deadbandDeg<=limitDeg &&
      std::isfinite(leakPerSecond) && leakPerSecond>=0 && leakPerSecond<=10 &&
      std::isfinite(rateLimitDps) && rateLimitDps>0 && rateLimitDps<=10;
  }
};

class CompensationEstimator {
 public:
  CompensationConfig config{};
  float estimate[2]={0,0};

  void reset() { estimate[0]=estimate[1]=0; }
  void configure(const CompensationConfig &c) { config=c; reset(); }

  // errorX/errorY：与角度 PID 同一误差输入（度）。
  // residualX/Y：GimbalPid 在饱和后按实际已发指令回算的有符号残差。
  // 仅有受限残差与估计同向时冻结增加，反方向回退始终允许；泄漏始终有效。
  bool update(float errorX,float errorY,float dt,
              float residualX,float residualY,
              bool enabled,bool limited,bool learn=true) {
    if(!config.valid() || !std::isfinite(errorX) || !std::isfinite(errorY) ||
       !std::isfinite(residualX) || !std::isfinite(residualY) ||
       !std::isfinite(dt) || dt<=0 || dt>.05f) return false;
    if(!enabled) {
      // 模式停用不继续学习，并释放旧估计，防止换用基线时残留配平偏置。
      reset();
      return true;
    }
    if(!config.enabled) return true;
    const float deadband=config.deadbandDeg;
    const float magnitude=std::hypot(errorX,errorY);
    float demand[2]={0,0};
    if(learn && magnitude>deadband) {
      const float scale=(magnitude-deadband)/magnitude;
      demand[0]=config.gain*errorX*scale;
      demand[1]=config.gain*errorY*scale;
    }
    float next[2];
    const float decay=1.0f/(1.0f+config.leakPerSecond*dt);
    for(int k=0;k<2;++k) {
      const float residual=k?residualY:residualX;
      const float drive=demand[k]*dt;
      // 饱和时只阻止新增学习与受限残差同向的分量；允许任何回退/泄漏。
      // 以本拍学习增量判断，不能用 estimate 乘 residual，否则初值为零时
      // 仍会持续积累到饱和外侧。
      const float allowedDrive=(limited && std::fabs(residual)>.0675f &&
                                drive*residual>0) ? 0.0f : drive;
      float candidate=(estimate[k]+allowedDrive)*decay;
      next[k]=std::isfinite(candidate)?candidate:estimate[k];
    }
    const float dx=next[0]-estimate[0],dy=next[1]-estimate[1];
    const float step=std::hypot(dx,dy);
    const float maxStep=config.rateLimitDps*dt;
    if(step>maxStep) { const float scale=maxStep/step; next[0]=estimate[0]+dx*scale;next[1]=estimate[1]+dy*scale; }
    const float length=std::hypot(next[0],next[1]);
    if(length>config.limitDeg) { const float scale=config.limitDeg/length; next[0]*=scale;next[1]*=scale; }
    estimate[0]=next[0];estimate[1]=next[1];
    return std::isfinite(estimate[0]) && std::isfinite(estimate[1]);
  }
};
