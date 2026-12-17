#pragma once
#include "GimbalControl.h"
#include "ReachableTorque.h"
#define TVC_AZIMUTH_REWIND_API 1
#define TVC_TORQUE_ESC_STEP_API 1

struct ThrustTorqueConfig {
  // 100% 正向油门的推力（N）乘有效轴向力臂（m）。油门模型为 F ∝ u²。
  float fullTorqueNm=0, basePct=0, maximumPct=0;
  PidGains gains[2]{};
  // 横向在零倾角时的配平力矩与随倾角变化的重力补偿矩阵，坐标与 PID 一致。
  float trimNm[2]{}, gravityNmPerDeg[2][2]{};

  bool valid() const {
    if (!(fullTorqueNm>0 && fullTorqueNm<=1000 && basePct>0 &&
          basePct<=maximumPct && maximumPct<=100)) return false;
    for(int k=0;k<2;++k) {
      const auto &g=gains[k];
      if (!(g.kp>0 && g.kp<=100 && g.ki>=0 && g.ki<=100 && g.kd>=0 && g.kd<=100) ||
          !(std::fabs(trimNm[k])<=fullTorqueNm) ||
          !(std::fabs(gravityNmPerDeg[k][0])<=fullTorqueNm) ||
          !(std::fabs(gravityNmPerDeg[k][1])<=fullTorqueNm)) return false;
    }
    return true;
  }
};

// 使用后级实际会送出的下一拍 ESC 指令计算可分配力矩。仿真可不传硬件脉宽约束。
struct TorqueEscStep {
  int stop,max,sent,step;

  int targetUs(float percent) const {
    return stop+int(std::lround((max-stop)*percent*.01f));
  }

  int nextUs(float target) const {
    return sent+std::max(-step,std::min(step,targetUs(target)-sent));
  }

  float nextPercent(float target) const {
    return max>stop?100.0f*std::max(0,std::min(max-stop,nextUs(target)-stop))/(max-stop):0;
  }
};

class ThrustTorqueControl {
 public:
  static constexpr float TARGET_LIMIT_DEG=20;

  bool configure(const ThrustTorqueConfig &config) {
    if (!config.valid() || !experiment_.config.valid(config.fullTorqueNm)) return false;
    config_=config;
    reset();
    return true;
  }
  const ThrustTorqueConfig &config() const { return config_; }
  bool configureExperiment(const ReachableTorqueConfig &config) {
    if(!config.valid(config_.fullTorqueNm)||(config.mode&&!config_.valid()))return false;
    experiment_.config=config;reset();return true;
  }
  const ReachableTorque &experiment() const { return experiment_; }
  bool setTarget(float x,float y) {
    if (!(std::fabs(x)<=TARGET_LIMIT_DEG && std::fabs(y)<=TARGET_LIMIT_DEG)) return false;
    target_[0]=x;target_[1]=y;
    return true;
  }
  const float *target() const { return target_; }

  void reset() {
    previousUs_=0;
    rewindActive_=false;waitSeconds_=0;
    limited=false;travelLimited=false;
    throttlePct=0;
    for(int k=0;k<2;++k) { terms[k]={};rate_[k]=0;requestedNm[k]=0;allocatedNm[k]=0; }
    for(auto &lead:phaseLead_)lead.reset();
    experiment_.reset();
  }

  bool update(const GimbalConfig &g,uint64_t now,const AttitudeMatrix &r,const float gyro[3],
              const int sent[2],int goal[2],const TorqueEscStep *esc=nullptr,bool newMeasurement=true) {
    if (!config_.valid() || !g.phaseLead.valid() || !now || (previousUs_ && (now<=previousUs_ || now-previousUs_>g.maxGapUs)))
      return false;
    if(experiment_.config.mode&&(!esc||esc->max<=esc->stop||esc->step<1))return false;
    float x,y;
    if (!gimbalControlUpright(r) || !gimbalLean(r,x,y)) return false;
    // 竖直单位向量在机体系中的导数为 -ω×u；据此求两路倾角的真实角速度。
    float rateX,rateY;
    if(!gimbalLeanRates(r,gyro,rateX,rateY))return false;
    const float dt=previousUs_ ? float(now-previousUs_)*1e-6f : 0;
    if(dt==0){phaseLead_[0].prime(x);phaseLead_[1].prime(y);}
    else if(!phaseLead_[0].update(g.phaseLead,x,dt)||!phaseLead_[1].update(g.phaseLead,y,dt))return false;
    previousUs_=now;
    // 启动立即对已确认目标纠偏；运行中改目标再按参考角速度限幅。
    if (dt==0) { reference_[0]=target_[0];reference_[1]=target_[1]; }
    const float move[2]={target_[0]-reference_[0],target_[1]-reference_[1]};
    const float distance=std::hypot(move[0],move[1]);
    if (distance>0 && !rewinding()) {
      const float fraction=std::min(1.0f,TARGET_RATE_DPS*dt/distance);
      for(int k=0;k<2;++k)reference_[k]+=move[k]*fraction;
    }
    const float alpha=dt>0 ? dt/(dt+g.derivativeSeconds) : 1;
    // gimbalLean 的实物 X/Y 已交叉：X 使用 -upY，Y 使用 -upX。
    // 倾角导数必须同步交换，否则 D 项会变成交叉轴反馈而不是本轴阻尼。
    rate_[0]+=alpha*(rateX-rate_[0]);rate_[1]+=alpha*(rateY-rate_[1]);
    if(experiment_.config.mode) {
      const float rawRate[2]={rateX,rateY};
      float ff[2];
      for(int k=0;k<2;++k)ff[k]=config_.trimNm[k]+config_.gravityNmPerDeg[k][0]*x+
        config_.gravityNmPerDeg[k][1]*y;
      const float fraction=esc&&esc->max>esc->stop?
        std::max(0.0f,std::min(1.0f,float(esc->sent-esc->stop)/(esc->max-esc->stop))):0;
      if(!experiment_.observe(g,config_.fullTorqueNm,dt,sent,fraction,rawRate,ff,newMeasurement))return false;
    }
    calculate(g,x,y,rate_[0],rate_[1],dt,sent,goal,esc);
    return true;
  }

  PidTerms terms[2]{};
  float throttlePct=0, requestedNm[2]{}, allocatedNm[2]{};
  bool limited=false,travelLimited=false;
  bool rewinding() const { return rewindActive_; }
  float phaseLeadOffset(int axis) const { return phaseLead_[axis].offset(); }

 private:
  static constexpr float RAD=0.0174532925199433f;
  static constexpr float TARGET_RATE_DPS=4;
  // 没有舵机位置反馈。回位时按约 180°/s 和舵机响应估算当前方位，
  // 避免把快速发出的 PWM 提前当作已经到达的位置。
  static constexpr float HOME_SPEED_US_S=1000, HOME_RESPONSE_S=.06f;
  static constexpr float HOME_TOLERANCE_US=5, HOME_SETTLE_S=.15f;
  ThrustTorqueConfig config_{};
  float target_[2]{},reference_[2]{},rate_[2]{};
  uint64_t previousUs_=0;
  PhaseLeadFeedback phaseLead_[2];
  ReachableTorque experiment_;
  bool rewindActive_=false;
  float estimatedAzimuthUs_=0,waitSeconds_=0;

  void calculate(const GimbalConfig &g,float x,float y,float vx,float vy,float dt,
                 const int sent[2],int goal[2],const TorqueEscStep *esc) {
    const float limit=std::min(g.limit,ELEVATION_MAX_DEG-ELEVATION_CENTER_DEG)*RAD;
    const float maxFraction=config_.maximumPct*.01f;
    const float capacity=config_.fullTorqueNm*maxFraction*maxFraction*
      (g.travel.calibrated?std::max(-travelSine(g,limit,false),travelSine(g,limit,true)):std::sin(limit));
    travelLimited=false;
    const float lean[2]={x,y}, speed[2]={vx,vy};
    float baseNm[2], candidateI[2], increment[2];
    for(int k=0;k<2;++k) {
      const auto &gain=config_.gains[k];
      auto &t=terms[k];
      t.error=AnglePid::angleDifference(reference_[k],lean[k]);
      t.p=gain.kp*AnglePid::angleDifference(reference_[k],lean[k]+phaseLead_[k].offset());
      t.d=-gain.kd*speed[k];
      candidateI[k]=std::max(-capacity,std::min(capacity,t.i+gain.ki*t.error*dt));
      increment[k]=candidateI[k]-t.i;
      baseNm[k]=t.p+t.d+config_.trimNm[k]+config_.gravityNmPerDeg[k][0]*x+
                config_.gravityNmPerDeg[k][1]*y;
      if(experiment_.config.mode)baseNm[k]+=experiment_.compensationNm[k];
    }
    const float desiredX=baseNm[0]+terms[0].i,desiredY=baseNm[1]+terms[1].i;
    if (rewinding() || crossesAzimuthStop(g,limit,sent[0],desiredX,desiredY) ||
        crossesAzimuthStop(g,limit,sent[0],baseNm[0]+candidateI[0],baseNm[1]+candidateI[1])) {
      requestedNm[0]=desiredX;requestedNm[1]=desiredY;
      for(int k=0;k<2;++k)
        terms[k].output=terms[k].p+terms[k].i+terms[k].d;
      const float azimuth=rewindToHome(g,dt,sent,goal);
      // 返回途中沿可用方位投影，保留能实现的纠偏。冻结积分，直到正常跟踪恢复。
      allocateElevation(g,desiredX,desiredY,limit,azimuth,sent,goal,config_.basePct,esc);
      estimateAllocation(g,sent,goal,esc);
      experiment_.candidates=0;experiment_.score=experiment_.baselineScore=0;
      limited=true;
      return;
    }
    allocate(g,baseNm[0]+candidateI[0],baseNm[1]+candidateI[1],limit,sent,goal,esc);
    // 只阻止把不可实现力矩继续推大的积分。消除稳态偏置的反向积分仍然生效。
    bool recalculate=false;
    for(int k=0;k<2;++k) {
      if (limited && std::fabs(requestedNm[k]-allocatedNm[k])>capacity*.005f &&
          increment[k]*(requestedNm[k]-allocatedNm[k])>0) recalculate=true;
      else terms[k].i=candidateI[k];
      terms[k].output=terms[k].p+terms[k].i+terms[k].d;
    }
    if (recalculate)
      allocate(g,baseNm[0]+terms[0].i,baseNm[1]+terms[1].i,limit,sent,goal,esc);
  }

  float travelSine(const GimbalConfig &g,float limit,bool positive) const {
    const int endpoint=positive?g.travel.high[1]:g.travel.low[1];
    const float elevation=(GimbalPid::usToAngle(endpoint,1)-ELEVATION_CENTER_DEG)*RAD;
    return std::sin(positive?std::min(limit,elevation):std::max(-limit,elevation));
  }

  GimbalPid::TravelSolution travelSolution(const GimbalConfig &g,float x,float y,float limit,float current) const {
    const float maxFraction=config_.maximumPct*.01f;
    const float axial=config_.fullTorqueNm*maxFraction*maxFraction;
    const float thrustX=x*g.thrustSign,thrustY=y*g.thrustSign;
    return GimbalPid::selectTravel(thrustX*g.signX,thrustY*g.signY,current,g.azimuthZero,
      GimbalPid::usToAngle(g.travel.low[0],0),GimbalPid::usToAngle(g.travel.high[0],0),
      axial*travelSine(g,limit,false),axial*travelSine(g,limit,true));
  }

  bool crossesAzimuthStop(const GimbalConfig &g,float limit,int azimuthUs,float x,float y) const {
    const float base=config_.basePct*.01f;
    if (std::hypot(x,y)<config_.fullTorqueNm*base*base*std::sin(.15f*RAD)) return false;
    const float current=GimbalPid::usToAngle(azimuthUs,0);
    const float direction=std::atan2(y*g.thrustSign*g.signY,x*g.thrustSign*g.signX)/RAD+g.azimuthZero;
    // 有符号俯仰使 180° 周期的方向等价；先检查连续跟随是否会越过机械端点。
    const float continuous=current+std::remainder(direction-current,180.f);
    if(!g.travel.calibrated)return continuous<-.01f || continuous>360.01f;
    const float lo=GimbalPid::usToAngle(g.travel.low[0],0),hi=GimbalPid::usToAngle(g.travel.high[0],0);
    if(continuous>=lo-.01f && continuous<=hi+.01f)return false;
    const auto alternative=travelSolution(g,x,y,limit,current);
    // 只有替代解确实在初始位的另一侧才执行回位。不可达方向留在可用边缘。
    return (current-g.azimuthZero)*(alternative.azimuth-g.azimuthZero)<0 &&
           std::fabs(alternative.azimuth-current)>5;
  }

  float rewindToHome(const GimbalConfig &g,float dt,const int sent[2],int goal[2]) {
    const int home=g.travel.clamp(0,GimbalPid::angleToUs(g.azimuthZero,0));
    if (!rewindActive_) {
      rewindActive_=true;estimatedAzimuthUs_=float(sent[0]);waitSeconds_=0;
    }
    goal[0]=approach(sent[0],home,g.stepUs);
    const float rateStep=HOME_SPEED_US_S*dt;
    const float motion=(sent[0]-estimatedAzimuthUs_)*dt/(HOME_RESPONSE_S+dt);
    estimatedAzimuthUs_+=std::max(-rateStep,std::min(rateStep,motion));
    if (sent[0]==home && std::fabs(estimatedAzimuthUs_-home)<=HOME_TOLERANCE_US) {
      waitSeconds_+=dt;
      if (waitSeconds_>=HOME_SETTLE_S) rewindActive_=false;
    }
    return (estimatedAzimuthUs_-500)*.18f;
  }

  void allocate(const GimbalConfig &g,float x,float y,float limit,const int sent[2],int goal[2],
                const TorqueEscStep *esc) {
    requestedNm[0]=x;requestedNm[1]=y;
    const float current=GimbalPid::usToAngle(sent[0],0);
    const float base=config_.basePct*.01f;
    const float deadband=config_.fullTorqueNm*base*base*std::sin(.15f*RAD);
    const auto solution=std::hypot(x,y)>=deadband?travelSolution(g,x,y,limit,current):
                                               GimbalPid::TravelSolution{current,0,false};
    const int azUs=g.travel.clamp(0,GimbalPid::angleToUs(solution.azimuth,0));
    goal[0]=g.travel.clamp(0,approach(sent[0],azUs,g.stepUs));
    const bool turning=goal[0]!=azUs;
    // 换向阶段不因尚不可实现的横向力矩提高转速。
    const bool elevationLimited=allocateElevation(g,x,y,limit,GimbalPid::usToAngle(goal[0],0),
        sent,goal,turning?config_.basePct:config_.maximumPct,esc);
    travelLimited=g.travel.calibrated && solution.limited;
    limited=solution.limited || turning || elevationLimited;
    if(experiment_.config.mode==2 && esc)chooseReachable(g,x,y,limit,sent,goal,*esc);
    estimateAllocation(g,sent,goal,esc);
  }

  void estimateAllocation(const GimbalConfig &g,const int sent[2],const int goal[2],const TorqueEscStep *esc) {
    if(!experiment_.config.mode)return;
    auto next=experiment_.state;
    const float fraction=(esc?esc->nextPercent(throttlePct):throttlePct)*.01f;
    experiment_.advance(next,goal,fraction,.01f);
    ReachableTorque::torque(g,config_.fullTorqueNm,next,allocatedNm);
  }

  // 有限候选短时滚动评分。原分配策略始终是候选0，保留原回位/限位/转向油门规则。
  // 只联合分配“姿态+当前扰动补偿”的总需求，不分别投影后相加。
  void chooseReachable(const GimbalConfig &g,float x,float y,float limit,const int sent[2],
                       int goal[2],const TorqueEscStep &esc) {
    const float current=GimbalPid::usToAngle(sent[0],0),h=experiment_.config.horizonSeconds;
    const float reach=g.stepUs*100*h*.18f;
    const float brakeX=-rate_[0]*experiment_.config.inertia[0],brakeY=-rate_[1]*experiment_.config.inertia[1];
    const auto requested=travelSolution(g,x,y,limit,current);
    const auto braking=std::hypot(brakeX,brakeY)>.00001f?travelSolution(g,brakeX,brakeY,limit,current):requested;
    const float headings[5]={requested.azimuth,braking.azimuth,current,current-reach,current+reach};
    const float demand[2]={x,y};
    const float maximum=config_.maximumPct*.01f;
    const float scale=std::max(.000001f,config_.fullTorqueNm*maximum*maximum*std::sin(limit));
    const float dt=.01f;
    const int ticks=int(std::lround(h*100));
    // 清除临时副本中的模式，保证下面的 legacy allocate 不会递归进入搜索。
    auto predictor=*this;predictor.experiment_.config.mode=0;
    const auto &geometry=g;
    float best=0;int bestGoal[2]={goal[0],goal[1]};const float originalThrottle=throttlePct;
    float bestThrottle=originalThrottle,bestEnd[2]{};
    experiment_.candidates=16;
    for(int candidate=0;candidate<16;++candidate) {
      auto model=experiment_.state;
      int command[2]={sent[0],sent[1]},first[2]={goal[0],goal[1]};
      TorqueEscStep motor=esc;
      float cost=0,firstThrottle=originalThrottle,lastTorque[2]{};
      const int index=(candidate-1)/3,level=(candidate-1)%3;
      const int finalAz=candidate?g.travel.clamp(0,GimbalPid::angleToUs(headings[index],0)):sent[0];
      for(int t=0;t<ticks;++t) {
        int next[2];
        if(candidate==0)predictor.allocate(geometry,x,y,limit,command,next,&motor);
        else {
          next[0]=g.travel.clamp(0,approach(command[0],finalAz,geometry.stepUs));
          const float ceiling=level==0?0:level==1||next[0]!=finalAz?config_.basePct:config_.maximumPct;
          predictor.allocateElevation(geometry,x,y,limit,GimbalPid::usToAngle(next[0],0),command,next,ceiling,&motor);
        }
        // 预测和真正输出使用相同的 10ms 指令步长与量化，只执行最佳序列的首拍。
        if(t==0){first[0]=next[0];first[1]=next[1];firstThrottle=predictor.throttlePct;}
        const int escNext=motor.nextUs(predictor.throttlePct);
        const float fraction=motor.nextPercent(predictor.throttlePct)*.01f;
        experiment_.advance(model,next,fraction,dt);
        ReachableTorque::torque(g,config_.fullTorqueNm,model,lastTorque);
        cost+=ReachableTorque::trackingCost(lastTorque,demand,rate_,scale)*(t==ticks-1?2:1);
        // 很小的动作代价用于零需求/同分时避免无意义转动。
        cost+=.002f*(std::fabs(next[0]-command[0])+std::fabs(next[1]-command[1]))/2000;
        command[0]=next[0];command[1]=next[1];motor.sent=escNext;
      }
      if(candidate==0){best=cost;experiment_.baselineScore=cost;}
      if(candidate==0||cost<best-1e-7f) {
        best=cost;bestGoal[0]=first[0];bestGoal[1]=first[1];bestThrottle=firstThrottle;
        bestEnd[0]=lastTorque[0];bestEnd[1]=lastTorque[1];
      }
    }
    goal[0]=bestGoal[0];goal[1]=bestGoal[1];throttlePct=bestThrottle;
    experiment_.score=best;
    for(int k=0;k<2;++k)experiment_.predictedNm[k]=bestEnd[k];
    limited=limited||goal[0]!=GimbalPid::angleToUs(requested.azimuth,0);
  }

  bool allocateElevation(const GimbalConfig &g,float x,float y,float limit,float azimuth,const int sent[2],
                         int goal[2],float throttleCeiling,const TorqueEscStep *esc) {
    // 力矩模式联合分配：基础油门下先改变俯仰，不足时再按平方模型提高油门。
    // 方向未到位时由调用者把 throttleCeiling 限在基础值；不是普通误差联动公式。
    const float heading=(azimuth-g.azimuthZero)*RAD;
    const float basis[2]={std::cos(heading)*g.signX,std::sin(heading)*g.signY};
    const float thrustX=x*g.thrustSign,thrustY=y*g.thrustSign;
    const float projection=thrustX*basis[0]+thrustY*basis[1];
    const float low=travelSine(g,limit,false);
    const float high=travelSine(g,limit,true);
    const float capacity=config_.fullTorqueNm*(projection<0?-low:high);
    const float required=capacity>0?100*std::sqrt(std::fabs(projection)/capacity):
                                   (projection==0?config_.basePct:config_.maximumPct);
    throttlePct=std::min(throttleCeiling,std::max(config_.basePct,required));
    const float fraction=throttlePct*.01f;
    const float targetAxial=config_.fullTorqueNm*fraction*fraction;
    const float bounded=targetAxial>0?std::max(low,std::min(high,projection/targetAxial)):0;
    const int elUs=g.travel.clamp(1,GimbalPid::angleToUs(ELEVATION_CENTER_DEG+std::asin(bounded)/RAD,1));
    goal[1]=g.travel.clamp(1,approach(sent[1],elUs,g.stepUs));
    const float elevationSine=std::sin((GimbalPid::usToAngle(goal[1],1)-ELEVATION_CENTER_DEG)*RAD);
    // 舵机来不及越过中位时先撤油门请求。已送出的 ESC 脉宽仍按限速下降。
    const bool opposing=projection*elevationSine<0;
    if (opposing)throttlePct=0;
    const float issuedFraction=(esc?esc->nextPercent(throttlePct):throttlePct)*.01f;
    const float usable=config_.fullTorqueNm*issuedFraction*issuedFraction*elevationSine;
    for(int k=0;k<2;++k) allocatedNm[k]=g.thrustSign*usable*basis[k];
    return goal[1]!=elUs || required>throttleCeiling || opposing ||
           (esc && esc->nextUs(throttlePct)!=esc->targetUs(throttlePct));
  }

  static int approach(int current,int target,int step) {
    return current+std::max(-step,std::min(step,target-current));
  }
};
