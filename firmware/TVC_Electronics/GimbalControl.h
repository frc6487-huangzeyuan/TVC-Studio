#pragma once
#include "Attitude.h"
#include "AutoLevelPid.h"
#include "CascadePid.h"
#include "ServoLimits.h"
#include "Compensation.h"
#include <algorithm>

inline float dotMountVector(const float a[3],const float b[3]) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

inline void crossMountVector(const float a[3],const float b[3],float result[3]) {
    result[0]=a[1]*b[2]-a[2]*b[1];
    result[1]=a[2]*b[0]-a[0]*b[2];
    result[2]=a[0]*b[1]-a[1]*b[0];
}

// 矩阵三行是机体 X、Y、Z 在 IMU 原始坐标中的方向。
inline bool buildMountBasis(const float gravity[3],const float outward[3],float matrix[3][3]) {
    const float norm=std::sqrt(dotMountVector(gravity,gravity));
    if(!std::isfinite(norm)||norm<.85f||norm>1.15f)return false;
    float *x=matrix[0],*z=matrix[2];
    for(int i=0; i<3; ++i)z[i]=gravity[i]/norm;
    const float projection=dotMountVector(outward,z);
    for(int i=0; i<3; ++i)x[i]=outward[i]-projection*z[i];
    const float length=std::sqrt(dotMountVector(x,x));
    if(!std::isfinite(length)||length<.7f)return false;
    for(int i=0; i<3; ++i)x[i]/=length;
    crossMountVector(z,x,matrix[1]);
    return true;
}

// 用竖直时的加速度和已知外向轴构造安装矩阵，默认外向轴是 PCB +Z。
// 操作者必须把箭体轴竖直向上再校准。本函数利用此已知姿态建立安装矩阵，
// 不能从任意静止姿态自动识别箭头方向，也不能用重力识别绕箭体长轴的安装角。
// yawDegrees 是 PCB 朝外法线在公共机体 XY 平面内的方位：从箭头向尾部看，逆时针为正。
// 先建立局部 Z=箭体向上、X=PCB 朝外，再用安装角把两块 IMU 转到同一机体坐标系。
inline bool buildUprightMount(const float gravity[3], float matrix[3][3], float yawDegrees=0,int outwardAxis=2) {
    if(outwardAxis<0 || outwardAxis>2)return false;
    if (!std::isfinite(yawDegrees) || yawDegrees < -180 || yawDegrees > 180) return false;
    float outward[3]= {};
    outward[outwardAxis]=1;
    if(!buildMountBasis(gravity,outward,matrix))return false;
    const float radians=yawDegrees*0.0174532925199433f;
    const float cs=std::cos(radians),sn=std::sin(radians);
    for(int column=0; column<3; ++column) {
        const float outward=matrix[0][column],lateral=matrix[1][column];
        matrix[0][column]=cs*outward-sn*lateral;
        matrix[1][column]=sn*outward+cs*lateral;
    }
    return true;
}

// direction 顺序为 +X、-X、+Y、-Y，指箭头移动方向。
// 倾向正轴时，加速度计测得的世界 +Z 向该机体轴的负侧投影。
inline bool guidedMountOutward(const float upright[3],const float leaned[3],int direction,float outward[3]) {
    if(direction<0||direction>3)return false;
    const float upNorm=std::sqrt(dotMountVector(upright,upright));
    const float leanNorm=std::sqrt(dotMountVector(leaned,leaned));
    if(!std::isfinite(upNorm)||upNorm<.85f||upNorm>1.15f||
            !std::isfinite(leanNorm)||leanNorm<.85f||leanNorm>1.15f)return false;
    const float cosine=dotMountVector(upright,leaned)/(upNorm*leanNorm);
    constexpr float radians=.0174532925199433f;
    if(cosine>std::cos(8*radians)||cosine<std::cos(30*radians))return false;
    const float sign=direction%2 ? 1.0f : -1.0f;
    float axis[3];
    for(int k=0; k<3; ++k)axis[k]=sign*(leaned[k]/leanNorm-cosine*upright[k]/upNorm);
    const float norm=std::sqrt(dotMountVector(axis,axis));
    for(float &component:axis)component/=norm;
    if(direction<2)for(int k=0; k<3; ++k)outward[k]=axis[k];
    else {
        const float z[3]= {upright[0]/upNorm,upright[1]/upNorm,upright[2]/upNorm};
        crossMountVector(axis,z,outward);
    }
    return true;
}

// 每次试倾都独立推算机体 +X。相反倾向应抵消符号，X/Y 应构成右手基底。
inline bool combineGuidedMountDirections(const float axes[4][3],float outward[3]) {
    constexpr float agreement=0.93969262f; // cos(20°)，限制任意两次推算的方向差。
    for(int i=0; i<4; ++i) {
        for(int j=0; j<i; ++j)if(dotMountVector(axes[i],axes[j])<agreement)return false;
    }
    for(int k=0; k<3; ++k)
        outward[k]=axes[0][k]+axes[1][k]+axes[2][k]+axes[3][k];
    const float norm=std::sqrt(dotMountVector(outward,outward));
    for(int k=0; k<3; ++k)outward[k]/=norm;
    return true;
}

// 用“世界竖直方向在机体中的分量”计算两向倾斜，竖直姿态没有欧拉航向奇异点。
// 绕箭体自身 Z 轴的自旋不属于这两路云台能独立控制的自由度。
inline bool gimbalLean(const AttitudeMatrix &r, float &x, float &y) {
    if (!std::isfinite(r.m[2][0]) || !std::isfinite(r.m[2][1]) ||
            !std::isfinite(r.m[2][2])) return false;
    // 遥测也使用此角度表达；闭环在 gimbalControlUpright 另行校验适用范围。
    constexpr float degrees=57.29577951308232f;
    // 实物 X/Y 标记相对固件原轴定义交叉，交换一次后供控制与遥测共用。
    const float measuredX=std::atan2(-r.m[2][0],r.m[2][2])*degrees;
    const float measuredY=std::atan2(-r.m[2][1],r.m[2][2])*degrees;
    x=measuredY;
    y=measuredX;
    return true;
}

// 该倾角坐标仅在重力方向处于机体上半球且远离奇异点时用于闭环。
#define TVC_GIMBAL_UPRIGHT_API 1
inline bool gimbalControlUpright(const AttitudeMatrix &r) {
    return std::isfinite(r.m[2][2]) && r.m[2][2]>.001f;
}

// 陀螺为安装矩阵变换、减零偏后的机体系 °/s。u 是世界竖直在机体中的方向。
// du/dt=-ω×u，再对 atan2(-uY,uZ) / atan2(-uX,uZ) 求导；同步实物 X/Y 交换。
inline bool gimbalLeanRates(const AttitudeMatrix &r,const float gyro[3],float &x,float &y) {
    if(!gimbalControlUpright(r))return false;
    for(int k=0; k<3; ++k)if(!std::isfinite(gyro[k])||!std::isfinite(r.m[2][k]))return false;
    const auto &u=r.m[2];
    const float dz=gyro[1]*u[0]-gyro[0]*u[1];
    const float dx=gyro[2]*u[1]-gyro[1]*u[2];
    const float dy=gyro[0]*u[2]-gyro[2]*u[0];
    const float denX=u[0]*u[0]+u[2]*u[2],denY=u[1]*u[1]+u[2]*u[2];
    if(denX<1e-6f||denY<1e-6f)return false;
    x=(u[1]*dz-u[2]*dy)/denY;
    y=(u[0]*dz-u[2]*dx)/denX;
    return std::isfinite(x)&&std::isfinite(y);
}

// 可选的已标定小角度动力学：q¨ = A q + B (v - bias)。
// q 为机体倾角（度），v 为二维纠偏角（度）；时间单位为秒。
// 未提供标定时保持普通 PID。不得把仿真 CAD 参数当成实物标定。
#define TVC_MODEL_COMPENSATION_API 1
struct GimbalModel {
    bool enabled=false;
    float bias[2]= {0,0}, gravity[4]= {0,0,0,0}, inverse[4]= {0,0,0,0};
    float accelerationLimit=15; // 模型模式下 PID 输出的角加速度上限，度/秒²。
    bool valid() const {
        if(!enabled)return true;
        for(int i=0; i<2; ++i)if(!std::isfinite(bias[i]))return false;
        for(int i=0; i<4; ++i)if(!std::isfinite(gravity[i])||!std::isfinite(inverse[i]))return false;
        return std::isfinite(accelerationLimit) && accelerationLimit>0 &&
               std::fabs(inverse[0]*inverse[3]-inverse[1]*inverse[2])>1e-9f;
    }
};
struct GimbalConfig {
    PidGains x,y;
    float limit,integralLimit,derivativeSeconds;
    float azimuthZero,signX,signY;
    int stepUs;
    uint32_t maxGapUs;
    GimbalModel model{};
    GimbalTravel travel{};
    float trim[2]= {0,0}; // 非模型角度 PID 的实测配平偏转向量，单位度。
    CompensationConfig compensation{}; // 可选等效配平残差估计，默认关闭。
    float thrustSign=1.0f; // +1 喷气，-1 吸气；仅改变控制分配，不反转电调。
    PhaseLeadConfig phaseLead{};
    CascadeConfig cascade{};
};

// 协议逻辑刻度：方位 0..360°、俯仰 0..270°且 135°为中位；实体俯仰舵机为 180°。
// 脉宽 500..2500us 是需要按实际舵机规格核对的映射，actualUs 只表示已发送指令。
class GimbalPid {
public:
    enum Result { WAITING,UPDATED,INVALID };
    explicit GimbalPid(const GimbalConfig &c)
        : config_(c),x_(c.x,controlLimit(c),c.integralLimit,c.derivativeSeconds,c.phaseLead),
          y_(c.y,controlLimit(c),c.integralLimit,c.derivativeSeconds,c.phaseLead) {
        reset();
    }
    bool configurationValid() const {
        return config_.compensation.valid() && config_.model.valid() && config_.cascade.valid() &&
               !(config_.cascade.enabled&&config_.model.enabled) && x_.configurationValid() && y_.configurationValid() &&
               config_.limit>=1 && config_.limit<=50 && std::isfinite(config_.azimuthZero) &&
               std::hypot(config_.trim[0],config_.trim[1])<=std::min(config_.limit,ELEVATION_MAX_DEFLECTION_DEG) &&
               config_.azimuthZero>=0 && config_.azimuthZero<=360 &&
               (config_.signX==1 || config_.signX==-1) && (config_.signY==1 || config_.signY==-1) &&
               (config_.thrustSign==1 || config_.thrustSign==-1) &&
               config_.stepUs>0 && config_.maxGapUs>=100 && config_.maxGapUs<=50000;
    }
    void reset() {
        x_.reset();
        y_.reset();
        sampleUs_=0;
        dt_=0;
        limited_=false;
        for(auto &axis:cascade_)axis.reset();
        compensation_.configure(config_.compensation);
        residual_[0]=residual_[1]=0;
        trackingDirection_=false;
        targetX_=targetY_=0;
        targetSettling_=false;
        settleTime_=0;
        transitionError_=0;
    }
    const AnglePid &x() const {
        return x_;
    }
    const AnglePid &y() const {
        return y_;
    }
    const CascadeAxis &cascade(int axis) const {
        return cascade_[axis];
    }
    float measurementRate(int axis) const {
        return config_.cascade.enabled?cascade_[axis].measurementRate():(axis==0?x_:y_).measurementRate();
    }
    float phaseLeadOffset(int axis) const {
        return config_.cascade.enabled?cascade_[axis].phaseLeadOffset():(axis==0?x_:y_).phaseLeadOffset();
    }
    float dt() const {
        return dt_;
    }
    bool limited() const {
        return limited_;
    }
    float compensationEstimate(int axis) const { return compensation_.estimate[axis]; }
    // 普通角度 PID（向量 PID/双环 PID）的物理机体 X/Y 目标倾角上限，单位度。
    static constexpr float TARGET_LIMIT_DEG=10.0f;
    static bool targetValid(float x,float y) {
        return std::isfinite(x) && std::isfinite(y) &&
               std::fabs(x)<=TARGET_LIMIT_DEG && std::fabs(y)<=TARGET_LIMIT_DEG;
    }
    const GimbalConfig &config() const {
        return config_;
    }
    static int angleToUs(float angle,int channel) {
        return int(std::lround(500+angle*2000/(channel==0?360.0f:270.0f)));
    }
    static float usToAngle(int us,int channel) {
        return (us-500)*(channel==0?360.0f:270.0f)/2000;
    }
    static float controlLimit(const GimbalConfig &c) {
        return c.model.enabled ? c.model.accelerationLimit : c.limit;
    }
    // 推力关闭且台架固定的启动准备阶段，模型模式优先选择远离方位行程两端
    // 的等价解，减少释放后接近 0°/360° 时需要跨越半圈的换向。
    // 普通 PID 保留原有最近当前位置规则；运行阶段仍按当前指令选解。
    static float initialAzimuthReference(const GimbalConfig &c,float currentAzimuth,float vx,float vy) {
        return c.model.enabled && std::hypot(vx,vy)>=.15f ? 180.0f : currentAzimuth;
    }
    // 模型模式先把期望角加速度换算成纠偏向量，再由同一逆运动学解算舵角。
    static void correctionVector(const GimbalConfig &c,float leanX,float leanY,
                                 float ux,float uy,float &vx,float &vy) {
        if(c.model.enabled) {
            const auto &m=c.model;
            const float ax=ux-m.gravity[0]*leanX-m.gravity[1]*leanY;
            const float ay=uy-m.gravity[2]*leanX-m.gravity[3]*leanY;
            vx=c.thrustSign*(m.bias[0]+m.inverse[0]*ax+m.inverse[1]*ay);
            vy=c.thrustSign*(m.bias[1]+m.inverse[2]*ax+m.inverse[3]*ay);
        } else {
            // 补偿估计是 PID 坐标中的配平增量，须与 ux/uy、trim 同处 sign 内侧。
            vx=c.thrustSign*(c.signX*ux+c.trim[0]);
            vy=c.thrustSign*(c.signY*uy+c.trim[1]);
        }
    }
    static void initialVector(const GimbalConfig &c,float x,float y,float &vx,float &vy) {
        const float limit=controlLimit(c);
        correctionVector(c,x,y,std::max(-limit,std::min(limit,-c.x.kp*x)),
                         std::max(-limit,std::min(limit,-c.y.kp*y)),vx,vy);
        const float magnitude=std::hypot(vx,vy);
        const float limitDeg=std::min(c.limit,ELEVATION_MAX_DEFLECTION_DEG);
        if(magnitude>limitDeg) {
            vx*=limitDeg/magnitude;
            vy*=limitDeg/magnitude;
        }
    }
    // 低偏转时保持方位；同一向量存在“方位+180°、俯仰取反”的等价解，
    // 按有限行程的实际指令距离选解，避免在 0/360°处跳到另一端。
    static void vectorToAngles(float x,float y,float currentAzimuth,float zero,
                               float &azimuth,float &elevation) {
        float magnitude=std::hypot(x,y);
        azimuth=currentAzimuth;
        elevation=135;
        if (magnitude<.15f) return;
        constexpr float degrees=57.29577951308232f;
        float direction=std::atan2(y,x)*degrees+zero;
        float best=10000;
        for (int flip=0; flip<2; ++flip) {
            for (int turn=-2; turn<=2; ++turn) {
                float candidate=direction+180*flip+360*turn;
                if(candidate<0 || candidate>360) continue;
                float distance=std::fabs(candidate-currentAzimuth);
                if(distance<best) {
                    best=distance;
                    azimuth=candidate;
                    elevation=135+(flip?-magnitude:magnitude);
                }
            }
        }
    }
    struct TravelSolution {
        float azimuth,radial;
        bool limited;
    };

    // 两条等效射线分别取行程内最近方向，并沿该方向投影到允许的幅度。
    // 量纲由调用方决定：角度 PID 使用偏转角，推力模式使用横向力矩。
    static TravelSolution selectTravel(float x,float y,float current,float zero,
                                       float azMin,float azMax,float negative,float positive) {
        constexpr float rad=.0174532925199433f;
        const float demandSq=x*x+y*y;
        if(demandSq==0)return {std::max(azMin,std::min(azMax,current)),0,false};
        const float direction=std::atan2(y,x)/rad+zero;
        const float tolerance=std::max(1e-12f,1e-6f*demandSq);
        float bestError=2*demandSq,bestDistance=10000;
        TravelSolution best{current,0,true};
        for(int flip=0; flip<2; ++flip) {
            for(int turn=-2; turn<=2; ++turn) {
                const float az=std::max(azMin,std::min(azMax,direction+180*flip+360*turn));
                const float heading=(az-zero)*rad;
                const float bx=std::cos(heading),by=std::sin(heading);
                const float radial=std::max(negative,std::min(positive,x*bx+y*by));
                const float dx=x-radial*bx,dy=y-radial*by;
                const float error=dx*dx+dy*dy,distance=std::fabs(az-current);
                if(error<bestError-tolerance || (std::fabs(error-bestError)<=tolerance && distance<bestDistance)) {
                    best= {az,radial,error>tolerance};
                    bestError=error;
                    bestDistance=distance;
                }
            }
        }
        return best;
    }

    static bool correctionAngles(const GimbalConfig &c,float x,float y,float current,
                                 float &azimuth,float &elevation) {
        if(!c.travel.calibrated) {
            vectorToAngles(x,y,current,c.azimuthZero,azimuth,elevation);
            return false;
        }
        if(std::hypot(x,y)<.15f)x=y=0;
        const auto solution=selectTravel(x,y,current,c.azimuthZero,
                                         usToAngle(c.travel.low[0],0),usToAngle(c.travel.high[0],0),
                                         std::max(-c.limit,usToAngle(c.travel.low[1],1)-ELEVATION_CENTER_DEG),
                                         std::min(c.limit,usToAngle(c.travel.high[1],1)-ELEVATION_CENTER_DEG));
        azimuth=solution.azimuth;
        elevation=ELEVATION_CENTER_DEG+solution.radial;
        return solution.limited;
    }

    Result update(uint64_t sampleUs,float leanX,float leanY,
                  const int actualUs[2],int targetUs[2],bool allowIntegral=true) {
        return updateTargeted(sampleUs,0,0,leanX,leanY,actualUs,targetUs,allowIntegral);
    }

    // 与 update() 相同，但允许指定物理机体 X/Y 目标倾角。
    // 现有调用保持默认目标 0°；目标值本身由命令层限制。
    Result updateTargeted(uint64_t sampleUs,float targetX,float targetY,
                          float leanX,float leanY,const int actualUs[2],
                          int targetUs[2],bool allowIntegral=true,float rateX=NAN,float rateY=NAN) {
        if(!configurationValid() || !sampleUs ||
                !targetValid(targetX,targetY) ||
                !std::isfinite(leanX) || !std::isfinite(leanY)) return INVALID;
        if(config_.cascade.enabled&&(!std::isfinite(rateX)||!std::isfinite(rateY)))return INVALID;
        for(int k=0; k<2; ++k)
            if(config_.travel.calibrated?actualUs[k]!=config_.travel.clamp(k,actualUs[k]):
                    (actualUs[k]<500 || actualUs[k]>2500))return INVALID;
        if(sampleUs_ && sampleUs<sampleUs_) return INVALID;
        if(sampleUs==sampleUs_) return WAITING;
        const bool compensationActive=config_.compensation.enabled && !config_.model.enabled && !config_.cascade.enabled;
        if(!sampleUs_) {
            x_.prime(leanX);
            y_.prime(leanY);
            if(config_.cascade.enabled) {
                cascade_[0].prime(leanX,rateX);
                cascade_[1].prime(leanY,rateY);
            }
            targetX_=targetX;targetY_=targetY;
            sampleUs_=sampleUs;
            return WAITING;
        }
        uint64_t elapsed=sampleUs-sampleUs_;
        if(elapsed<100 || elapsed>config_.maxGapUs) return INVALID;
        dt_=float(elapsed)/1e6f;
        const float control=controlLimit(config_);
        const bool canIntegrate=allowIntegral && (!config_.model.enabled || !limited_);
        float ux,uy;
        if(config_.cascade.enabled) {
            if(!cascade_[0].update(config_.cascade,0,config_.phaseLead,targetX,leanX,rateX,dt_,control,canIntegrate,residual_[0]) ||
                    !cascade_[1].update(config_.cascade,1,config_.phaseLead,targetY,leanY,rateY,dt_,control,canIntegrate,residual_[1]))return INVALID;
            ux=cascade_[0].terms().output;
            uy=cascade_[1].terms().output;
        } else {
            if(!x_.update(targetX,leanX,dt_,-control,control,canIntegrate,residual_[0]) ||
                    !y_.update(targetY,leanY,dt_,-control,control,canIntegrate,residual_[1])) return INVALID;
            ux=x_.terms().output;
            uy=y_.terms().output;
        }
        const float errX=AnglePid::angleDifference(targetX,leanX);
        const float errY=AnglePid::angleDifference(targetY,leanY);
        // 目标跳变产生的跟随误差不是重心扰动。目标改变后先等待姿态真正
        // 接近新目标并稳定下来，再允许补偿学习；静态偏置留下的稳态误差
        // 仍会在此后正常学习。零目标且目标未变时完全沿用原学习逻辑。
        if(targetX!=targetX_ || targetY!=targetY_) {
            targetX_=targetX;targetY_=targetY;
            targetSettling_=true;
            settleTime_=0;
            transitionError_=std::hypot(errX,errY);
        }
        bool learnCompensation=true;
        if(targetSettling_) {
            const float errorMagnitude=std::hypot(errX,errY);
            const float rateMagnitude=std::hypot(measurementRate(0),measurementRate(1));
            const bool converged=errorMagnitude<0.7f*transitionError_+0.5f;
            if(converged && rateMagnitude<=0.5f) settleTime_+=dt_;
            else settleTime_=0;
            if(settleTime_>=0.3f) targetSettling_=false;
            learnCompensation=!targetSettling_;
        }
        if(compensationActive) {
            if(!compensation_.update(errX,errY,dt_,residual_[0],residual_[1],true,limited_,learnCompensation)) return INVALID;
        } else if(!compensation_.update(0,0,dt_,0,0,false,false)) return INVALID;
        float vx,vy;
        // estimate 以 PID 误差坐标（sign 变换前）学习，叠加配平时须再乘 sign 进入纠偏向；
        // 末级 thrustSign 已由 correctionVector 统一应用。
        const float pidTrimX=config_.trim[0]+(compensationActive?config_.signX*compensation_.estimate[0]:0);
        const float pidTrimY=config_.trim[1]+(compensationActive?config_.signY*compensation_.estimate[1]:0);
        GimbalConfig effective=config_;
        effective.trim[0]=pidTrimX;effective.trim[1]=pidTrimY;
        correctionVector(effective,leanX,leanY,ux,uy,vx,vy);
        if(!std::isfinite(vx)||!std::isfinite(vy))return INVALID;
        const float requested[2]= {vx,vy};
        const float magnitude=std::hypot(vx,vy);
        const float limit=std::min(config_.limit,ELEVATION_MAX_DEFLECTION_DEG);
        bool saturated=magnitude>limit;
        if(saturated) {
            vx*=limit/magnitude;
            vy*=limit/magnitude;
        }
        float azimuth,elevation;
        float current=usToAngle(actualUs[0],0);
        // 小于舵机安定分辨率的二维向量沿当前方位投影，不驱动方位换向。
        const float correctionMagnitude=std::hypot(vx,vy);
        constexpr float RAD=.0174532925199433f;
        // 1°进入、0.5°退出只控制方位跟踪，不能把小纠偏和 D 阻尼一起清零。
        // 否则机体正在穿过目标时会突然失去制动，可能形成反复越过目标的极限环。
        if(correctionMagnitude<(trackingDirection_?0.5f:1.0f)) {
            trackingDirection_=false;
            azimuth=current;
            elevation=ELEVATION_CENTER_DEG;
        } else {
            trackingDirection_=true;
            saturated=correctionAngles(config_,vx,vy,current,azimuth,elevation)||saturated;
        }
        // 先限制本拍方位指令，再把二维纠偏投影到这个可发送方向。
        // 小纠偏保持方位时仍保留有符号俯仰；转向中也使用同一连续公式，
        // 避免旧实现跨过 5° 门槛时切换俯仰算法。PWM 指令仍不是实测位置。
        const bool turning=std::fabs(azimuth-current)>5;
        const int azimuthDemand=config_.travel.clamp(0,angleToUs(azimuth,0));
        targetUs[0]=config_.travel.clamp(0,actualUs[0]+std::max(-config_.stepUs,
                                         std::min(config_.stepUs,azimuthDemand-actualUs[0])));
        const float heading=(usToAngle(targetUs[0],0)-config_.azimuthZero)*RAD;
        elevation=ELEVATION_CENTER_DEG+vx*std::cos(heading)+vy*std::sin(heading);
        const float crossTrack=-vx*std::sin(heading)+vy*std::cos(heading);
        saturated |= std::fabs(crossTrack)>.0675f;
        int desired[2]= {angleToUs(azimuth,0),angleToUs(elevation,1)};
        bool slew=false;
        for(int k=0; k<2; ++k) {
            const int bounded=config_.travel.clamp(k,desired[k]);
            saturated |= bounded!=desired[k];
            int difference=bounded-actualUs[k];
            slew=slew || std::abs(difference)>config_.stepUs;
            targetUs[k]=actualUs[k]+std::max(-config_.stepUs,std::min(config_.stepUs,difference));
            targetUs[k]=config_.travel.clamp(k,targetUs[k]);
        }
        limited_=saturated || turning || slew;
        residual_[0]=residual_[1]=0;
        if(limited_ && !config_.model.enabled) {
            const float sentHeading=(usToAngle(targetUs[0],0)-config_.azimuthZero)*RAD;
            const float sentElevation=usToAngle(targetUs[1],1)-ELEVATION_CENTER_DEG;
            const float residualX=requested[0]-sentElevation*std::cos(sentHeading);
            const float residualY=requested[1]-sentElevation*std::sin(sentHeading);
            // 忽略不到半个俯仰 PWM 量化步长的残差，分别限制继续推大残差的积分。
            residual_[0]=std::fabs(residualX)>.0675f?config_.thrustSign*config_.signX*residualX:0;
            residual_[1]=std::fabs(residualY)>.0675f?config_.thrustSign*config_.signY*residualY:0;
        }
        sampleUs_=sampleUs;
        return UPDATED;
    }
private:
    float residual_[2]= {0,0};
    GimbalConfig config_;
    AnglePid x_,y_;
    CompensationEstimator compensation_;
    CascadeAxis cascade_[2];
    uint64_t sampleUs_;
    float dt_;
    bool limited_;
    bool trackingDirection_;
    float targetX_,targetY_;
    bool targetSettling_;
    float settleTime_,transitionError_;
};
