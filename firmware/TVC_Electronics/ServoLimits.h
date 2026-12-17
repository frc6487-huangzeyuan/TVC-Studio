#pragma once
// 方位工作区间沿用手动模式的原刻度：180°～360°，不重新拉伸 PWM 映射。
constexpr int AZIMUTH_COMMAND_MIN_US=1500,AZIMUTH_COMMAND_MAX_US=2500;
// 逻辑俯仰中位 135°，相对中位最多偏转 25°；这是自动控制的安全窗口。
// LX-824 实体 0～240°（中位 120°）由 MotorControl 输出层线性换算。
// 脉宽边界向行程内部取整，确保实际指令不超过角度限位。
constexpr float ELEVATION_CENTER_DEG=135.0f;
constexpr float ELEVATION_MAX_DEFLECTION_DEG=25.0f;
constexpr float ELEVATION_MIN_DEG=ELEVATION_CENTER_DEG-ELEVATION_MAX_DEFLECTION_DEG;
constexpr float ELEVATION_MAX_DEG=ELEVATION_CENTER_DEG+ELEVATION_MAX_DEFLECTION_DEG;
// 内部仍用兼容协议/PID 的 270°逻辑刻度；实体俯仰使用 LX-824 的 0～240°。
constexpr int ELEVATION_DEFLECTION_US=int(ELEVATION_MAX_DEFLECTION_DEG*2000.0f/270.0f);
constexpr int ELEVATION_MIN_US=1500-ELEVATION_DEFLECTION_US,ELEVATION_MAX_US=1500+ELEVATION_DEFLECTION_US;
inline int servoLowerUs(int channel) {
    (void)channel;
    return 500;
}
inline int servoUpperUs(int channel) {
    (void)channel;
    return 2500;
}
inline int limitServoUs(int channel,int us) {
    const int low=channel==1?ELEVATION_MIN_US:500;
    const int high=channel==1?ELEVATION_MAX_US:2500;
    return us<low?low:us>high?high:us;
}

struct GimbalTravel {
    int low[2]= {500,ELEVATION_MIN_US},high[2]= {2500,ELEVATION_MAX_US};
    bool calibrated=false;

    int clamp(int axis,int us) const {
        return us<low[axis]?low[axis]:us>high[axis]?high[axis]:us;
    }
};
