#pragma once
// 方位工作区间沿用手动模式的原刻度：180°～360°，不重新拉伸 PWM 映射。
constexpr int AZIMUTH_COMMAND_MIN_US=1500,AZIMUTH_COMMAND_MAX_US=2500;
// 逻辑俯仰中位 135°，相对中位最多偏转 25°。
// 脉宽边界向行程内部取整，确保实际指令不超过角度限位。
constexpr float ELEVATION_CENTER_DEG=135.0f;
constexpr float ELEVATION_MAX_DEFLECTION_DEG=25.0f;
constexpr float ELEVATION_MIN_DEG=ELEVATION_CENTER_DEG-ELEVATION_MAX_DEFLECTION_DEG;
constexpr float ELEVATION_MAX_DEG=ELEVATION_CENTER_DEG+ELEVATION_MAX_DEFLECTION_DEG;
// 内部仍用兼容旧协议/标定的 270°逻辑刻度；实体俯仰舵机是 180°。
// 负方向保持 1.5 倍；实测正方向再乘 1.5，即逻辑偏转使用 2.25 倍。
constexpr int ELEVATION_DEFLECTION_US=int(ELEVATION_MAX_DEFLECTION_DEG*2000.0f/270.0f);
constexpr int ELEVATION_NEGATIVE_OUTPUT_DEFLECTION_US=int(ELEVATION_MAX_DEFLECTION_DEG*2000.0f/180.0f+0.5f);
constexpr int ELEVATION_POSITIVE_OUTPUT_DEFLECTION_US=ELEVATION_DEFLECTION_US*9/4;
constexpr int ELEVATION_POSITIVE_20_DEG_US=int(20.0f*2000.0f/270.0f*2.25f+0.5f);
constexpr int ELEVATION_MIN_US=1500-ELEVATION_DEFLECTION_US,ELEVATION_MAX_US=1500+ELEVATION_DEFLECTION_US;
// 正方向经实物确认仍有 5～10° 行程；扩大 110 µs，接近上限 10°。
constexpr int ELEVATION_PHYSICAL_MIN_US=1438,ELEVATION_PHYSICAL_MAX_US=2055;
inline int servoLowerUs(int channel) {
    return channel==1?ELEVATION_MIN_US:500;
}
inline int servoUpperUs(int channel) {
    return channel==1?ELEVATION_MAX_US:2500;
}
inline int limitServoUs(int channel,int us) {
    return us<servoLowerUs(channel)?servoLowerUs(channel):us>servoUpperUs(channel)?servoUpperUs(channel):us;
}

struct GimbalTravel {
    int low[2]= {500,ELEVATION_MIN_US},high[2]= {2500,ELEVATION_MAX_US};
    bool calibrated=false;

    int clamp(int axis,int us) const {
        return us<low[axis]?low[axis]:us>high[axis]?high[axis]:us;
    }
};
