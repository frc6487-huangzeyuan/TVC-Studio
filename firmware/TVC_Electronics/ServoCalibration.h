#pragma once
#include <cstdint>
#include "LX824.h"
#include "ServoLimits.h"

// 方位航迹仍以 500～2500us 输出；LX-824 俯仰也以同一等效刻度记录机械端点。
// 对俯仰轴，500～2500us 线性对应物理 0～240°，1500us 对应实体中位 120°。
struct ServoTravelRange {
  uint16_t min=0, zero=0, max=0;

  static int lower(int axis) { (void)axis; return LX824_OUTPUT_MIN_US; }
  static int upper(int axis) { (void)axis; return LX824_OUTPUT_MAX_US; }
  bool valid(int axis) const {
    if(min<lower(axis) || max>upper(axis) || !(min<zero && zero<max)) return false;
    // LX-824 中位由机体结构固定为120°，不允许通过扫程保存其他零位。
    return axis!=1 || zero==LX824_OUTPUT_CENTER_US;
  }
  bool empty() const { return min==0 && zero==0 && max==0; }
};

struct ServoTravelSweep {
  static constexpr int maxStepUs=50;
  static constexpr int slewUsPerTick=40; // 标定独立限速，每 10 ms 最多走 40 µs。
  static constexpr uint32_t jogTimeoutMs=250; // 按住期间须续期，松开或掉线时保持当前脉宽。
  int axis=-1, current=0, target=0;
  ServoTravelRange range{};
  bool explicitEndpoints=false, jogging=false;
  uint32_t jogAt=0;

  void begin(int channel,int center,bool captureEndpoints=false) {
    axis=channel;current=target=center;range={};explicitEndpoints=captureEndpoints;jogging=false;
  }
  void nudge(int delta) {
    const int next=current+delta, low=ServoTravelRange::lower(axis), high=ServoTravelRange::upper(axis);
    target=next<low?low:next>high?high:next;
  }
  void jog(int direction,uint32_t now) {
    target=direction>0?ServoTravelRange::upper(axis):ServoTravelRange::lower(axis);
    jogAt=now;
    jogging=true;
  }
  void hold() {
    target=current;
    jogging=false;
  }
  void tick(uint32_t now=0) {
    if(jogging&&now-jogAt>=jogTimeoutMs)hold();
    const int delta=target-current;
    current+=delta<-slewUsPerTick?-slewUsPerTick:delta>slewUsPerTick?slewUsPerTick:delta;
    if(range.zero&&!explicitEndpoints){
      if(current<range.min)range.min=current;
      if(current>range.max)range.max=current;
    }
  }
  void captureZero() { range={uint16_t(current),uint16_t(current),uint16_t(current)}; }
  bool captureEndpoint(bool high) {
    if(!explicitEndpoints||!range.zero||(high?current<=range.zero:current>=range.zero))return false;
    if(high)range.max=uint16_t(current);
    else range.min=uint16_t(current);
    return true;
  }
};

struct ManualAngleRange {
  float low, high;
};

struct ServoCalibration {
  uint16_t azimuthTenths, elevationDeg;
  uint16_t azimuthReversed, elevationReversed;
  ServoTravelRange travel[2]{};

  // 从旧180° PWM标定只复制方位，LX-824俯仰恢复指定默认中位/方向和空端点。
  static ServoCalibration migrateLegacyAzimuth(const ServoCalibration &legacy,
                                                uint16_t defaultAzimuthTenths,
                                                bool defaultElevationReversed) {
    ServoCalibration result{};
    result.azimuthTenths=legacy.azimuthTenths?legacy.azimuthTenths:defaultAzimuthTenths;
    result.elevationDeg=uint16_t(LX824_CENTER_DEG);
    result.azimuthReversed=legacy.azimuthReversed;
    result.elevationReversed=defaultElevationReversed?1:0;
    if(legacy.travel[0].valid(0))result.travel[0]=legacy.travel[0];
    return result;
  }

  bool valid() const {
    return azimuthTenths<=3600 &&
           elevationDeg==uint16_t(LX824_CENTER_DEG) &&
           azimuthReversed<=1 && elevationReversed<=1 &&
           (travel[0].empty()||travel[0].valid(0)) &&
           (travel[1].empty()||travel[1].valid(1));
  }

  // 自动控制物理范围：方位读取全部标定，俯仰与逻辑 ±25° 安全窗口取交集。
  ServoTravelRange outputRange(int channel,int centerUs) const {
    if(channel==1) {
      int low=ELEVATION_MIN_US, high=ELEVATION_MAX_US;
      if(travel[1].zero) {
        if(travel[1].min>low)low=travel[1].min;
        if(travel[1].max<high)high=travel[1].max;
      }
      return {uint16_t(low),uint16_t(LX824_OUTPUT_CENTER_US),uint16_t(high)};
    }
    int low=servoLowerUs(channel),high=servoUpperUs(channel);
    if(travel[channel].zero) {
      if(travel[channel].min>low)low=travel[channel].min;
      if(travel[channel].max<high)high=travel[channel].max;
    }
    return {uint16_t(low),uint16_t(centerUs),uint16_t(high)};
  }

  // 手动物理角沿用同一 NVS 机械端点；尚未标定时允许完整的 0～240°。
  ManualAngleRange manualPhysicalRangeDeg() const {
    int low=LX824_OUTPUT_MIN_US,high=LX824_OUTPUT_MAX_US;
    if(travel[1].zero) {
      if(travel[1].min>low)low=travel[1].min;
      if(travel[1].max<high)high=travel[1].max;
    }
    return {Lx824Protocol::outputPulseToAngle(low),Lx824Protocol::outputPulseToAngle(high)};
  }

  int direction(int channel) const {
    return (channel==0?azimuthReversed:elevationReversed)?-1:1;
  }

  bool elevationHasBothDirections() const {
    return elevationDeg==uint16_t(LX824_CENTER_DEG);
  }

  GimbalTravel commandTravel(const int centerUs[2]) const {
    GimbalTravel result;
    // 方位保持原映射与半圈限制。
    if(travel[0].valid(0)) {
      const auto range=outputRange(0,centerUs[0]);
      const int sense=direction(0);
      const int lowOffset=(sense>0?range.min:range.max)-centerUs[0];
      const int highOffset=(sense>0?range.max:range.min)-centerUs[0];
      result.low[0]=1500+sense*lowOffset;
      result.high[0]=1500+sense*highOffset;
    }
    if(result.low[0]<AZIMUTH_COMMAND_MIN_US)result.low[0]=AZIMUTH_COMMAND_MIN_US;
    if(result.high[0]>AZIMUTH_COMMAND_MAX_US)result.high[0]=AZIMUTH_COMMAND_MAX_US;

    // 俯仰把自动物理范围镜像回逻辑指令坐标。
    const auto range=outputRange(1,LX824_OUTPUT_CENTER_US);
    const int sense=direction(1);
    result.low[1]=sense>0?range.min:LX824_OUTPUT_CENTER_US-(range.max-LX824_OUTPUT_CENTER_US);
    result.high[1]=sense>0?range.max:LX824_OUTPUT_CENTER_US-(range.min-LX824_OUTPUT_CENTER_US);
    result.calibrated=true;
    return result;
  }

  // 返回等效输出脉宽；俯仰由该等效刻度在 MotorControl 中换算为 LX-824 实体角度。
  int outputUs(int channel,int commandUs,int centerUs) const {
    if(channel==1) {
      const auto range=outputRange(1,LX824_OUTPUT_CENTER_US);
      const int offset=direction(1)*(limitServoUs(1,commandUs)-LX824_OUTPUT_CENTER_US);
      const int physical=LX824_OUTPUT_CENTER_US+offset;
      return physical<range.min?range.min:physical>range.max?range.max:physical;
    }
    const auto range=outputRange(0,centerUs);
    const int low=servoLowerUs(0),high=servoUpperUs(0);
    const int sense=direction(0);
    if(travel[0].valid(0)) {
      const int physical=centerUs+sense*(limitServoUs(0,commandUs)-1500);
      return physical<range.min?range.min:physical>range.max?range.max:physical;
    }
    const int offset=sense*(limitServoUs(0,commandUs)-1500);
    const int inputSpan=offset<0?1500-low:high-1500;
    const int outputSpan=offset<0?centerUs-range.min:range.max-centerUs;
    const int magnitude=((offset<0?-offset:offset)*outputSpan+inputSpan/2)/inputSpan;
    return centerUs+(offset<0?-magnitude:magnitude);
  }
};
