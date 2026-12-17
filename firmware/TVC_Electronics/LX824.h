#pragma once
#include <cmath>
#include <cstdint>

// Hiwonder LX-824 半双工串行总线舵机协议。
// 当前总线上只有一只俯仰舵机，使用广播 ID 0xFE；本模块只发送，不读取回包。
// 所有位置与时间字段均按用户提供的 10 字节示例编码。
constexpr uint8_t LX824_SERVO_ID = 0xFE;
constexpr uint16_t LX824_ANGLE_MAX_DEG = 240;
constexpr float LX824_ANGLE_MAX_DEG_F = 240.0f;
constexpr float LX824_CENTER_DEG = 120.0f;
constexpr uint16_t LX824_POSITION_MAX = 1000;
constexpr int LX824_OUTPUT_MIN_US = 500;
constexpr int LX824_OUTPUT_MAX_US = 2500;
constexpr int LX824_OUTPUT_CENTER_US = 1500;
constexpr uint16_t LX824_MOVE_MS_MAX = 30000;
constexpr uint16_t LX824_MANUAL_MOVE_MS = 800;
constexpr uint16_t LX824_CONTINUOUS_MOVE_MS = 10; // 与控制/扫程 100 Hz 周期一致。
constexpr uint8_t LX824_CMD_MOVE_TIME = 0x01;
constexpr uint8_t LX824_CMD_MOVE_STOP = 0x0C;

struct Lx824Protocol {
  static float clampAngle(float angleDeg) {
    if (!(angleDeg > 0.0f)) return 0.0f; // 同时将 NaN 置为安全下限。
    return angleDeg > LX824_ANGLE_MAX_DEG_F ? LX824_ANGLE_MAX_DEG_F : angleDeg;
  }

  static uint16_t clampMoveMs(uint16_t moveMs) {
    return moveMs > LX824_MOVE_MS_MAX ? LX824_MOVE_MS_MAX : moveMs;
  }

  // 与用户示例一致：0–240° 就近映射到位置 0–1000。
  static uint16_t angleToPosition(float angleDeg) {
    const float bounded = clampAngle(angleDeg);
    const float scaled = bounded * float(LX824_POSITION_MAX) / LX824_ANGLE_MAX_DEG_F;
    return uint16_t(scaled + 0.5f);
  }

  static float positionToAngle(uint16_t position) {
    const uint16_t bounded = position > LX824_POSITION_MAX ? LX824_POSITION_MAX : position;
    return float(bounded) * LX824_ANGLE_MAX_DEG_F / float(LX824_POSITION_MAX);
  }

  // 兼容旧逻辑：500–2500 µs 等效脉宽线性对应实体 0–240°。
  static int angleToOutputPulse(float angleDeg) {
    const float bounded = clampAngle(angleDeg);
    return LX824_OUTPUT_MIN_US + int(bounded * 2000.0f / LX824_ANGLE_MAX_DEG_F + 0.5f);
  }

  static float outputPulseToAngle(int equivalentUs) {
    const int bounded = equivalentUs < LX824_OUTPUT_MIN_US ? LX824_OUTPUT_MIN_US :
                        equivalentUs > LX824_OUTPUT_MAX_US ? LX824_OUTPUT_MAX_US : equivalentUs;
    return float(bounded - LX824_OUTPUT_MIN_US) * LX824_ANGLE_MAX_DEG_F / 2000.0f;
  }

  // 55 55 FE 07 01 posL posH timeL timeH checksum；校验覆盖 ID 至时间高字节。
  static void moveFrame(float angleDeg, uint16_t moveMs, uint8_t frame[10]) {
    const uint16_t position = angleToPosition(angleDeg);
    const uint16_t duration = clampMoveMs(moveMs);
    frame[0] = 0x55;
    frame[1] = 0x55;
    frame[2] = LX824_SERVO_ID;
    frame[3] = 0x07;
    frame[4] = LX824_CMD_MOVE_TIME;
    frame[5] = uint8_t(position & 0xFF);
    frame[6] = uint8_t(position >> 8);
    frame[7] = uint8_t(duration & 0xFF);
    frame[8] = uint8_t(duration >> 8);
    uint8_t sum = 0;
    for (int index = 2; index < 9; ++index) sum = uint8_t(sum + frame[index]);
    frame[9] = uint8_t(~sum);
  }

  // 55 55 FE 03 0C checksum；用于取消上一次尚未走完的定时运动。
  static void stopFrame(uint8_t frame[6]) {
    frame[0] = 0x55;
    frame[1] = 0x55;
    frame[2] = LX824_SERVO_ID;
    frame[3] = 0x03;
    frame[4] = LX824_CMD_MOVE_STOP;
    uint8_t sum = uint8_t(frame[2] + frame[3] + frame[4]);
    frame[5] = uint8_t(~sum);
  }
};
