#include "../LX824.h"
#include "../ServoCalibration.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static void expect(float actual, float expected, float tolerance = .001f) {
  assert(std::fabs(actual - expected) <= tolerance);
}

static void checkFrame(const uint8_t *actual, const uint8_t *expected, size_t length) {
  for (size_t index = 0; index < length; ++index) assert(actual[index] == expected[index]);
}

int main() {
  // 0–240° 对应位置 0–1000，中位 120° 对应 500。
  assert(Lx824Protocol::angleToPosition(-10) == 0);
  assert(Lx824Protocol::angleToPosition(0) == 0);
  assert(Lx824Protocol::angleToPosition(60) == 250);
  assert(Lx824Protocol::angleToPosition(120) == 500);
  assert(Lx824Protocol::angleToPosition(180) == 750);
  assert(Lx824Protocol::angleToPosition(240) == 1000);
  assert(Lx824Protocol::angleToPosition(270) == 1000);
  expect(Lx824Protocol::positionToAngle(500), 120);
  assert(Lx824Protocol::angleToOutputPulse(0) == 500);
  assert(Lx824Protocol::angleToOutputPulse(120) == 1500);
  assert(Lx824Protocol::angleToOutputPulse(240) == 2500);
  expect(Lx824Protocol::outputPulseToAngle(500), 0);
  expect(Lx824Protocol::outputPulseToAngle(1500), 120);
  expect(Lx824Protocol::outputPulseToAngle(2500), 240);

  uint8_t frame[10];
  const uint8_t zero800[10] = {0x55,0x55,0xFE,0x07,0x01,0x00,0x00,0x20,0x03,0xD6};
  const uint8_t center800[10] = {0x55,0x55,0xFE,0x07,0x01,0xF4,0x01,0x20,0x03,0xE1};
  const uint8_t full800[10] = {0x55,0x55,0xFE,0x07,0x01,0xE8,0x03,0x20,0x03,0xEB};
  Lx824Protocol::moveFrame(0,800,frame); checkFrame(frame,zero800,10);
  Lx824Protocol::moveFrame(120,800,frame); checkFrame(frame,center800,10);
  Lx824Protocol::moveFrame(240,800,frame); checkFrame(frame,full800,10);
  // 连续控制周期帧：位置500、时间10ms。
  Lx824Protocol::moveFrame(120,10,frame);
  const uint8_t center10[10] = {0x55,0x55,0xFE,0x07,0x01,0xF4,0x01,0x0A,0x00,0xFA};
  checkFrame(frame,center10,10);
  // 未给出的超限值被限幅，不产生越界时间/位置。
  Lx824Protocol::moveFrame(999,65535,frame);
  const uint8_t saturated[10] = {0x55,0x55,0xFE,0x07,0x01,0xE8,0x03,0x30,0x75,0x69};
  checkFrame(frame,saturated,10);

  uint8_t stop[6];
  Lx824Protocol::stopFrame(stop);
  const uint8_t expectedStop[6] = {0x55,0x55,0xFE,0x03,0x0C,0xF2};
  checkFrame(stop,expectedStop,6);

  // 新标定中位固定120°；旧175°配置invalid，必须隔离。
  ServoCalibration calibration{1868,120,0,1};
  assert(calibration.valid());
  const int centers[2] = {1868,LX824_OUTPUT_CENTER_US};
  const auto travel = calibration.commandTravel(centers);
  assert(travel.low[1] == ELEVATION_MIN_US && travel.high[1] == ELEVATION_MAX_US);
  assert(calibration.outputUs(1,ELEVATION_MIN_US,LX824_OUTPUT_CENTER_US) == ELEVATION_MAX_US);
  assert(calibration.outputUs(1,ELEVATION_MAX_US,LX824_OUTPUT_CENTER_US) == ELEVATION_MIN_US);
  assert(calibration.outputUs(1,LX824_OUTPUT_CENTER_US,LX824_OUTPUT_CENTER_US) == LX824_OUTPUT_CENTER_US);
  const auto fullManual = calibration.manualPhysicalRangeDeg();
  expect(fullManual.low,0); expect(fullManual.high,240);
  ServoCalibration oldPitch = calibration;
  oldPitch.elevationDeg = 175;
  assert(!oldPitch.valid());
  ServoCalibration legacy{1868,175,1,0};
  legacy.travel[0] = {900,1868,2000};
  legacy.travel[1] = {1590,1800,1810};
  const ServoCalibration migrated = ServoCalibration::migrateLegacyAzimuth(legacy,1868,true);
  assert(migrated.valid());
  assert(migrated.azimuthTenths == 1868 && migrated.azimuthReversed == 1);
  assert(migrated.travel[0].zero == 1868 && migrated.travel[1].empty());
  assert(migrated.elevationDeg == 120 && migrated.elevationReversed == 1);

  // 手工扫程自动/手动范围：自动仍交叠±25°安全窗口，手动可到已保存机械端点。
  ServoCalibration limited = calibration;
  limited.travel[1] = {1400,1500,1600};
  assert(limited.valid());
  const auto limitedTravel = limited.commandTravel(centers);
  assert(limitedTravel.low[1] == 1400 && limitedTravel.high[1] == 1600);
  const auto manual = limited.manualPhysicalRangeDeg();
  expect(manual.low,108); expect(manual.high,132);
  ServoCalibration nonReversed = limited;
  nonReversed.elevationReversed = 0;
  const auto forward = nonReversed.commandTravel(centers);
  assert(forward.low[1] == 1400 && forward.high[1] == 1600);
  assert(nonReversed.outputUs(1,ELEVATION_MIN_US,LX824_OUTPUT_CENTER_US) == 1400);
  // 保存的机械端点再宽也不能扩大自动 ±25° 安全窗口；手动仍可使用端点内全范围。
  ServoCalibration wide = calibration;
  wide.travel[1] = {600,1500,1800};
  assert(wide.valid());
  const auto wideTravel = wide.commandTravel(centers);
  assert(wideTravel.low[1] == ELEVATION_MIN_US && wideTravel.high[1] == ELEVATION_MAX_US);
  const auto wideManual = wide.manualPhysicalRangeDeg();
  expect(wideManual.low,12); expect(wideManual.high,156);
  ServoCalibration badZero = calibration;
  badZero.travel[1] = {1100,1400,1800};
  assert(!badZero.valid());
  std::puts("PASS LX-824 frames, checksum, stop, 0-240 mapping, manual limits and calibration isolation");
}
