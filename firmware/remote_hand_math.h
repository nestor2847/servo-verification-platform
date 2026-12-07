#pragma once

namespace RemoteHandMath {
// GY-521 在手持麵包板上旋轉 90°。無線與 Wire1 使用同一份安裝設定。
constexpr bool REMOTE_SWAP_AXES = true;
constexpr float DegreesPerRadian = 57.29577951308232f;
constexpr float TauMs = 150.0f;
constexpr float LimitDeg = 80.0f;

struct Angles {
  float pitch;
  float roll;
};

constexpr float wrap(float degrees) {
  while (degrees >= 180.0f) degrees -= 360.0f;
  while (degrees < -180.0f) degrees += 360.0f;
  return degrees;
}

constexpr Angles anglesFromAccel(float ax, float ay, float az) {
  return {wrap(__builtin_atan2f(-ax, __builtin_sqrtf(ay * ay + az * az)) * DegreesPerRadian),
          wrap(__builtin_atan2f(ay, az) * DegreesPerRadian)};
}

constexpr Angles mount(Angles sensor, bool swap = REMOTE_SWAP_AXES) {
  return swap ? Angles{sensor.roll, sensor.pitch} : sensor;
}

constexpr bool inRange(Angles hand) {
  return hand.pitch >= -LimitDeg && hand.pitch <= LimitDeg &&
         hand.roll >= -LimitDeg && hand.roll <= LimitDeg;
}

constexpr Angles filter(Angles previous, Angles target, float dtMs) {
  const float gain = 1.0f - __builtin_expf(-dtMs / TauMs);
  return {wrap(previous.pitch + gain * wrap(target.pitch - previous.pitch)),
          wrap(previous.roll + gain * wrap(target.roll - previous.roll))};
}
}
