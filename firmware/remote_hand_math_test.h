#pragma once
#include "remote_hand_math.h"

namespace RemoteHandMath {
constexpr bool near(float value, float expected, float tolerance = 0.01f) {
  return value > expected - tolerance && value < expected + tolerance;
}

constexpr auto Flat = mount(anglesFromAccel(0, 0, 16384), true);
constexpr auto TiltSensorPitch = mount(anglesFromAccel(8192, 0, 14189), true);
constexpr auto TiltSensorRoll = mount(anglesFromAccel(0, -8192, 14189), true);
static_assert(near(Flat.pitch, 0) && near(Flat.roll, 0), "Level accelerometer");
static_assert(near(TiltSensorPitch.pitch, 0) && near(TiltSensorPitch.roll, -30), "Swap sensor pitch");
static_assert(near(TiltSensorRoll.pitch, -30) && near(TiltSensorRoll.roll, 0), "Swap sensor roll");
static_assert(inRange({-80, 80}) && !inRange({0, 80.1f}) && !inRange({-80.1f, 0}),
              "Both hand axes must be within 80 degrees");
static_assert(!inRange(mount(anglesFromAccel(0, 16384, 0), true)), "Sideways sample is invalid");
static_assert(wrap(180) == -180 && wrap(-181) == 179 &&
                  near(filter({179, 0}, {-179, 0}, 150).pitch, -179.736f),
              "Filter follows the short arc and normalizes the output");

// 用不同取樣間隔推進同一個固定輸入，檢查收斂後不再變動。
constexpr bool settles() {
  Angles current = Flat;
  for (int i = 0; i < 1500; ++i) current = filter(current, TiltSensorRoll, i % 2 ? 25 : 15);
  const Angles next = filter(current, TiltSensorRoll, 20);
  return near(current.pitch, -30) && near(current.roll, 0) &&
         next.pitch == current.pitch && next.roll == current.roll;
}
static_assert(near(filter(Flat, TiltSensorRoll, 150).pitch, -18.96f, 0.02f) && settles(),
              "150 ms time constant and no drift on fixed input");
}
