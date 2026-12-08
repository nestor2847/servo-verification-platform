#pragma once
#include "remote_hand_filter.h"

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
constexpr bool holdsDynamicAndTimesOut() {
  HandFilter hand;
  const Angles outside{120, 0};
  hand.update(outside, true, 0);
  if (hand.valid) return false;
  hand.update(TiltSensorRoll, false, 20);
  hand.update(outside, true, 40);
  hand.update(outside, true, 40 + REMOTE_DYNAMIC_HOLD_MS);
  if (!hand.valid || hand.output.pitch != TiltSensorRoll.pitch ||
      hand.filtered.pitch != TiltSensorRoll.pitch) return false;
  hand.update(outside, true, 41 + REMOTE_DYNAMIC_HOLD_MS);
  if (hand.valid) return false;
  hand.update(TiltSensorRoll, false, 61 + REMOTE_DYNAMIC_HOLD_MS);
  return hand.valid;
}
static_assert(dynamicAcceleration(0, 0, 23000) && !dynamicAcceleration(0, 0, 16384) &&
                  holdsDynamicAndTimesOut(),
              "Dynamic acceleration holds the last valid angle only for the grace period");

constexpr bool toleratesShortTiltAndRejectsSustainedTilt() {
  HandFilter hand;
  hand.update({79, 0}, false, 0);
  hand.update({105, 0}, false, 20);
  if (!hand.valid || hand.output.pitch != 79 || !hand.outside) return false;
  hand.update({50, 0}, false, 40);
  if (!hand.valid || hand.outside) return false;
  hand.update({105, 0}, false, 60);
  hand.update({105, 0}, false, 60 + REMOTE_OUT_OF_RANGE_MS - 1);
  if (!hand.valid) return false;
  hand.update({105, 0}, false, 60 + REMOTE_OUT_OF_RANGE_MS);
  return !hand.valid;
}
static_assert(toleratesShortTiltAndRejectsSustainedTilt(), "Filtered tilt must persist before stopping");

constexpr bool countsButtonChanges() {
  HandButton button;
  button.update(true, 5);
  button.update(false, 10);
  button.update(true, 20);
  button.update(true, 40);
  return button.glitches == 1 && button.edges == 1 && button.pressed;
}
static_assert(countsButtonChanges(), "Debounce counts rejected excursions and accepted transitions");

static_assert(near(filter(Flat, TiltSensorRoll, 150).pitch, -18.96f, 0.02f) && settles(),
              "150 ms time constant and no drift on fixed input");
}
