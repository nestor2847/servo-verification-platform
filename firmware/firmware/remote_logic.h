#pragma once
#include "config.h"
#if ENABLE_REMOTE
#include "../remote_packet.h"

namespace RemoteLogic {
struct ButtonState { bool armed = false, active = false; };

constexpr ButtonState nextButton(ButtonState previous, bool valid, bool pressed) {
  if (!valid) return {};
  if (!pressed) return {true, false};
  return {previous.armed, previous.armed};
}
constexpr float deadzone(float value) {
  return value >= -2 && value <= 2 ? 0 : value;
}
constexpr float bounded(float value, float low, float high) {
  return value < low ? low : value > high ? high : value;
}
constexpr float relativeTarget(float start, float delta, float low, float high) {
  return bounded(start + deadzone(delta), low, high);
}
static_assert(relativeTarget(10, -1, -40, 30) == 10 && relativeTarget(10, 5, -40, 30) == 15 &&
              relativeTarget(28, 5, -40, 30) == 30, "Relative target from press origin");
constexpr bool linkFresh(uint32_t now, uint32_t stamp) {
  return now - stamp <= RemoteWire::LinkTimeoutMs;
}
static_assert(!nextButton({}, true, true).active, "Must release before enabling");
static_assert(nextButton(nextButton({}, true, false), true, true).active, "Release then press");
static_assert(!nextButton(nextButton({true, true}, false, false), true, true).active, "Loss requires a new edge");
static_assert(deadzone(-2) == 0 && deadzone(2.1f) == 2.1f, "Deadzone");
static_assert(bounded(31, -40, 30) == 30 && bounded(-41, -40, 40) == -40, "Servo bounds");
static_assert(linkFresh(200, 0) && !linkFresh(201, 0) && linkFresh(4, UINT32_MAX - 15), "Link timeout and wrap");
}
#endif
