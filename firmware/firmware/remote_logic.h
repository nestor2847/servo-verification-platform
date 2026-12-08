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
struct Reception {
  uint32_t received = 0, lost = 0, overwritten = 0, pendingResets = 0;
  uint32_t lastRadioStamp = 0;
  uint16_t lastRadioSeq = 0;
  bool pending = false, seenRadio = false;

  constexpr void record() {
    ++received;
    if (pending) ++overwritten;
    pending = true;
  }

  constexpr void recordRadio(uint16_t seq, uint32_t stamp) {
    record();
    const uint16_t delta = static_cast<uint16_t>(seq - lastRadioSeq);
    if (!seenRadio || !linkFresh(stamp, lastRadioStamp) || delta > Config::RemoteMaxSeqAdvance) {
      ++pendingResets;
    } else if (delta > 0) {
      lost += delta - 1;
    }
    seenRadio = true;
    lastRadioSeq = seq;
    lastRadioStamp = stamp;
  }

  constexpr void consume() {
    pending = false;
    pendingResets = 0;
  }
};

constexpr bool receptionCountsIndependentGaps() {
  Reception rx;
  rx.recordRadio(10, 0);
  if (rx.pendingResets != 1) return false;
  rx.consume();
  rx.recordRadio(13, 20);
  rx.recordRadio(14, 40);
  rx.recordRadio(14, 60);
  return rx.received == 4 && rx.lost == 2 && rx.overwritten == 2 && rx.pendingResets == 0;
}
static_assert(receptionCountsIndependentGaps(), "Sequence gaps, duplicate and mailbox overwrites");

constexpr bool receptionResetsSequence() {
  Reception rx;
  rx.recordRadio(UINT16_MAX, 0);
  rx.consume();
  rx.recordRadio(0, 20);
  if (rx.lost != 0 || rx.pendingResets != 0) return false;
  rx.recordRadio(50, 40);
  rx.recordRadio(0, 60);
  if (rx.lost != 49 || rx.pendingResets != 1) return false;
  rx.recordRadio(90, 60 + RemoteWire::LinkTimeoutMs + 1);
  return rx.lost == 49 && rx.pendingResets == 2;
}
static_assert(receptionResetsSequence(), "Sequence wrap, transmitter restart and link recovery");

// 按鈕持續按下時，感測器失效仍應停住，恢復有效也不能自動再控制。
static_assert(!nextButton(nextButton({true, true}, false, true), true, true).active,
              "Held button cannot bypass sensor validity or rearm");
static_assert(!nextButton({}, true, true).active, "Must release before enabling");
static_assert(nextButton(nextButton({}, true, false), true, true).active, "Release then press");
static_assert(!nextButton(nextButton({true, true}, false, false), true, true).active, "Loss requires a new edge");
static_assert(deadzone(-2) == 0 && deadzone(2.1f) == 2.1f, "Deadzone");
static_assert(bounded(31, -40, 30) == 30 && bounded(-41, -40, 40) == -40, "Servo bounds");
static_assert(linkFresh(200, 0) && !linkFresh(201, 0) && linkFresh(4, UINT32_MAX - 15), "Link timeout and wrap");
}
#endif
