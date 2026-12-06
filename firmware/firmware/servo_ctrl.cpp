#include "servo_ctrl.h"
#include <math.h>
using namespace Config;

static constexpr float pitchServo(float degrees) {
  return PitchCenter - degrees / PitchDegPerCmd;
}

static constexpr float yawServo(float degrees) {
  return YawCenter + YAW_SIGN * degrees / YawDegPerCmd;
}

static constexpr uint32_t DutyMax = (1UL << PwmBits) - 1;
static constexpr uint32_t PeriodUs = 1000000UL / PwmHz;

static constexpr uint32_t integerDuty(int command) {
  // ANGLE／RAW 保留既有整數脈寬與 duty 截斷行為。
  const int pulse = constrain(MapMinUs + command * (MapMaxUs - MapMinUs) / 180,
                              SafeMinUs, SafeMaxUs);
  return uint32_t(pulse) * DutyMax / PeriodUs;
}

static constexpr uint32_t trackDuty(float command) {
  // 保留脈寬的小數，最後才四捨五入至 LEDC 可輸出的最近 duty。
  const float pulse = constrain(MapMinUs + command * (MapMaxUs - MapMinUs) / 180.0f,
                                float(SafeMinUs), float(SafeMaxUs));
  return uint32_t(pulse * DutyMax / PeriodUs + 0.5f);
}

static constexpr bool pitchRising(bool previous, float current, float target) {
  return target == current ? previous : target > current;
}

static constexpr float compensatedPitch(float target, bool rising, float backlash) {
  return constrain(target + (rising ? backlash : 0.0f), PitchMin, PitchMax);
}

static_assert(pitchRising(false, 0, 1) && pitchRising(true, 1, 1), "TRACK upward and hold");
static_assert(!pitchRising(true, 1, 0) && !pitchRising(false, 0, 0), "TRACK downward and hold");
static_assert(compensatedPitch(10, true, 8) == 18 && compensatedPitch(10, false, 8) == 10,
              "TRACK directional compensation");
static_assert(compensatedPitch(29, true, 15) == PitchMax, "TRACK calibrated Pitch limit");

static_assert(trackDuty(pitchServo(0.03f)) + 1 == trackDuty(pitchServo(0)), "TRACK Pitch duty step");
static_assert(trackDuty(yawServo(0.03f)) + 1 == trackDuty(yawServo(0)), "TRACK Yaw duty step");
static_assert(integerDuty(90) == 4915 && integerDuty(115) == 5367, "Legacy HOME PWM duty");
static_assert(trackDuty(-500.0f) == 1638 && trackDuty(500.0f) == 7864, "TRACK pulse limits");

void ServoCtrl::write(int pin, int command) {
  ledcWrite(pin, integerDuty(command));
}

bool ServoCtrl::begin(uint32_t now) {
  const bool yawAttached = ledcAttach(YawPin, PwmHz, PwmBits);
  const bool pitchAttached = ledcAttach(PitchPin, PwmHz, PwmBits);
  ready_ = yawAttached && pitchAttached;
  if (!ready_) {
    if (yawAttached) ledcDetach(YawPin);
    if (pitchAttached) ledcDetach(PitchPin);
    return false;
  }
  setYaw(YawCenter);
  pitchOutput_ = PitchCenter - Overshoot;
  write(PitchPin, PitchCenter - Overshoot);
  approach_ = true;
  approachStart_ = now;
  return true;
}

bool ServoCtrl::atHome() const {
  return ready_ && !approach_ && pitchDeg_ == 0 && yawDeg_ == 0 &&
         pitchOutput_ == PitchCenter && yawTarget_ == YawCenter;
}

void ServoCtrl::setPitch(int command, uint32_t now) {
  trackPitchRising_ = false;
  // 重複同一目標不會重設計時。新目標依當下實際輸出的命令重新判斷。
  if (approach_ && command == pitchTarget_) return;
  pitchTarget_ = command;
  approach_ = command < pitchOutput_;
  const int output = approach_ ? max(RawMin, command - Overshoot) : command;
  if (approach_) approachStart_ = now;
  pitchOutput_ = output;
  write(PitchPin, output);
}

void ServoCtrl::setYaw(int command) {
  trackPitchRising_ = false;
  yawTarget_ = command;
  write(YawPin, command);
}

void ServoCtrl::home(uint32_t now) {
  if (!ready_) return;
  pitchDeg_ = yawDeg_ = 0;
  setYaw(YawCenter);
  setPitch(PitchCenter, now);
}

void ServoCtrl::update(uint32_t now) {
  if (!approach_ || now - approachStart_ < OvershootMs) return;
  pitchOutput_ = pitchTarget_;
  write(PitchPin, static_cast<int>(pitchTarget_));
  approach_ = false;
}

bool ServoCtrl::angle(char axis, float degrees, uint32_t now) {
  if (!ready_ || !isfinite(degrees)) return false;
  if (axis == 'P' && degrees >= PitchMin && degrees <= PitchMax) {
    pitchDeg_ = degrees;
    setPitch(lroundf(pitchServo(degrees)), now);
    return true;
  }
  if (axis == 'Y' && degrees >= YawMin && degrees <= YawMax) {
    yawDeg_ = degrees;
    setYaw(lroundf(yawServo(degrees)));
    return true;
  }
  return false;
}

bool ServoCtrl::setBacklash(float degrees) {
  if (!isfinite(degrees) || degrees < 0 || degrees > PitchTrackBacklashMaxDeg) return false;
  backlashDeg_ = degrees;
  return true;
}

bool ServoCtrl::track(float pitch, float yaw) {
  // 兩軸都合法才接受；取消未完成的單向趨近，直接更新 PWM。
  if (!ready_ || !isfinite(pitch) || !isfinite(yaw) ||
      pitch < PitchMin || pitch > PitchMax || yaw < YawMin || yaw > YawMax) return false;
  approach_ = false;
  // 相同的原始目標保留上一個移動方向。串流回報原始目標，補償僅作用於 PWM。
  trackPitchRising_ = pitchRising(trackPitchRising_, pitchDeg_, pitch);
  pitchDeg_ = pitch;
  yawDeg_ = yaw;
  const float output = compensatedPitch(pitch, trackPitchRising_, backlashDeg_);
  pitchOutput_ = pitchTarget_ = constrain(pitchServo(output), float(RawMin), float(RawMax));
  yawTarget_ = yawServo(yaw);
  ledcWrite(PitchPin, trackDuty(pitchOutput_));
  ledcWrite(YawPin, trackDuty(yawTarget_));
  return true;
}

bool ServoCtrl::raw(char axis, int command, uint32_t now) {
  if (!ready_ || command < RawMin || command > RawMax) return false;
  if (axis == 'P') {
    pitchDeg_ = (PitchCenter - command) * PitchDegPerCmd;
    setPitch(command, now);
    return true;
  }
  if (axis == 'Y') {
    yawDeg_ = (command - YawCenter) * YawDegPerCmd / YAW_SIGN;
    setYaw(command);
    return true;
  }
  return false;
}
