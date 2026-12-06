#include "servo_ctrl.h"
#include <math.h>
using namespace Config;

static int pitchServo(float degrees) {
  return lroundf(PitchCenter - degrees / PitchDegPerCmd);
}

static int yawServo(float degrees) {
  return lroundf(YawCenter + YAW_SIGN * degrees / YawDegPerCmd);
}

void ServoCtrl::write(int pin, int command) {
  // 校正映射允許 Yaw 角度模式超過命令 180；最終脈寬仍受硬限制。
  const int pulse = constrain(MapMinUs + command * (MapMaxUs - MapMinUs) / 180,
                              SafeMinUs, SafeMaxUs);
  const uint32_t duty = uint32_t(pulse) * ((1UL << PwmBits) - 1) / (1000000UL / PwmHz);
  ledcWrite(pin, duty);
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
  write(PitchPin, pitchOutput_);
  approach_ = true;
  approachStart_ = now;
  return true;
}

bool ServoCtrl::atHome() const {
  return ready_ && !approach_ && pitchDeg_ == 0 && yawDeg_ == 0 &&
         pitchOutput_ == PitchCenter && yawTarget_ == YawCenter;
}

void ServoCtrl::setPitch(int command, uint32_t now) {
  // 重複同一目標不會重設計時。新目標依當下實際輸出的命令重新判斷。
  if (approach_ && command == pitchTarget_) return;
  pitchTarget_ = command;
  approach_ = command < pitchOutput_;
  if (approach_) {
    pitchOutput_ = max(RawMin, command - Overshoot);
    approachStart_ = now;
  } else {
    pitchOutput_ = command;
  }
  write(PitchPin, pitchOutput_);
}

void ServoCtrl::setYaw(int command) {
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
  write(PitchPin, pitchOutput_);
  approach_ = false;
}

bool ServoCtrl::angle(char axis, float degrees, uint32_t now) {
  if (!ready_ || !isfinite(degrees)) return false;
  if (axis == 'P' && degrees >= PitchMin && degrees <= PitchMax) {
    pitchDeg_ = degrees;
    setPitch(pitchServo(degrees), now);
    return true;
  }
  if (axis == 'Y' && degrees >= YawMin && degrees <= YawMax) {
    yawDeg_ = degrees;
    setYaw(yawServo(degrees));
    return true;
  }
  return false;
}

bool ServoCtrl::track(float pitch, float yaw) {
  // 兩軸都合法才接受；取消未完成的單向趨近，直接更新 PWM。
  if (!ready_ || !isfinite(pitch) || !isfinite(yaw) ||
      pitch < PitchMin || pitch > PitchMax || yaw < YawMin || yaw > YawMax) return false;
  approach_ = false;
  pitchDeg_ = pitch;
  yawDeg_ = yaw;
  pitchOutput_ = pitchTarget_ = pitchServo(pitch);
  write(PitchPin, pitchOutput_);
  setYaw(yawServo(yaw));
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
