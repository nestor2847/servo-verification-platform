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

static constexpr float rampValue(float from, float to, uint32_t elapsed) {
  return elapsed >= PitchTrackRampMs ? to : from + (to - from) * (float(elapsed) / PitchTrackRampMs);
}

static_assert(rampValue(0, 8, 0) == 0 && rampValue(0, 8, PitchTrackRampMs / 2) == 4 &&
              rampValue(0, 8, PitchTrackRampMs) == 8, "TRACK ramp up");
static_assert(rampValue(8, 0, PitchTrackRampMs / 2) == 4 &&
              rampValue(8, 0, PitchTrackRampMs) == 0, "TRACK ramp down");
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
  const uint32_t duty = integerDuty(command);
  if (pin == PitchPin) emitPwm(duty, requestedPwm_.yaw);
  else emitPwm(requestedPwm_.pitch, duty);
}

void ServoCtrl::emitPwm(uint32_t pitchDuty, uint32_t yawDuty) {
  if (requestedPwm_.pitch == pitchDuty && requestedPwm_.yaw == yawDuty) return;
  requestedPwm_ = {pitchDuty, yawDuty};
  // LEDC 更新不在取樣迴圈內等待；長度一的佇列只保留最新輸出。
  xQueueOverwrite(pwmQueue_, &requestedPwm_);
}

void ServoCtrl::pwmWorker(void* context) {
  auto& self = *static_cast<ServoCtrl*>(context);
  PwmFrame previous{};
  PwmFrame next;
  while (true) {
    if (xQueueReceive(self.pwmQueue_, &next, portMAX_DELAY) != pdTRUE) continue;
    const uint32_t start = micros();
    if (next.pitch && next.pitch != previous.pitch) ledcWrite(PitchPin, next.pitch);
    if (next.yaw && next.yaw != previous.yaw) ledcWrite(YawPin, next.yaw);
    previous = next;
    const uint32_t elapsed = micros() - start;
    if (elapsed > self.maxPwmUs_.load()) self.maxPwmUs_.store(elapsed);
  }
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
  pwmQueue_ = xQueueCreate(1, sizeof(PwmFrame));
  if (!pwmQueue_ || xTaskCreatePinnedToCore(pwmWorker, "servo-pwm", 3072, this, 2,
                                          nullptr, portNUM_PROCESSORS > 1 ? 1 - xPortGetCoreID() : 0) != pdPASS) {
    if (pwmQueue_) vQueueDelete(pwmQueue_);
    ready_ = false;
    ledcDetach(YawPin);
    ledcDetach(PitchPin);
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
  resetTrack();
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
  resetTrack();
  yawTarget_ = command;
  write(YawPin, command);
}

void ServoCtrl::home(uint32_t now) {
  if (!ready_) return;
  pitchDeg_ = yawDeg_ = 0;
  setYaw(YawCenter);
  setPitch(PitchCenter, now);
}

void ServoCtrl::resetTrack() {
  trackActive_ = trackPitchRising_ = false;
  rampFrom_ = rampTo_ = appliedBacklash_ = 0;
}

void ServoCtrl::update(uint32_t now) {
  if (trackActive_ && now - lastTrackPwm_ >= TrackPwmMs) applyTrack(now);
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

bool ServoCtrl::track(float pitch, float yaw, uint32_t now) {
  // 兩軸都合法才接受；取消未完成的單向趨近，直接更新 PWM。
  if (!ready_ || !isfinite(pitch) || !isfinite(yaw) ||
      pitch < PitchMin || pitch > PitchMax || yaw < YawMin || yaw > YawMax) return false;
  approach_ = false;
  // 相同的原始目標保留上一個移動方向。串流回報原始目標，補償僅作用於 PWM。
  trackPitchRising_ = pitchRising(trackPitchRising_, pitchDeg_, pitch);
  pitchDeg_ = pitch;
  yawDeg_ = yaw;
  const float desired = trackPitchRising_ ? backlashDeg_ : 0.0f;
  if (desired != rampTo_) {
    // 方向再切換時從當前補償值起算，避免中途反向跳動。
    rampFrom_ = rampValue(rampFrom_, rampTo_, now - rampStart_);
    rampTo_ = desired;
    rampStart_ = now;
  }
  if (!trackActive_) {
    trackActive_ = true;
    applyTrack(now);
  }
  return true;
}

void ServoCtrl::holdTrack(uint32_t now) {
  // 逾時後不再推進漸變，也不讓停留期間改變恢復時的補償值。
  rampFrom_ = rampTo_ = appliedBacklash_;
  rampStart_ = now;
  trackActive_ = false;
}

void ServoCtrl::applyTrack(uint32_t now) {
  lastTrackPwm_ = now;
  appliedBacklash_ = rampValue(rampFrom_, rampTo_, now - rampStart_);
  const float output = compensatedPitch(pitchDeg_, true, appliedBacklash_);
  pitchOutput_ = pitchTarget_ = constrain(pitchServo(output), float(RawMin), float(RawMax));
  yawTarget_ = yawServo(yawDeg_);
  emitPwm(trackDuty(pitchOutput_), trackDuty(yawTarget_));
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
