#include "servo_ctrl.h"
#include <math.h>
using namespace Config;

static constexpr float pitchServo(float degrees) {
  const float scale = degrees < 0.0f ? PitchDegPerCmdDown : PitchDegPerCmdUp;
  return PitchCenter - degrees / scale;
}

static constexpr float pitchDegreesFromCommand(float command) {
  const float offset = PitchCenter - command;
  return offset * (offset < 0.0f ? PitchDegPerCmdDown : PitchDegPerCmdUp);
}

static constexpr float yawServo(float degrees) {
  return YawCenter + YAW_SIGN * degrees / YawDegPerCmd;
}

static constexpr uint32_t DutyMax = (1UL << PwmBits) - 1;

static constexpr uint32_t integerDuty(int command) {
  // ANGLE／RAW 保留既有整數脈寬與 duty 截斷行為。
  const int pulse = constrain(MapMinUs + command * (MapMaxUs - MapMinUs) / 180,
                              SafeMinUs, SafeMaxUs);
  return uint32_t(pulse) * DutyMax / PwmPeriodUs;
}

static constexpr uint32_t trackDuty(float command) {
  // 保留脈寬的小數，最後才四捨五入至 LEDC 可輸出的最近 duty。
  const float pulse = constrain(MapMinUs + command * (MapMaxUs - MapMinUs) / 180.0f,
                                float(SafeMinUs), float(SafeMaxUs));
  return uint32_t(pulse * DutyMax / PwmPeriodUs + 0.5f);
}

static constexpr bool pitchRising(bool previous, float current, float target) {
  return target == current ? previous : target > current;
}

static constexpr float pitchTrackCommand(float target, float backlash) {
  return constrain(pitchServo(target + backlash), PitchTrackCmdMin, PitchTrackCmdMax);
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
constexpr bool trackPitchHasHeadroom() {
  for (int target = 22; target < 30; ++target) {
    const float cmd = pitchTrackCommand(target, PitchTrackBacklashDeg);
    const float next = pitchTrackCommand(target + 1, PitchTrackBacklashDeg);
    if (next < PitchTrackCmdMin || next >= cmd || trackDuty(next) >= trackDuty(cmd)) return false;
  }
  return true;
}
static_assert(PitchTrackCmdMin >= PitchRawMin && PitchTrackCmdMax <= RawMax &&
              PitchTrackCmdMin < PitchTrackCmdMax, "TRACK mechanical limits are within servo range");
static_assert(trackPitchHasHeadroom(), "TRACK +22 through +30 has distinct safe PWM outputs");
static_assert(pitchServo(0) == PitchCenter &&
              pitchServo(20) == PitchCenter - 20.0f / PitchDegPerCmdUp &&
              pitchServo(-20) == PitchCenter + 20.0f / PitchDegPerCmdDown,
              "Pitch conversion uses the calibrated coefficient on each side of home");
static_assert(pitchTrackCommand(-1, 2) == pitchServo(1) &&
              pitchTrackCommand(-10, 2) == pitchServo(-8),
              "TRACK selects the coefficient using the compensated angle");
static_assert(pitchDegreesFromCommand(PitchCenter) == 0 &&
              pitchDegreesFromCommand(PitchCenter - 10) == 10 * PitchDegPerCmdUp &&
              pitchDegreesFromCommand(PitchCenter + 10) == -10 * PitchDegPerCmdDown,
              "Pitch command telemetry uses the inverse calibration");
static_assert(pitchTrackCommand(PitchTrackMax, PitchTrackBacklashMaxDeg) == PitchTrackCmdMin,
              "Maximum TRACK compensation respects the mechanical limit");
static_assert(pitchTrackCommand(PitchMin, 0) == PitchTrackCmdMax &&
              pitchTrackCommand(PitchMin, PitchTrackBacklashDeg) < PitchTrackCmdMax,
              "TRACK nose down keeps its original limit while compensation ramps down");

static_assert(trackDuty(pitchServo(0.03f)) + 1 == trackDuty(pitchServo(0)), "TRACK Pitch duty step");
static_assert(trackDuty(yawServo(0.03f)) + 1 == trackDuty(yawServo(0)), "TRACK Yaw duty step");
static_assert(integerDuty(90) == 4915 && integerDuty(115) == 5367, "Legacy HOME PWM duty");
static_assert(trackDuty(-500.0f) == 1638 && trackDuty(500.0f) == 7864, "TRACK pulse limits");

static constexpr bool pwmDue(uint32_t requested, uint32_t written, bool hasCalled,
                             uint32_t now, uint32_t lastCall) {
  return requested != written && (!hasCalled || now - lastCall >= PwmPeriodUs);
}

static_assert(!pwmDue(42, 42, true, PwmPeriodUs, 0), "Unchanged duty is not written");
static_assert(pwmDue(42, 0, false, 0, 0), "First duty is eligible immediately");
static_assert(!pwmDue(43, 42, true, PwmPeriodUs - 1, 0) &&
              pwmDue(43, 42, true, PwmPeriodUs, 0), "One write per channel per PWM period");
static_assert(pwmDue(43, 42, true, PwmPeriodUs - 1, UINT32_MAX), "micros rollover");

void ServoCtrl::flushChannel(int pin, PwmChannel& channel) {
  if (channel.requested == channel.written) return;
  // 此時戳用於限頻與呼叫間隔，早於實際 ledcWrite 計時點。
  const uint32_t now = micros();
  if (!pwmDue(channel.requested, channel.written, channel.hasCalled, now, channel.lastCallUs)) return;
  // 各軸獨立限頻；只取最新要求，驅動程式失敗也等下一週期才重試。
  if (channel.calls) {
    const uint32_t gap = now - channel.lastCallUs;
    if (!channel.minGapUs || gap < channel.minGapUs) channel.minGapUs = gap;
  }
  channel.lastCallUs = now;
  channel.hasCalled = true;
  ++channel.calls;
  const uint32_t oldDuty = channel.written;
  const uint32_t newDuty = channel.requested;
  // 只包住 ledcWrite 本身，包含驅動內鎖及排程等待；不含前後狀態與統計更新。
  const uint32_t writeStart = micros();
  const bool written = ledcWrite(pin, newDuty);
  const uint32_t elapsed = micros() - writeStart;
  if (written) channel.written = newDuty;

  if (elapsed > channel.maxUs) channel.maxUs = elapsed;
  if (elapsed > 1000) ++channel.slow.over1Ms;
  if (elapsed > 5000) ++channel.slow.over5Ms;
  if (elapsed > 20000) ++channel.slow.over20Ms;
  if (worstPwmCall_.axis == '-' || elapsed > worstPwmCall_.elapsedUs) {
    worstPwmCall_ = {elapsed, oldDuty, newDuty, pin == PitchPin ? 'P' : 'Y'};
  }
}

void ServoCtrl::flushPwm() {
  const uint32_t calls = pitchPwm_.calls + yawPwm_.calls;
  // 整段 flush 含兩軸節流檢查、ledcWrite、診斷與輸出狀態更新；不含取樣或 UART。
  const uint32_t start = micros();
  flushChannel(PitchPin, pitchPwm_);
  flushChannel(YawPin, yawPwm_);
  if (pitchPwm_.requested == pitchPwm_.written) {
    pitchOutput_ = requestedPitchOutput_;
    if (trackActive_) {
      appliedBacklash_ = requestedBacklash_;
      // 顯示機構界限裁切後、實際套用到 PWM 的角度補償。
      effectiveTrackBacklash_ = max(0.0f, pitchDegreesFromCommand(pitchOutput_) - pitchDeg_);
    }
  }
  if (pitchPwm_.calls + yawPwm_.calls != calls) {
    const uint32_t elapsed = micros() - start;
    if (elapsed > maxPwmUs_) maxPwmUs_ = elapsed;
  }
}

void ServoCtrl::resetTiming() {
  maxPwmUs_ = 0;
  worstPwmCall_ = {};
  pitchPwm_.slow = {};
  yawPwm_.slow = {};
  // 清統計時保留各軸最近呼叫時間，避免 RESET 讓節流提前解除。
  pitchPwm_.calls = pitchPwm_.maxUs = pitchPwm_.minGapUs = 0;
  yawPwm_.calls = yawPwm_.maxUs = yawPwm_.minGapUs = 0;
}

bool ServoCtrl::begin() {
  const bool yawAttached = ledcAttach(YawPin, PwmHz, PwmBits);
  const bool pitchAttached = ledcAttach(PitchPin, PwmHz, PwmBits);
  ready_ = yawAttached && pitchAttached;
  if (!ready_) {
    if (yawAttached) ledcDetach(YawPin);
    if (pitchAttached) ledcDetach(PitchPin);
    return false;
  }
  setYaw(YawCenter);
  requestedPitchOutput_ = PitchCenter - Overshoot;
  pitchPwm_.requested = integerDuty(PitchCenter - Overshoot);
  approach_ = true;
  flushPwm();
  return true;
}

bool ServoCtrl::atHome() const {
  return ready_ && !approach_ && pitchDeg_ == 0 && yawDeg_ == 0 &&
         pitchOutput_ == PitchCenter && yawTarget_ == YawCenter &&
         pitchPwm_.requested == pitchPwm_.written && yawPwm_.requested == yawPwm_.written &&
         (yawPwm_.written == integerDuty(YawCenter) || yawPwm_.written == trackDuty(YawCenter));
}

void ServoCtrl::setPitch(int command) {
  resetTrack();
  // 重複同一目標不會重設計時。新目標依當下實際輸出的命令重新判斷。
  if (approach_ && command == pitchTarget_) return;
  pitchTarget_ = command;
  approach_ = command < pitchOutput_;
  const int output = approach_ ? max(PitchRawMin, command - Overshoot) : command;
  approachApplied_ = false;
  requestedPitchOutput_ = output;
  pitchPwm_.requested = integerDuty(output);
}

void ServoCtrl::setYaw(int command) {
  resetTrack();
  yawTarget_ = command;
  yawPwm_.requested = integerDuty(command);
}

void ServoCtrl::home() {
  if (!ready_) return;
  pitchDeg_ = yawDeg_ = 0;
  setYaw(YawCenter);
  setPitch(PitchCenter);
}

void ServoCtrl::discardTrackOutput() {
  if (!trackActive_) return;
  pitchPwm_.requested = pitchPwm_.written;
  yawPwm_.requested = yawPwm_.written;
  requestedPitchOutput_ = pitchOutput_;
}

void ServoCtrl::resetTrack() {
  discardTrackOutput();
  trackActive_ = trackPitchRising_ = false;
  rampFrom_ = rampTo_ = appliedBacklash_ = effectiveTrackBacklash_ = 0;
}

void ServoCtrl::update(uint32_t now) {
  if (trackActive_ && now != lastTrackCalcMs_) applyTrack(now);
  if (approach_ && approachApplied_ && now - approachStart_ >= OvershootMs) {
    requestedPitchOutput_ = pitchTarget_;
    pitchPwm_.requested = integerDuty(static_cast<int>(pitchTarget_));
    approach_ = false;
  }
  flushPwm();
  if (approach_ && !approachApplied_ && pitchPwm_.requested == pitchPwm_.written) {
    // 單向趨近的等待從超調 duty 寫入後起算。
    approachApplied_ = true;
    approachStart_ = millis();
  }
}

bool ServoCtrl::angle(char axis, float degrees) {
  if (!ready_ || !isfinite(degrees)) return false;
  if (axis == 'P' && degrees >= PitchMin && degrees <= PitchMax) {
    pitchDeg_ = degrees;
    setPitch(lroundf(pitchServo(degrees)));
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
      pitch < PitchMin || pitch > PitchTrackMax || yaw < YawMin || yaw > YawMax) return false;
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
  trackActive_ = true;
  lastTrackCalcMs_ = now - 1;  // 下一次 update 合併當前最新命令。
  return true;
}

void ServoCtrl::holdTrack(uint32_t now) {
  // 逾時後不再推進漸變，也不讓停留期間改變恢復時的補償值。
  discardTrackOutput();
  rampFrom_ = rampTo_ = appliedBacklash_;
  rampStart_ = now;
  trackActive_ = false;
}

void ServoCtrl::applyTrack(uint32_t now) {
  lastTrackCalcMs_ = now;
  requestedBacklash_ = rampValue(rampFrom_, rampTo_, now - rampStart_);
  requestedPitchOutput_ = pitchTarget_ = pitchTrackCommand(pitchDeg_, requestedBacklash_);
  yawTarget_ = yawServo(yawDeg_);
  pitchPwm_.requested = trackDuty(requestedPitchOutput_);
  yawPwm_.requested = trackDuty(yawTarget_);
}

bool ServoCtrl::raw(char axis, int command) {
  if (!ready_ || (axis != 'P' && axis != 'Y') || command < rawMinForAxis(axis) || command > RawMax) return false;
  if (axis == 'P') {
    pitchDeg_ = pitchDegreesFromCommand(command);
    setPitch(command);
    return true;
  }
  if (axis == 'Y') {
    yawDeg_ = (command - YawCenter) * YawDegPerCmd / YAW_SIGN;
    setYaw(command);
    return true;
  }
  return false;
}
