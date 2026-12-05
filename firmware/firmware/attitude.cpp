#include "attitude.h"
#include <math.h>
using namespace Config;

static float pitchDeg(float ax, float az) { return -atan2f(ax, -az) * RAD_TO_DEG; }
static float rollDeg(float ay, float az) { return atan2f(ay, -az) * RAD_TO_DEG; }

// 角度跨過 ±180° 時取最短差，避免補償方向跳轉。
static float relative(float value, float reference) {
  return remainderf(value - reference, 360.0f);
}

void Attitude::requestZero() {
  pending_ = true;
  settling_ = false;
  count_ = 0;
  ax_ = ay_ = az_ = gx_ = gy_ = gz_ = 0;
}

void Attitude::invalidate() {
  pending_ = zeroed_ = filterReady_ = false;
}

Attitude::Update Attitude::update(const ImuSample& s, uint32_t nowUs, uint32_t nowMs, bool home) {
  if (pending_) {
    // 伺服完成單向趨近後才起算靜置時間，校正期間每個排程只取一筆。
    if (!home) {
      if (settling_) {
        pending_ = false;
        return Update::CalibrationFailed;
      }
      return Update::None;
    }
    if (!settling_) {
      settling_ = true;
      settleStart_ = nowMs;
    }
    if (nowMs - settleStart_ < SettleMs) return Update::None;
    ax_ += s.ax; ay_ += s.ay; az_ += s.az;
    gx_ += s.gx; gy_ += s.gy; gz_ += s.gz;
    if (++count_ < ZeroSamples) return Update::None;
    pitch0_ = pitchDeg(ax_, az_);
    roll0_ = rollDeg(ay_, az_);
    biasX_ = float(gx_) / count_;
    biasY_ = float(gy_) / count_;
    biasZ_ = float(gz_) / count_;
    pending_ = filterReady_ = false;
    zeroed_ = true;
    return Update::Calibrated;
  }
  if (!zeroed_) return Update::None;
  const float p = relative(pitchDeg(s.ax, s.az), pitch0_);
  const float r = relative(rollDeg(s.ay, s.az), roll0_);
  if (!filterReady_) {
    pitch_ = p;
    roll_ = r;
    filterReady_ = true;
  } else {
    const float dt = (nowUs - lastUs_) * 1e-6f;
    const float alpha = expf(-dt / TauSeconds);
    const float pNext = pitch_ + GYRO_PITCH_SIGN * (s.gy - biasY_) / GyroCountsPerDps * dt;
    const float rNext = roll_ + GYRO_ROLL_SIGN * (s.gx - biasX_) / GyroCountsPerDps * dt;
    pitch_ = relative(pNext + (1 - alpha) * relative(p, pNext), 0);
    roll_ = relative(rNext + (1 - alpha) * relative(r, rNext), 0);
  }
  lastUs_ = nowUs;
  return Update::Filtered;
}
