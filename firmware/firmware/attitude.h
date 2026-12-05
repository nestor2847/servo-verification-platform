#pragma once
#include "imu_mpu6050.h"

class Attitude {
 public:
  enum class Update { None, Calibrated, CalibrationFailed, Filtered };
  void requestZero();
  void invalidate();
  bool busy() const { return pending_; }
  bool zeroed() const { return zeroed_; }
  Update update(const ImuSample& sample, uint32_t nowUs, uint32_t nowMs, bool home);
  float pitch() const { return pitch_; }
  float roll() const { return roll_; }
  float pitch0() const { return pitch0_; }
  float roll0() const { return roll0_; }
  float biasX() const { return biasX_; }
  float biasY() const { return biasY_; }
  float biasZ() const { return biasZ_; }

 private:
  bool pending_ = false, settling_ = false, zeroed_ = false, filterReady_ = false;
  uint16_t count_ = 0;
  int32_t ax_ = 0, ay_ = 0, az_ = 0, gx_ = 0, gy_ = 0, gz_ = 0;
  uint32_t settleStart_ = 0, lastUs_ = 0;
  float pitch0_ = 0, roll0_ = 0, biasX_ = 0, biasY_ = 0, biasZ_ = 0;
  float pitch_ = 0, roll_ = 0;
};
