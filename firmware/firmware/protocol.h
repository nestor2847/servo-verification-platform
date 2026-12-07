#pragma once
#include "attitude.h"
#include "servo_ctrl.h"

class Protocol {
 public:
  void recordSampleTiming(uint32_t slots, uint32_t imuUs);
  void recordPollTiming(uint32_t elapsedUs);
  void poll(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude);
  void sample(uint32_t now, const ImuSample& data, const ServoCtrl& servo, const Attitude& attitude);

 private:
  uint32_t maxTrackUs_ = 0, maxPollUs_ = 0, maxImuUs_ = 0, maxFormatUs_ = 0, maxTxUs_ = 0;
  uint32_t skippedSlots_ = 0, txDrops_ = 0;
  bool timingReset_ = false;
  void command(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude);
  char line_[64] = {};
  size_t length_ = 0;
  bool discard_ = false, stream_ = false, tracking_ = false;
  uint32_t lastTrackMs_ = 0;
  uint32_t sequence_ = 0;
};
