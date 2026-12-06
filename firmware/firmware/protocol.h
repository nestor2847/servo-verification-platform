#pragma once
#include "attitude.h"
#include "servo_ctrl.h"

class Protocol {
 public:
  void poll(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude);
  void sample(uint32_t now, const ImuSample& data, const ServoCtrl& servo, const Attitude& attitude);

 private:
  void command(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude);
  char line_[64] = {};
  size_t length_ = 0;
  bool discard_ = false, stream_ = false, tracking_ = false;
  uint32_t lastTrackMs_ = 0;
  uint32_t sequence_ = 0;
};
