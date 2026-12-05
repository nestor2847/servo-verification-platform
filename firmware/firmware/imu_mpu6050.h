#pragma once
#include "config.h"

struct ImuSample {
  int16_t ax, ay, az, gx, gy, gz;
};

class ImuMpu6050 {
 public:
  enum class Result { Sample, Waiting, Fault, Recovered };
  bool begin(uint32_t now);
  Result poll(uint32_t now, ImuSample& sample);
  void recoverBus();
  bool ready() const { return ready_; }
  uint8_t whoAmI() const { return id_; }

 private:
  bool startBus();
  bool init();
  bool ready_ = false;
  uint8_t failures_ = 0, id_ = 0;
  uint32_t retrySince_ = 0;
};
