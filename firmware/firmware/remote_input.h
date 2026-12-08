#pragma once
#include "config.h"
#if ENABLE_REMOTE
#include "servo_ctrl.h"

class RemoteInput {
 public:
  bool command(ServoCtrl& servo, const char* verb, const char* arg, const char* value, const char* extra);
  void update(ServoCtrl& servo, bool motionReady);
  void status() const;
  bool enabled() const { return source_ != Source::Off && !failed_; }

 private:
  enum class Source { Off, EspNow, Wired };
  bool start(Source source);
  void stop(ServoCtrl& servo);
  Source source_ = Source::Off;
  bool failed_ = false, link_ = false, armed_ = false, active_ = false;
  bool rawEnabled_ = false;
  uint32_t lastRaw_ = 0;
  RemoteWire::SensorCounters sensorCounters_{};
  bool sensorStatsAvailable_ = false;
  bool seen_ = false, test_ = false, pressed_ = false, sensorOK_ = false;
  uint32_t lastRx_ = 0, lastControl_ = 0, lastOutput_ = 0, seqOut_ = 0;
  int rssi_ = 0;
  float handPitch_ = 0, handRoll_ = 0, zeroPitch_ = 0, zeroRoll_ = 0, startPitch_ = 0, startYaw_ = 0;
};
extern RemoteInput remoteInput;
#endif
