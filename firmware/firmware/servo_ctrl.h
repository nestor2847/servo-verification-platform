#pragma once
#include "config.h"

class ServoCtrl {
 public:
  bool begin(uint32_t now);
  bool ready() const { return ready_; }
  bool busy() const { return approach_; }
  bool atHome() const;
  void home(uint32_t now);
  void update(uint32_t now);
  bool angle(char axis, float degrees, uint32_t now);
  bool raw(char axis, int command, uint32_t now);
  bool track(float pitch, float yaw, uint32_t now);
  void holdTrack(uint32_t now);
  uint32_t maxPwmUs() const { return maxPwmUs_; }
  uint32_t maxPitchPwmUs() const { return maxPitchPwmUs_; }
  uint32_t maxYawPwmUs() const { return maxYawPwmUs_; }
  void resetTiming() { maxPwmUs_ = maxPitchPwmUs_ = maxYawPwmUs_ = 0; }
  bool setBacklash(float degrees);
  float backlash() const { return backlashDeg_; }
  float targetPitch() const { return pitchDeg_; }
  float targetYaw() const { return yawDeg_; }
  float pitchCommand() const { return pitchTarget_; }
  float pitchOutput() const { return pitchOutput_; }
  float yawCommand() const { return yawTarget_; }

 private:
  void setPitch(int command, uint32_t now);
  void setYaw(int command);
  void write(int pin, int command);
  void emitPwm(uint32_t pitchDuty, uint32_t yawDuty);
  void applyTrack(uint32_t now);
  void resetTrack();
  uint32_t pitchDuty_ = 0, yawDuty_ = 0;
  uint32_t maxPwmUs_ = 0, maxPitchPwmUs_ = 0, maxYawPwmUs_ = 0;
  bool ready_ = false, approach_ = false, trackPitchRising_ = false, trackActive_ = false;
  float rampFrom_ = 0, rampTo_ = 0, appliedBacklash_ = 0;
  uint32_t rampStart_ = 0, lastTrackPwm_ = 0;
  float backlashDeg_ = Config::PitchTrackBacklashDeg;
  float pitchTarget_ = Config::PitchCenter, pitchOutput_ = Config::PitchCenter;
  float yawTarget_ = Config::YawCenter;
  float pitchDeg_ = 0, yawDeg_ = 0;
  uint32_t approachStart_ = 0;
};
