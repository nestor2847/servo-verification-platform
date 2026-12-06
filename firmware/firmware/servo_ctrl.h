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
  bool track(float pitch, float yaw);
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
  bool ready_ = false, approach_ = false, trackPitchRising_ = false;
  float backlashDeg_ = Config::PitchTrackBacklashDeg;
  float pitchTarget_ = Config::PitchCenter, pitchOutput_ = Config::PitchCenter;
  float yawTarget_ = Config::YawCenter;
  float pitchDeg_ = 0, yawDeg_ = 0;
  uint32_t approachStart_ = 0;
};
