#pragma once
#include "config.h"

class ServoCtrl {
 public:
  struct SlowPwmCalls {
    uint32_t over1Ms = 0, over5Ms = 0, over20Ms = 0;
  };

  struct WorstPwmCall {
    uint32_t elapsedUs = 0, oldDuty = 0, newDuty = 0;
    char axis = '-';
  };

  bool begin();
  bool ready() const { return ready_; }
  bool busy() const { return approach_; }
  bool atHome() const;
  void home();
  void update(uint32_t now);
  bool angle(char axis, float degrees);
  bool raw(char axis, int command);
  bool track(float pitch, float yaw, uint32_t now);
  void holdTrack(uint32_t now);
  uint32_t maxPwmUs() const { return maxPwmUs_; }
  uint32_t maxPitchPwmUs() const { return pitchPwm_.maxUs; }
  uint32_t maxYawPwmUs() const { return yawPwm_.maxUs; }
  uint32_t minPitchPwmGapUs() const { return pitchPwm_.minGapUs; }
  uint32_t minYawPwmGapUs() const { return yawPwm_.minGapUs; }
  uint32_t pitchPwmCalls() const { return pitchPwm_.calls; }
  uint32_t yawPwmCalls() const { return yawPwm_.calls; }
  const SlowPwmCalls& pitchSlowCalls() const { return pitchPwm_.slow; }
  const SlowPwmCalls& yawSlowCalls() const { return yawPwm_.slow; }
  const WorstPwmCall& worstPwmCall() const { return worstPwmCall_; }
  void resetTiming();
  bool setBacklash(float degrees);
  float backlash() const { return backlashDeg_; }
  float effectiveTrackBacklash() const { return effectiveTrackBacklash_; }
  float targetPitch() const { return pitchDeg_; }
  float targetYaw() const { return yawDeg_; }
  float pitchCommand() const { return pitchTarget_; }
  float pitchOutput() const { return pitchOutput_; }
  float yawCommand() const { return yawTarget_; }

 private:
  void setPitch(int command);
  void setYaw(int command);
  struct PwmChannel {
    uint32_t requested = 0, written = 0, lastCallUs = 0;
    uint32_t calls = 0, maxUs = 0, minGapUs = 0;
    SlowPwmCalls slow;
    bool hasCalled = false;
  };

  void flushChannel(int pin, PwmChannel& channel);
  void flushPwm();
  void discardTrackOutput();
  void applyTrack(uint32_t now);
  void resetTrack();
  PwmChannel pitchPwm_, yawPwm_;
  uint32_t maxPwmUs_ = 0;
  WorstPwmCall worstPwmCall_;
  float requestedPitchOutput_ = Config::PitchCenter;
  bool ready_ = false, approach_ = false, trackPitchRising_ = false, trackActive_ = false;
  float rampFrom_ = 0, rampTo_ = 0, appliedBacklash_ = 0, requestedBacklash_ = 0;
  float effectiveTrackBacklash_ = 0;
  uint32_t rampStart_ = 0, lastTrackCalcMs_ = 0;
  float backlashDeg_ = Config::PitchTrackBacklashDeg;
  float pitchTarget_ = Config::PitchCenter, pitchOutput_ = Config::PitchCenter;
  float yawTarget_ = Config::YawCenter;
  float pitchDeg_ = 0, yawDeg_ = 0;
  uint32_t approachStart_ = 0;
  bool approachApplied_ = false;
};
