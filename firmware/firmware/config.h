#pragma once
#include <Arduino.h>

namespace Config {
constexpr int YawPin = 18, PitchPin = 19, SdaPin = 21, SclPin = 22;
constexpr int PitchCenter = 90, YawCenter = 115;
constexpr int YAW_SIGN = -1, GYRO_PITCH_SIGN = -1, GYRO_ROLL_SIGN = 1;
constexpr float PitchDegPerCmd = 0.52f, YawDegPerCmd = 0.48f;
constexpr float PitchTrackBacklashDeg = 8.0f, PitchTrackBacklashMaxDeg = 15.0f;
constexpr uint32_t PitchTrackRampMs = 300;
constexpr float PitchMin = -40, PitchMax = 30, YawMin = -40, YawMax = 40;
constexpr int RawMin = 0, RawMax = 180;
constexpr int Overshoot = 20;
constexpr uint32_t OvershootMs = 500, SettleMs = 2000, TrackTimeoutMs = 500;
constexpr uint32_t PwmHz = 50, PwmPeriodUs = 1000000UL / PwmHz;
constexpr uint8_t PwmBits = 16;
constexpr int MapMinUs = 1000, MapMaxUs = 2000, SafeMinUs = 500, SafeMaxUs = 2400;
constexpr uint32_t SampleUs = 10000, RetryMs = 1000, Baud = 921600;
constexpr uint8_t ImuAddress = 0x68, MaxReadFailures = 5;
constexpr uint32_t I2cHz = 100000;
constexpr uint16_t I2cTimeoutMs = 50, ZeroSamples = 200;
constexpr float GyroCountsPerDps = 32.8f, TauSeconds = 0.2f;
}
