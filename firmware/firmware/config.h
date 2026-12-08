#pragma once
#include <Arduino.h>

#ifndef ENABLE_REMOTE
#define ENABLE_REMOTE 1
#endif
#if ENABLE_REMOTE
#include "../remote_packet.h"
#endif

namespace Config {
constexpr bool EnableRemote = ENABLE_REMOTE;
#if ENABLE_REMOTE
constexpr uint8_t REMOTE_CHANNEL = RemoteWire::Channel;
constexpr uint16_t RemoteMaxSeqAdvance = 1000;  // 更大的序號差視為遙控器重開。
constexpr uint8_t REMOTE_PEER_MAC[6] = {};  // 全零：鎖定第一個合法來源。
constexpr int REMOTE_PITCH_SIGN = 1, REMOTE_ROLL_SIGN = 1;
#endif
constexpr int YawPin = 18, PitchPin = 19, SdaPin = 21, SclPin = 22;
constexpr int PitchCenter = 90, YawCenter = 115;
constexpr int YAW_SIGN = -1, GYRO_PITCH_SIGN = -1, GYRO_ROLL_SIGN = 1;
constexpr float PitchDegPerCmd = 0.52f, YawDegPerCmd = 0.48f;
constexpr float PitchTrackBacklashDeg = 8.0f, PitchTrackBacklashMaxDeg = 15.0f;
constexpr uint32_t PitchTrackRampMs = 300;
constexpr float PitchMin = -40, PitchMax = 30, YawMin = -40, YawMax = 40;
constexpr int RawMin = 0, RawMax = 180;
// autotest 預定位 ANGLE P 30 的單向趨近已實測使用 cmd 12。
constexpr float PitchTrackCmdMin = 12.0f;
// 低頭端保留 -40° 對應的原輸出上限，補償不會往低頭方向加大行程。
constexpr float PitchTrackCmdMax = PitchCenter - PitchMin / PitchDegPerCmd;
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
