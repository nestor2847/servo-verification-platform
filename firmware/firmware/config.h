#pragma once
#include <Arduino.h>

#ifndef ENABLE_PET
#define ENABLE_PET 1
#endif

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
// 2026-12-09 autotest：低頭係數 0.485 時 FAIL，-10° 量到 -11.1°（過度修正約 1°），
// -20° 有一筆未在 3 秒內穩定。0°／+10° 較前一天偏移約 -0.4～-0.5°，
// 組裝與歸零的日間變動約 0.5°，與待修正的 1° 偏差同量級。
// 單次量測不足以支持改係數，低頭恢復 0.52，保留正負角度的獨立設定。
constexpr float PitchDegPerCmdUp = 0.52f, PitchDegPerCmdDown = 0.52f;
constexpr float YawDegPerCmd = 0.48f;
// 2026-12-08 flight：補償 8° 時抬頭多衝約 6°、RMSE 2.563°；
// 補償 2° 時抬頭多衝消失，RMSE 降至 0.902°。
constexpr float PitchTrackBacklashDeg = 2.0f, PitchTrackBacklashMaxDeg = 15.0f;
constexpr uint32_t PitchTrackRampMs = 300;
constexpr float PitchMin = -40, PitchMax = 30, YawMin = -40, YawMax = 40;
// TRACK／遙控專用；超過 ANGLE 的 +30° 校正上限只供展示。
constexpr float PitchTrackMax = 70;
constexpr int PitchRawMin = -45, YawRawMin = 0, RawMax = 180;
constexpr int rawMinForAxis(char axis) { return axis == 'P' ? PitchRawMin : YawRawMin; }
// RAW P -45 在桌面測試已確認可到展示姿勢。
constexpr float PitchTrackCmdMin = -45.0f;
// 以低頭係數換算 -40° 對應的伺服命令上限。
constexpr float PitchTrackCmdMax = PitchCenter - PitchMin / PitchDegPerCmdDown;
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
