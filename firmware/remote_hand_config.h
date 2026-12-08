#pragma once
#include <stdint.h>

namespace RemoteHandMath {
// 同一塊 GY-521 由 S2 Mini 或 Wire1 讀取，手持安裝及判斷參數共用。
constexpr bool REMOTE_SWAP_AXES = true;
constexpr float REMOTE_DYNAMIC_G_TOL = 0.25f;
constexpr uint32_t REMOTE_DYNAMIC_HOLD_MS = 300;
constexpr uint32_t REMOTE_OUT_OF_RANGE_MS = 200;
constexpr float AccelCountsPerG = 16384.0f;  // MPU6050 ±2 g。
}
