#pragma once
#include "remote_hand_math.h"

namespace RemoteHandMath {
constexpr bool dynamicAcceleration(float ax, float ay, float az) {
  const float magnitude = __builtin_sqrtf(ax * ax + ay * ay + az * az) / AccelCountsPerG;
  return magnitude < 1.0f - REMOTE_DYNAMIC_G_TOL || magnitude > 1.0f + REMOTE_DYNAMIC_G_TOL;
}

struct HandFilter {
  Angles filtered{}, output{};
  uint32_t lastSample = 0, dynamicSince = 0, outsideSince = 0;
  bool ready = false, dynamic = false, outside = false, valid = false;

  constexpr bool rangeExpired(uint32_t now) const {
    return outside && now - outsideSince >= REMOTE_OUT_OF_RANGE_MS;
  }

  constexpr void update(Angles raw, bool isDynamic, uint32_t now) {
    const uint32_t dt = now - lastSample;
    lastSample = now;
    if (isDynamic) {
      if (!dynamic) dynamicSince = now;
      dynamic = true;
      // 動態期間沿用可用輸出；缺少有效基準或已失效時不能恢復控制。
      if (now - dynamicSince > REMOTE_DYNAMIC_HOLD_MS || rangeExpired(now)) valid = false;
      return;
    }
    dynamic = false;
    filtered = ready ? filter(filtered, raw, float(dt)) : raw;
    ready = true;
    if (inRange(filtered)) {
      output = filtered;
      outside = false;
      valid = true;
    } else {
      if (!outside) outsideSince = now;
      outside = true;
      // 寬限期只保留最後一次範圍內輸出，不把越界角度交給主板控制。
      if (rangeExpired(now)) valid = false;
    }
  }
};

struct HandButton {
  uint32_t changed = 0, edges = 0, glitches = 0;
  bool raw = false, pressed = false;

  constexpr void update(bool level, uint32_t now) {
    if (level != raw) {
      if (raw != pressed) ++glitches;  // 上一次候選變化尚未穩定就反轉。
      raw = level;
      changed = now;
    }
    if (raw != pressed && now - changed >= 20) {
      pressed = raw;
      ++edges;
    }
  }
};
}
