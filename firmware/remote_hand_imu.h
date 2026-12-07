#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "remote_hand_math.h"
#include "remote_hand_math_test.h"

struct RemoteHandReading {
  uint32_t stamp = 0;
  int16_t ax = 0, ay = 0, az = 0;
  RemoteHandMath::Angles raw{}, filtered{};
  bool available = false, valid = false;
};

inline void printRemoteHandRaw(Print& serial, const RemoteHandReading& reading) {
  if (!reading.available) {
    serial.println("RAW SENSOR=UNAVAILABLE");
    return;
  }
  serial.printf("RAW MS=%lu AX=%d AY=%d AZ=%d RAW_P=%.2f RAW_R=%.2f P=%.2f R=%.2f SENSOR_OK=%u\n",
                (unsigned long)reading.stamp, reading.ax, reading.ay, reading.az,
                reading.raw.pitch, reading.raw.roll, reading.filtered.pitch, reading.filtered.roll,
                unsigned(reading.valid));
}

// S2 Mini 與 Wire1 共用角度公式與去彈跳；讀取失敗不重用上一筆姿態。
class RemoteHand {
 public:
  bool begin(TwoWire& bus, int buttonPin) {
    bus_ = &bus;
    buttonPin_ = buttonPin;
    filtered_ = false;
    reading_ = {};
    pinMode(buttonPin_, INPUT_PULLUP);
    changed_ = millis();
    rawButton_ = digitalRead(buttonPin_) == LOW;
    button_ = false;  // 開機的 LOW 也必須等滿去彈跳時間。
    uint8_t id;
    if (!read(0x75, &id, 1) || (id != 0x68 && id != 0x70)) return false;
    bus_->beginTransmission(0x68);
    bus_->write(0x6B);
    bus_->write(0);
    return bus_->endTransmission() == 0;
  }

  bool sample(uint32_t now) {
    const bool pressed = digitalRead(buttonPin_) == LOW;
    if (pressed != rawButton_) {
      rawButton_ = pressed;
      changed_ = now;
    }
    if (now - changed_ >= 20) button_ = rawButton_;
    uint8_t bytes[6];
    if (!read(0x3B, bytes, sizeof(bytes))) {
      filtered_ = false;
      reading_ = {};
      return false;
    }
    reading_.ax = word(bytes);
    reading_.ay = word(bytes + 2);
    reading_.az = word(bytes + 4);
    reading_.raw = RemoteHandMath::mount(
        RemoteHandMath::anglesFromAccel(reading_.ax, reading_.ay, reading_.az));
    // 同一筆資料更新濾波與 RAW 診斷。未濾波角度越界時立即判定無效。
    reading_.filtered = filtered_
        ? RemoteHandMath::filter(reading_.filtered, reading_.raw, float(now - reading_.stamp))
        : reading_.raw;
    reading_.stamp = now;
    reading_.available = true;
    reading_.valid = RemoteHandMath::inRange(reading_.raw) && RemoteHandMath::inRange(reading_.filtered);
    filtered_ = reading_.valid;
    return true;
  }

  const RemoteHandReading& reading() const { return reading_; }
  bool button() const { return button_; }

 private:
  static int16_t word(const uint8_t* p) { return int16_t((uint16_t(p[0]) << 8) | p[1]); }
  bool read(uint8_t reg, uint8_t* bytes, size_t size) {
    bus_->beginTransmission(0x68);
    bus_->write(reg);
    if (bus_->endTransmission(false) || bus_->requestFrom(uint8_t(0x68), size, true) != size) return false;
    for (size_t i = 0; i < size; ++i) bytes[i] = bus_->read();
    return true;
  }

  TwoWire* bus_ = nullptr;
  int buttonPin_ = -1;
  uint32_t changed_ = 0;
  bool rawButton_ = false, button_ = false, filtered_ = false;
  RemoteHandReading reading_{};
};
