#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// S2 Mini 與 Wire1 共用角度公式與去彈跳；讀取失敗不重用上一筆姿態。
class RemoteHand {
 public:
  bool begin(TwoWire& bus, int buttonPin) {
    bus_ = &bus;
    buttonPin_ = buttonPin;
    filtered_ = false;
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
      return false;
    }
    const float ax = word(bytes), ay = word(bytes + 2), az = word(bytes + 4);
    const float pitch = -atan2f(ax, -az) * RAD_TO_DEG;
    const float roll = atan2f(ay, -az) * RAD_TO_DEG;
    if (!filtered_) {
      pitch_ = pitch;
      roll_ = roll;
      filtered_ = true;
    } else {
      const float gain = 1 - expf(-float(now - last_) / 150.0f);
      pitch_ += gain * remainderf(pitch - pitch_, 360);
      roll_ += gain * remainderf(roll - roll_, 360);
    }
    last_ = now;
    return true;
  }

  float pitch() const { return pitch_; }
  float roll() const { return roll_; }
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
  uint32_t changed_ = 0, last_ = 0;
  bool rawButton_ = false, button_ = false, filtered_ = false;
  float pitch_ = 0, roll_ = 0;
};
