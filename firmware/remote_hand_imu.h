#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "remote_hand_filter.h"
#include "remote_packet.h"
#include "remote_hand_math_test.h"

struct RemoteHandReading {
  uint32_t stamp = 0;
  int16_t ax = 0, ay = 0, az = 0;
  RemoteHandMath::Angles raw{}, filtered{}, output{};
  bool available = false, valid = false, dynamic = false;
};

inline void printRemoteHandRaw(Print& serial, const RemoteHandReading& reading) {
  if (!reading.available) {
    serial.println("RAW SENSOR=UNAVAILABLE");
    return;
  }
  serial.printf("RAW MS=%lu AX=%d AY=%d AZ=%d RAW_P=%.2f RAW_R=%.2f P=%.2f R=%.2f SENSOR_OK=%u DYNAMIC=%u\n",
                (unsigned long)reading.stamp, reading.ax, reading.ay, reading.az,
                reading.raw.pitch, reading.raw.roll, reading.filtered.pitch, reading.filtered.roll,
                unsigned(reading.valid), unsigned(reading.dynamic));
}

// S2 Mini 與 Wire1 共用角度公式與去彈跳；讀取失敗不重用上一筆姿態。
class RemoteHand {
 public:
  void beginButton(int pin) {
    buttonPin_ = pin;
    pinMode(pin, INPUT_PULLUP);
  }

  void sampleButton(uint32_t now) { button_.update(digitalRead(buttonPin_) == LOW, now); }

  bool begin(TwoWire& bus) {
    bus_ = &bus;
    filter_ = {};
    reading_ = {};
    uint8_t id;
    if (!read(0x75, &id, 1) || (id != 0x68 && id != 0x70)) return noteI2cFailure();
    bus_->beginTransmission(0x68);
    bus_->write(0x6B);
    bus_->write(0);
    if (bus_->endTransmission() != 0) return noteI2cFailure();

    // 明確設定 ±2 g，使加速度向量大小與共用設定的 LSB/g 一致。
    bus_->beginTransmission(0x68);
    bus_->write(0x1C);
    bus_->write(0);
    return bus_->endTransmission() == 0 || noteI2cFailure();
  }

  bool noteI2cFailure() {
    ++counters_.invalidI2c;
    filter_ = {};
    reading_ = {};
    return false;
  }

  bool sample(uint32_t now) {
    uint8_t bytes[6];
    if (!read(0x3B, bytes, sizeof(bytes))) return noteI2cFailure();
    reading_.ax = word(bytes);
    reading_.ay = word(bytes + 2);
    reading_.az = word(bytes + 4);
    reading_.raw = RemoteHandMath::mount(
        RemoteHandMath::anglesFromAccel(reading_.ax, reading_.ay, reading_.az));
    reading_.dynamic = RemoteHandMath::dynamicAcceleration(reading_.ax, reading_.ay, reading_.az);
    filter_.update(reading_.raw, reading_.dynamic, now);
    reading_.filtered = filter_.filtered;
    reading_.output = filter_.output;
    reading_.stamp = now;
    reading_.available = true;
    reading_.valid = filter_.valid;
    if (reading_.dynamic) ++counters_.dynamicHold;
    if (filter_.rangeExpired(now)) ++counters_.invalidRange;
    return true;
  }

  const RemoteHandReading& reading() const { return reading_; }
  const RemoteHandMath::HandButton& button() const { return button_; }
  const RemoteWire::SensorCounters& counters() const { return counters_; }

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
  RemoteHandMath::HandButton button_{};
  RemoteHandMath::HandFilter filter_{};
  RemoteWire::SensorCounters counters_{};
  RemoteHandReading reading_{};
};
