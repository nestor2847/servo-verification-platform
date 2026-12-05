#include "imu_mpu6050.h"
#include <Wire.h>
using namespace Config;

static bool readRegs(uint8_t reg, uint8_t* out, size_t count) {
  Wire.beginTransmission(ImuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ImuAddress, count, true) != count) return false;
  for (size_t i = 0; i < count; ++i) out[i] = Wire.read();
  return true;
}

static bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static int16_t readWord(const uint8_t* bytes) {
  return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}

bool ImuMpu6050::startBus() {
  if (!Wire.begin(SdaPin, SclPin, I2cHz)) return false;
  Wire.setTimeOut(I2cTimeoutMs);
  return true;
}

bool ImuMpu6050::init() {
  id_ = 0;
  if (!readRegs(0x75, &id_, 1) || (id_ != 0x68 && id_ != 0x70)) return false;
  // 固定為 ±1000°/s 與 ±2 g，確保濾波的陀螺儀比例和輸出單位一致。
  if (!writeReg(0x6B, 0x00) || !writeReg(0x1A, 0x03) ||
      !writeReg(0x1B, 0x10) || !writeReg(0x1C, 0x00)) return false;
  // 0x1D 在 MPU6500 是 ACCEL_CONFIG2；MPU6050 的加速度 DLPF 由 0x1A 控制。
  return id_ != 0x70 || writeReg(0x1D, 0x03);
}

void ImuMpu6050::recoverBus() {
  Wire.end();
  // 開漏方式釋放高電位，避免在從裝置拉低時強推高電位。
  pinMode(SdaPin, INPUT_PULLUP);
  pinMode(SclPin, OUTPUT_OPEN_DRAIN);
  digitalWrite(SclPin, HIGH);
  for (int i = 0; i < 9; ++i) {
    digitalWrite(SclPin, LOW);
    delayMicroseconds(5);
    digitalWrite(SclPin, HIGH);
    delayMicroseconds(5);
  }
  startBus();
  retrySince_ = millis();
}

bool ImuMpu6050::begin(uint32_t now) {
  ready_ = startBus() && init();
  retrySince_ = now;
  return ready_;
}

ImuMpu6050::Result ImuMpu6050::poll(uint32_t now, ImuSample& sample) {
  if (!ready_) {
    if (now - retrySince_ < RetryMs) return Result::Waiting;
    retrySince_ = now;
    if (!startBus() || !init()) return Result::Waiting;
    ready_ = true;
    failures_ = 0;
    return Result::Recovered;
  }
  uint8_t bytes[14];
  if (!readRegs(0x3B, bytes, sizeof(bytes))) {
    if (++failures_ < MaxReadFailures) return Result::Waiting;
    ready_ = false;
    return Result::Fault;
  }
  failures_ = 0;
  sample = {readWord(bytes), readWord(bytes + 2), readWord(bytes + 4),
            readWord(bytes + 8), readWord(bytes + 10), readWord(bytes + 12)};
  return Result::Sample;
}
