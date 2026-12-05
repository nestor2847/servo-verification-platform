#include <Wire.h>

constexpr uint8_t kAddressLow = 0x68;
constexpr uint8_t kAddressHigh = 0x69;
constexpr uint8_t kWhoAmI = 0x75;
constexpr uint8_t kPowerMgmt1 = 0x6B;
constexpr uint8_t kDataStart = 0x3B;
constexpr size_t kDataSize = 14;
constexpr uint32_t kIntervalMs = 100;

uint8_t mpuAddress = kAddressLow;
bool awake = false;
uint32_t lastAttemptMs = 0;

void scanI2C() {
  bool foundLow = false;
  bool foundHigh = false;
  uint8_t foundCount = 0;

  Serial.println("I2C scan start");

  // 掃描所有位址，只印出有回應（ACK）的裝置。
  for (uint8_t address = 0x01; address <= 0x7F; ++address) {
    Wire.beginTransmission(address);
    const uint8_t status = Wire.endTransmission();
    if (status == 0) {
      Serial.printf("I2C ACK 0x%02X\n", unsigned(address));
      foundLow |= address == kAddressLow;
      foundHigh |= address == kAddressHigh;
      ++foundCount;
    }
  }

  Serial.printf("I2C scan done, found %u device(s)\n", unsigned(foundCount));

  // 只有 0x69 回應時切換位址，其餘情況從 0x68 嘗試。
  if (!foundLow && foundHigh) {
    mpuAddress = kAddressHigh;
  }
  Serial.printf("MPU6050 address=0x%02X\n", unsigned(mpuAddress));
}

bool readRegisters(uint8_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);

  // 設定起始暫存器後，以重複起始條件接續讀取。
  const uint8_t status = Wire.endTransmission(false);
  if (status != 0) {
    Serial.printf("I2C read reg=0x%02X endTransmission=%u\n",
                  unsigned(reg), unsigned(status));
    return false;
  }

  const size_t received = Wire.requestFrom(mpuAddress, length, true);
  if (received != length) {
    Serial.printf("I2C read reg=0x%02X requestFrom=%u expected=%u\n",
                  unsigned(reg), unsigned(received), unsigned(length));
    return false;
  }

  for (size_t i = 0; i < length; ++i) {
    const int value = Wire.read();
    if (value < 0) {
      Serial.printf("I2C read reg=0x%02X Wire.read=%d\n",
                    unsigned(reg), value);
      return false;
    }
    data[i] = static_cast<uint8_t>(value);
  }
  return true;
}

bool wakeMPU6050() {
  uint8_t id;
  if (readRegisters(kWhoAmI, &id, 1)) {
    // 照印實際讀到的識別值，任何值都繼續執行喚醒。
    Serial.printf("WHO_AM_I=0x%02X\n", unsigned(id));
  }

  Wire.beginTransmission(mpuAddress);
  Wire.write(kPowerMgmt1);
  Wire.write(uint8_t{0x00});
  const uint8_t status = Wire.endTransmission();
  if (status != 0) {
    Serial.printf("I2C wake reg=0x6B endTransmission=%u\n", unsigned(status));
  }
  return status == 0;
}

int16_t decodeInt16(const uint8_t *bytes) {
  // 高位元組在前，將二補數明確轉成有號 16 位元值。
  const uint16_t raw = (uint16_t(bytes[0]) << 8) | bytes[1];
  const int32_t value = raw < 0x8000 ? int32_t(raw) : int32_t(raw) - 65536;
  return static_cast<int16_t>(value);
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  static bool busReady = false;
  const uint32_t now = millis();

  // 使用無號時間差，讓 millis() 溢位後仍能正確計時。
  if (now - lastAttemptMs < kIntervalMs) {
    delay(1);
    return;
  }
  lastAttemptMs = now;

  if (!busReady) {
    if (!Wire.begin(21, 22)) {
      Serial.println("I2C Wire.begin=0");
      return;
    }
    if (!Wire.setClock(100000)) {
      Serial.println("I2C Wire.setClock=0");
      return;
    }

    // 限制 I2C 等待時間，避免匯流排異常時長時間停在單次操作。
    Wire.setTimeOut(50);
    busReady = true;
    scanI2C();
  }

  if (!awake) {
    // 喚醒失敗時下個週期重試，成功後等一個週期再開始讀取。
    awake = wakeMPU6050();
    lastAttemptMs = millis();
    return;
  }

  uint8_t data[kDataSize];
  if (!readRegisters(kDataStart, data, sizeof(data))) {
    return;
  }

  // 位移 6、7 是溫度資料，輸出時跳過這兩個位元組。
  // 輸出順序：ax,ay,az,gx,gy,gz（原始值）
  Serial.printf("%d,%d,%d,%d,%d,%d\n",
                decodeInt16(data), decodeInt16(data + 2), decodeInt16(data + 4),
                decodeInt16(data + 8), decodeInt16(data + 10), decodeInt16(data + 12));
}
