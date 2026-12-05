// gimbal_imu_test.ino
// 雙軸伺服 + MPU6050 合併測試（ESP32 Arduino core 3.x）
// 目的：讓伺服停在指定角度，同時看 MPU6050 讀值有沒有跟著變。
//
// Serial Monitor 設定：115200，結尾選「New Line」
// 指令：
//   HOME        兩軸回中心
//   P 角度      Pitch 轉到指定角度，例如 P 80
//   Y 角度      Yaw 轉到指定角度，例如 Y 95
//   STATUS      顯示目前角度與校正值
//   ZERO        重新做零點校正（請先 HOME、等 2 秒、不要碰雲台）
//
// 輸出每 100 ms 一行：
//   cmdP,cmdY,ax,ay,az,gx,gy,gz,pitchDeg,pitchRel
// gx/gy/gz 已扣掉零點偏移（gyro bias）。
// pitchDeg：用加速度計算的傾角（HOME 時模組接近水平、晶片朝下）。
// pitchRel：pitchDeg − pitch0，也就是「相對於 HOME 轉了幾度」。

#include <Wire.h>
#include <math.h>

// ---------- 硬體設定 ----------
constexpr int PIN_YAW = 18;
constexpr int PIN_PITCH = 19;
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;

constexpr int CENTER_YAW = 90;   // 指令上的中心（正前方）
// Yaw 偏移：重新安裝底座後，伺服實際要轉到 115 才是正前方。
// 指令值 + YAW_OFFSET = 送給伺服的值，所以指令 90 → 伺服 115。
constexpr int YAW_OFFSET = 25;
constexpr int CENTER_PITCH = 90;

// 安全行程
// 指令範圍：兩軸都是 0～180，中心 90。
// 注意：指令每 1° 實際只轉約 0.52°，所以 0～180 實際約 ±45°，不是 ±90°。
constexpr int YAW_MIN = 0, YAW_MAX = 180;      // 伺服實際 25～205
constexpr int PITCH_MIN = 0, PITCH_MAX = 180;  // 0～30 不在線性區，精度較差

// PWM：50 Hz、16-bit。沿用 12/2 的對應（1000~2000 us → 0~180°），
// 這樣 Pitch 90／Yaw 115 的中心校正值才會一致。
constexpr uint32_t PWM_FREQ = 50;
constexpr uint8_t PWM_BITS = 16;
constexpr uint32_t PULSE_MIN_US = 1000;
constexpr uint32_t PULSE_MAX_US = 2000;
constexpr uint32_t PERIOD_US = 1000000 / PWM_FREQ;  // 20000 us

// ---------- MPU6050 ----------
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t REG_WHO_AM_I = 0x75;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_DATA_START = 0x3B;
constexpr uint32_t PRINT_INTERVAL_MS = 500;  // 輸出間隔（ms），測試時放慢方便閱讀

constexpr int ZERO_SAMPLES = 200;          // 零點校正取樣數
constexpr uint32_t ZERO_SAMPLE_MS = 5;      // 每筆間隔（共約 1 秒）

int cmdYaw = CENTER_YAW;
int cmdPitch = CENTER_PITCH;
bool imuOk = false;

// 零點校正結果
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float pitch0 = 0;
bool zeroed = false;
uint32_t lastPrintMs = 0;
String lineBuf;

// ---------- 伺服 ----------
void writeServo(int pin, int angle) {
  // 角度 → 脈寬 → duty（16-bit 解析度的計數值）
  // 伺服值可能超過 180（Yaw 加上偏移後最大 205），用 int 計算再限制脈寬
  int32_t pulse = (int32_t)PULSE_MIN_US + (int32_t)angle * (int32_t)(PULSE_MAX_US - PULSE_MIN_US) / 180;
  // 安全限制：SG90／MG90S 可接受約 500～2500 us，超出就截斷
  if (pulse < 500) pulse = 500;
  if (pulse > 2400) pulse = 2400;
  const uint32_t pulseUs = (uint32_t)pulse;
  const uint32_t duty = pulseUs * ((1UL << PWM_BITS) - 1) / PERIOD_US;
  ledcWrite(pin, duty);
}

// 單向趨近：往下時先多轉 PITCH_OVERSHOOT 度，再從下方回到目標。
// 這樣支架永遠停在機構間隙的同一側，消除遲滯。
constexpr int PITCH_OVERSHOOT = 20;
constexpr int PITCH_OVERSHOOT_FLOOR = 0;       // 多轉時最低到 0
constexpr uint32_t OVERSHOOT_WAIT_MS = 500;

bool setPitch(int angle) {
  if (angle < PITCH_MIN || angle > PITCH_MAX) {
    Serial.printf("ERR RANGE P %d (allowed %d~%d)\n", angle, PITCH_MIN, PITCH_MAX);
    return false;
  }
  if (angle < cmdPitch) {
    const int below = max(angle - PITCH_OVERSHOOT, PITCH_OVERSHOOT_FLOOR);
    writeServo(PIN_PITCH, below);
    delay(OVERSHOOT_WAIT_MS);  // 測試程式先用簡單的等待
  }
  cmdPitch = angle;
  writeServo(PIN_PITCH, cmdPitch);
  Serial.printf("OK P %d\n", cmdPitch);
  return true;
}

bool setYaw(int angle) {
  if (angle < YAW_MIN || angle > YAW_MAX) {
    Serial.printf("ERR RANGE Y %d (allowed %d~%d)\n", angle, YAW_MIN, YAW_MAX);
    return false;
  }
  cmdYaw = angle;
  writeServo(PIN_YAW, cmdYaw + YAW_OFFSET);  // 指令值加上偏移才送給伺服
  Serial.printf("OK Y %d\n", cmdYaw);
  return true;
}

// ---------- I2C ----------
bool readRegs(uint8_t reg, uint8_t *data, size_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  const uint8_t st = Wire.endTransmission(false);
  if (st != 0) {
    Serial.printf("ERR IMU read reg=0x%02X endTransmission=%u\n", reg, st);
    return false;
  }
  const size_t got = Wire.requestFrom(MPU_ADDR, len, true);
  if (got != len) {
    Serial.printf("ERR IMU read reg=0x%02X got=%u\n", reg, (unsigned)got);
    return false;
  }
  for (size_t i = 0; i < len; ++i) data[i] = Wire.read();
  return true;
}

bool initImu() {
  uint8_t id = 0;
  if (!readRegs(REG_WHO_AM_I, &id, 1)) return false;

  // 白名單：0x68 = MPU6050，0x70 = MPU6500 相容晶片（本專題實測的模組）
  if (id == 0x68) {
    Serial.println("IMU WHO_AM_I=0x68 (MPU6050)");
  } else if (id == 0x70) {
    Serial.println("IMU WHO_AM_I=0x70 (MPU6500-compatible)");
  } else {
    Serial.printf("ERR IMU unknown WHO_AM_I=0x%02X\n", id);
    return false;
  }

  // 喚醒晶片（預設是睡眠模式）
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  const uint8_t st = Wire.endTransmission();
  if (st != 0) {
    Serial.printf("ERR IMU wake endTransmission=%u\n", st);
    return false;
  }
  return true;
}

int16_t toInt16(const uint8_t *b) {
  return (int16_t)((uint16_t(b[0]) << 8) | b[1]);
}

// 用加速度計算 Pitch：HOME 時重力在 −Z，Pitch 點頭時重力分到 X
float accelPitchDeg(float ax, float az) {
  return atan2f(ax, -az) * 180.0f / PI;
}

// 零點校正：雲台靜止在 HOME 時取平均
// - 陀螺儀：平均值就是偏移量，之後每筆都扣掉
// - 加速度計：不扣偏移（否則會連重力一起扣掉），只記下 HOME 的傾角 pitch0
bool runZeroCalibration() {
  if (!imuOk) {
    Serial.println("ERR ZERO IMU not ready");
    return false;
  }
  Serial.println("ZERO start, keep still...");

  double sumAx = 0, sumAz = 0, sumGx = 0, sumGy = 0, sumGz = 0;
  int good = 0;
  uint8_t d[14];

  for (int i = 0; i < ZERO_SAMPLES; ++i) {
    if (readRegs(REG_DATA_START, d, sizeof(d))) {
      sumAx += toInt16(d);
      sumAz += toInt16(d + 4);
      sumGx += toInt16(d + 8);
      sumGy += toInt16(d + 10);
      sumGz += toInt16(d + 12);
      ++good;
    }
    delay(ZERO_SAMPLE_MS);  // 校正期間短暫阻塞，測試程式可以接受
  }

  // 至少 90% 的讀取成功才採用結果
  if (good < ZERO_SAMPLES * 9 / 10) {
    Serial.printf("ERR ZERO only %d/%d samples\n", good, ZERO_SAMPLES);
    return false;
  }

  gyroBiasX = sumGx / good;
  gyroBiasY = sumGy / good;
  gyroBiasZ = sumGz / good;
  pitch0 = accelPitchDeg(sumAx / good, sumAz / good);
  zeroed = true;

  Serial.printf("OK ZERO n=%d gyroBias=%.1f,%.1f,%.1f pitch0=%.2f\n",
                good, gyroBiasX, gyroBiasY, gyroBiasZ, pitch0);
  return true;
}

// ---------- 指令 ----------
void handleCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "HOME") {
    setYaw(CENTER_YAW);
    setPitch(CENTER_PITCH);
  } else if (cmd == "STATUS") {
    Serial.printf("STATUS P=%d Y=%d IMU=%s ZERO=%s pitch0=%.2f gyroBias=%.1f,%.1f,%.1f\n",
                  cmdPitch, cmdYaw, imuOk ? "OK" : "ERR", zeroed ? "YES" : "NO",
                  pitch0, gyroBiasX, gyroBiasY, gyroBiasZ);
  } else if (cmd == "ZERO") {
    if (cmdPitch != CENTER_PITCH || cmdYaw != CENTER_YAW) {
      Serial.println("ERR ZERO not at HOME, send HOME first");
    } else {
      runZeroCalibration();
    }
  } else if (cmd.startsWith("P ")) {
    setPitch(cmd.substring(2).toInt());
  } else if (cmd.startsWith("Y ")) {
    setYaw(cmd.substring(2).toInt());
  } else {
    Serial.printf("ERR UNKNOWN %s\n", cmd.c_str());
  }
}

void pollSerial() {
  // 非阻塞讀取：一次讀一個字元，遇到換行才處理
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(lineBuf);
      lineBuf = "";
    } else if (lineBuf.length() < 32) {
      lineBuf += c;
    }
  }
}

// ---------- 主程式 ----------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("gimbal_imu_test start");

  ledcAttach(PIN_YAW, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_PITCH, PWM_FREQ, PWM_BITS);
  setYaw(CENTER_YAW);
  // 開機也從下方趨近 HOME，讓零點校正時支架停在間隙的固定一側
  writeServo(PIN_PITCH, CENTER_PITCH - PITCH_OVERSHOOT);
  delay(OVERSHOOT_WAIT_MS);
  setPitch(CENTER_PITCH);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);  // 避免匯流排異常時卡住
  imuOk = initImu();

  // 開機時伺服已在 HOME，等它停穩再做零點校正
  delay(2000);
  runZeroCalibration();

  Serial.println("cmdP,cmdY,ax,ay,az,gx,gy,gz,pitchDeg,pitchRel");
}

void loop() {
  pollSerial();

  const uint32_t now = millis();
  if (now - lastPrintMs < PRINT_INTERVAL_MS) return;
  lastPrintMs = now;

  if (!imuOk) {
    // 每次週期重試初始化，接線修好後會自動恢復
    imuOk = initImu();
    return;
  }

  uint8_t d[14];
  if (!readRegs(REG_DATA_START, d, sizeof(d))) {
    imuOk = false;
    return;
  }

  const int16_t ax = toInt16(d), ay = toInt16(d + 2), az = toInt16(d + 4);

  // 陀螺儀扣掉零點偏移
  const int gx = (int)lroundf(toInt16(d + 8) - gyroBiasX);
  const int gy = (int)lroundf(toInt16(d + 10) - gyroBiasY);
  const int gz = (int)lroundf(toInt16(d + 12) - gyroBiasZ);

  const float pitchDeg = accelPitchDeg(ax, az);
  const float pitchRel = pitchDeg - pitch0;

  Serial.printf("%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f\n",
                cmdPitch, cmdYaw, ax, ay, az, gx, gy, gz, pitchDeg, pitchRel);
}
