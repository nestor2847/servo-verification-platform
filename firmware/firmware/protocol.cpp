#include "protocol.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

void Protocol::poll(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude) {
  // 每次只處理有限字元，避免串列資料淹沒取樣；過長行整行丟棄。
  for (unsigned i = 0; i < 64 && Serial.available(); ++i) {
    const int c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (discard_) Serial.println("ERR UNKNOWN");
      else if (length_) {
        line_[length_] = '\0';
        command(now, servo, imu, attitude);
      }
      length_ = 0;
      discard_ = false;
    } else if (!discard_) {
      if (length_ == sizeof(line_) - 1 || (c < 32 && c != '\t') || c > 126) discard_ = true;
      else line_[length_++] = static_cast<char>(toupper(c));
    }
  }
}

void Protocol::command(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude) {
  char* state = nullptr;
  const char* verb = strtok_r(line_, " \t", &state);
  const char* arg = strtok_r(nullptr, " \t", &state);
  const char* value = strtok_r(nullptr, " \t", &state);
  const char* extra = strtok_r(nullptr, " \t", &state);
  if (!verb) return;

  if (!arg && strcmp(verb, "STATUS") == 0) {
    Serial.printf("OK STATUS P=%.2f Y=%.2f SERVO_P=%d OUT_P=%d SERVO_Y=%d IMU=%s WHO_AM_I=0x%02X ZERO=%s pitch0=%.2f roll0=%.2f gyroBias=%.2f,%.2f,%.2f\n",
                  servo.targetPitch(), servo.targetYaw(), servo.pitchCommand(), servo.pitchOutput(),
                  servo.yawCommand(), imu.ready() ? "OK" : "ERR", unsigned(imu.whoAmI()),
                  attitude.busy() ? "BUSY" : attitude.zeroed() ? "YES" : "NO",
                  attitude.pitch0(), attitude.roll0(), attitude.biasX(), attitude.biasY(), attitude.biasZ());
    return;
  }
  if (!arg && strcmp(verb, "HOME") == 0) {
    if (!servo.ready()) Serial.println("ERR SERVO");
    else {
      servo.home(now);
      Serial.println("OK HOME");
    }
    return;
  }
  if (!arg && strcmp(verb, "ZERO") == 0) {
    if (!servo.atHome()) Serial.println("ERR ZERO not at HOME");
    else if (!imu.ready()) Serial.println("ERR IMU");
    else if (attitude.busy()) Serial.println("ERR ZERO busy");
    else {
      attitude.requestZero();
      Serial.println("OK ZERO START");
    }
    return;
  }
  if (arg && !value && strcmp(verb, "STREAM") == 0) {
    if (strcmp(arg, "ON") == 0 || strcmp(arg, "OFF") == 0) {
      stream_ = strcmp(arg, "ON") == 0;
      Serial.printf("OK STREAM %s\n", arg);
      return;
    }
  }
  const bool raw = strcmp(verb, "RAW") == 0;
  if ((raw || strcmp(verb, "ANGLE") == 0) && arg && value && !extra &&
      (arg[0] == 'P' || arg[0] == 'Y') && arg[1] == '\0') {
    char* end = nullptr;
    errno = 0;
    const float number = raw ? static_cast<float>(strtol(value, &end, 10)) : strtof(value, &end);
    if (errno || end == value || *end || !isfinite(number) ||
        (raw && (number < Config::RawMin || number > Config::RawMax))) {
      Serial.println("ERR RANGE");
    } else if (!servo.ready()) {
      Serial.println("ERR SERVO");
    } else if (!imu.ready()) {
      Serial.println("ERR IMU");
    } else if (attitude.busy()) {
      Serial.println("ERR ZERO busy");
    } else {
      const bool ok = raw ? servo.raw(arg[0], int(number), now) : servo.angle(arg[0], number, now);
      if (ok) Serial.printf("OK %s %c %.2f\n", verb, arg[0], number);
      else Serial.println("ERR RANGE");
    }
    return;
  }
  Serial.println("ERR UNKNOWN");
}

void Protocol::sample(uint32_t now, const ImuSample& s, const ServoCtrl& servo, const Attitude& a) {
  if (!stream_) return;
  Serial.printf("$D,%lu,%lu,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                static_cast<unsigned long>(sequence_++), static_cast<unsigned long>(now),
                servo.targetPitch(), servo.targetYaw(), s.ax, s.ay, s.az,
                s.gx - a.biasX(), s.gy - a.biasY(), s.gz - a.biasZ(), a.roll(), a.pitch());
}
