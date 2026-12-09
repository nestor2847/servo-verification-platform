#include "protocol.h"
#include "remote_input.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if ENABLE_PET
// 函式在 pet.h 定義，由 firmware.ino 包含。
namespace pet { bool command(const char* arg); }
#endif

void Protocol::recordSampleTiming(uint32_t slots, uint32_t imuUs) {
  skippedSlots_ += slots - 1;
  if (imuUs > maxImuUs_) maxImuUs_ = imuUs;
}

void Protocol::recordPollTiming(uint32_t elapsedUs) {
  if (timingReset_) {
    timingReset_ = false;  // 不將 TIMING RESET 自己的 UART 回覆算進新區間。
    return;
  }
  if (elapsedUs > maxPollUs_) maxPollUs_ = elapsedUs;
}

static bool trackNumber(const char* text, float& number) {
  char* end = nullptr;
  errno = 0;
  number = strtof(text, &end);
  return !errno && end != text && !*end && isfinite(number);
}

void Protocol::poll(uint32_t now, ServoCtrl& servo, const ImuMpu6050& imu, Attitude& attitude) {
  // IMU 故障由主程式回 HOME；串流停止則維持目前的 PWM。
  if (!imu.ready()) tracking_ = false;
  if (tracking_ && now - lastTrackMs_ > Config::TrackTimeoutMs) {
    tracking_ = false;
    servo.holdTrack(now);
    Serial.println("WARN TRACK TIMEOUT");
  }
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
#if ENABLE_REMOTE
  if (remoteInput.command(servo, verb, arg, value, extra)) {
    if (remoteInput.enabled()) tracking_ = false;
    return;
  }
#endif

#if ENABLE_PET
  if (strcmp(verb, "PET") == 0 && arg && !value) {
    if (pet::command(arg)) Serial.printf("OK PET %s\n", arg);
    else Serial.println("ERR PET");
    return;
  }
#endif

  if (strcmp(verb, "TIMING") == 0 && !value) {
    if (arg && strcmp(arg, "RESET") == 0) {
      maxTrackUs_ = maxPollUs_ = maxImuUs_ = maxFormatUs_ = maxTxUs_ = 0;
      skippedSlots_ = txDrops_ = 0;
      servo.resetTiming();
      timingReset_ = true;
      Serial.println("OK TIMING RESET");
      return;
    }
    if (!arg) {
      const auto& pitchSlow = servo.pitchSlowCalls();
      const auto& yawSlow = servo.yawSlowCalls();
      const auto& worst = servo.worstPwmCall();
      Serial.printf("OK TIMING TRACK_US=%lu POLL_US=%lu PWM_US=%lu PWM_P_US=%lu PWM_Y_US=%lu "
                    "IMU_US=%lu FMT_US=%lu TX_US=%lu SKIP=%lu TX_DROP=%lu "
                    "PWM_P_N=%lu PWM_Y_N=%lu PWM_P_MIN_US=%lu PWM_Y_MIN_US=%lu "
                    "PWM_P_GT1MS=%lu PWM_P_GT5MS=%lu PWM_P_GT20MS=%lu "
                    "PWM_Y_GT1MS=%lu PWM_Y_GT5MS=%lu PWM_Y_GT20MS=%lu "
                    "PWM_WORST_AXIS=%c PWM_WORST_US=%lu PWM_WORST_OLD=%lu PWM_WORST_NEW=%lu\n",
                    (unsigned long)maxTrackUs_, (unsigned long)maxPollUs_,
                    (unsigned long)servo.maxPwmUs(), (unsigned long)servo.maxPitchPwmUs(),
                    (unsigned long)servo.maxYawPwmUs(), (unsigned long)maxImuUs_,
                    (unsigned long)maxFormatUs_, (unsigned long)maxTxUs_,
                    (unsigned long)skippedSlots_, (unsigned long)txDrops_,
                    (unsigned long)servo.pitchPwmCalls(), (unsigned long)servo.yawPwmCalls(),
                    (unsigned long)servo.minPitchPwmGapUs(), (unsigned long)servo.minYawPwmGapUs(),
                    (unsigned long)pitchSlow.over1Ms, (unsigned long)pitchSlow.over5Ms,
                    (unsigned long)pitchSlow.over20Ms, (unsigned long)yawSlow.over1Ms,
                    (unsigned long)yawSlow.over5Ms, (unsigned long)yawSlow.over20Ms,
                    worst.axis, (unsigned long)worst.elapsedUs, (unsigned long)worst.oldDuty,
                    (unsigned long)worst.newDuty);
      return;
    }
  }
  if (!arg && strcmp(verb, "STATUS") == 0) {
    Serial.printf("OK STATUS P=%.2f Y=%.2f SERVO_P=%.6g OUT_P=%.6g SERVO_Y=%.6g IMU=%s WHO_AM_I=0x%02X ZERO=%s pitch0=%.2f roll0=%.2f gyroBias=%.2f,%.2f,%.2f BACKLASH=%.3f TRACK_COMP=%.3f",
                  servo.targetPitch(), servo.targetYaw(), servo.pitchCommand(), servo.pitchOutput(),
                  servo.yawCommand(), imu.ready() ? "OK" : "ERR", unsigned(imu.whoAmI()),
                  attitude.busy() ? "BUSY" : attitude.zeroed() ? "YES" : "NO",
                  attitude.pitch0(), attitude.roll0(), attitude.biasX(), attitude.biasY(), attitude.biasZ(),
                  servo.backlash(), servo.effectiveTrackBacklash());
#if ENABLE_REMOTE
    remoteInput.status();
#endif
    Serial.print('\n');
    return;
  }
  if (strcmp(verb, "BACKLASH") == 0 && arg && !value) {
    float degrees;
    if (!trackNumber(arg, degrees) || !servo.setBacklash(degrees)) Serial.println("ERR RANGE");
    else Serial.printf("OK BACKLASH %.3f\n", servo.backlash());
    return;
  }
  if (strcmp(verb, "TRACK") == 0 && arg && value && !extra) {
    const uint32_t started = micros();
    float pitch, yaw;
    if (!trackNumber(arg, pitch) || !trackNumber(value, yaw)) Serial.println("ERR RANGE");
    else if (!imu.ready()) Serial.println("ERR IMU");
    else if (!servo.ready()) Serial.println("ERR SERVO");
    else if (attitude.busy()) Serial.println("ERR ZERO busy");
    else if (!servo.track(pitch, yaw, now)) Serial.println("ERR RANGE");
    else {
      lastTrackMs_ = now;
      tracking_ = true;
    }
    const uint32_t elapsed = micros() - started;
    if (elapsed > maxTrackUs_) maxTrackUs_ = elapsed;
    return;
  }
  if (!arg && strcmp(verb, "HOME") == 0) {
    tracking_ = false;
    if (!servo.ready()) Serial.println("ERR SERVO");
    else {
      servo.home();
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
        (raw && (number < Config::rawMinForAxis(arg[0]) || number > Config::RawMax))) {
      Serial.println("ERR RANGE");
    } else if (!servo.ready()) {
      Serial.println("ERR SERVO");
    } else if (!imu.ready()) {
      Serial.println("ERR IMU");
    } else if (attitude.busy()) {
      Serial.println("ERR ZERO busy");
    } else {
      const bool ok = raw ? servo.raw(arg[0], int(number)) : servo.angle(arg[0], number);
      if (ok) tracking_ = false;
      if (ok) Serial.printf("OK %s %c %.2f\n", verb, arg[0], number);
      else Serial.println("ERR RANGE");
    }
    return;
  }
  Serial.println("ERR UNKNOWN");
}

void Protocol::sample(uint32_t now, const ImuSample& s, const ServoCtrl& servo, const Attitude& a) {
  if (!stream_) return;
  // 採同步送出，UART 忙時由主迴圈等待，避免應用層佇列滿時捨棄樣本。
  char line[192];
  const uint32_t formatStart = micros();
  const int length = snprintf(line, sizeof(line), "$D,%lu,%lu,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                              (unsigned long)sequence_++, (unsigned long)now, servo.targetPitch(),
                              servo.targetYaw(), s.ax, s.ay, s.az,
                              s.gx - a.biasX(), s.gy - a.biasY(), s.gz - a.biasZ(), a.roll(), a.pitch());
  const uint32_t formatUs = micros() - formatStart;
  if (formatUs > maxFormatUs_) maxFormatUs_ = formatUs;
  if (length < 0 || size_t(length) >= sizeof(line)) {
    ++txDrops_;
    return;
  }
  const uint32_t txStart = micros();
  const size_t sent = Serial.write(reinterpret_cast<const uint8_t*>(line), size_t(length));
  const uint32_t txUs = micros() - txStart;
  if (txUs > maxTxUs_) maxTxUs_ = txUs;
  if (sent != size_t(length)) ++txDrops_;
}
