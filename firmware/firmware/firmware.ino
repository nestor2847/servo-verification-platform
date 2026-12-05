#include "protocol.h"

ServoCtrl servo;
ImuMpu6050 imu;
Attitude attitude;
Protocol protocol;
uint32_t lastSlotUs;

void setup() {
  Serial.begin(Config::Baud);
  const uint32_t now = millis();
  if (!servo.begin(now)) Serial.println("ERR SERVO");
  if (!imu.begin(now)) Serial.println("ERR IMU");
  else if (servo.ready()) attitude.requestZero();
  lastSlotUs = micros();
}

void loop() {
  const uint32_t nowMs = millis();
  servo.update(nowMs);
  const uint32_t nowUs = micros();
  const uint32_t elapsed = nowUs - lastSlotUs;
  if (elapsed >= Config::SampleUs) {
    // 維持 100 Hz 排程相位；逾期時跳過過期時槽，不集中補讀舊資料。
    lastSlotUs += (elapsed / Config::SampleUs) * Config::SampleUs;
    ImuSample sample;
    switch (imu.poll(nowMs, sample)) {
      case ImuMpu6050::Result::Sample:
        switch (attitude.update(sample, micros(), millis(), servo.atHome())) {
          case Attitude::Update::Calibrated: Serial.println("OK ZERO"); break;
          case Attitude::Update::CalibrationFailed: Serial.println("ERR ZERO not at HOME"); break;
          case Attitude::Update::Filtered: protocol.sample(millis(), sample, servo, attitude); break;
          case Attitude::Update::None: break;
        }
        break;
      case ImuMpu6050::Result::Fault:
        Serial.println("ERR IMU");
        servo.home(millis());
        attitude.invalidate();
        imu.recoverBus();
        break;
      case ImuMpu6050::Result::Recovered:
        Serial.println("OK IMU");
        if (servo.ready()) attitude.requestZero();
        break;
      case ImuMpu6050::Result::Waiting:
        break;
    }
  }
  protocol.poll(millis(), servo, imu, attitude);
}
