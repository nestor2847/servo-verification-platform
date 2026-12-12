#include "protocol.h"
#include "remote_input.h"
#include "pet.h"

ServoCtrl servo;
ImuMpu6050 imu;
Attitude attitude;
Protocol protocol;
uint32_t lastSlotUs;

void setup() {
  Serial.begin(Config::Baud);
  const uint32_t now = millis();
  if (!servo.begin()) Serial.println("ERR SERVO");
  if (!imu.begin(now)) Serial.println("ERR IMU");
  else if (servo.ready()) attitude.requestZero();
  pet::begin();
  lastSlotUs = micros();
}

void loop() {
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();
  const uint32_t elapsed = nowUs - lastSlotUs;
  if (elapsed >= Config::SampleUs) {
    // 維持 100 Hz 排程相位；逾期時跳過過期時槽，不集中補讀舊資料。
    const uint32_t slots = elapsed / Config::SampleUs;
    lastSlotUs += slots * Config::SampleUs;
    ImuSample sample;
    const uint32_t imuStart = micros();
    const auto result = imu.poll(nowMs, sample);
    protocol.recordSampleTiming(slots, micros() - imuStart);
    switch (result) {
      case ImuMpu6050::Result::Sample:
        switch (attitude.update(sample, micros(), millis(), servo.atHome())) {
          case Attitude::Update::Calibrated: Serial.println("OK ZERO"); break;
          case Attitude::Update::CalibrationFailed: Serial.println("ERR ZERO not at HOME"); break;
          case Attitude::Update::Filtered:
            protocol.sample(millis(), sample, servo, attitude);
            pet::feed(sample, servo, attitude);
            break;
          case Attitude::Update::None: break;
        }
        break;
      case ImuMpu6050::Result::Fault:
        Serial.println("ERR IMU");
        servo.home();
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
  const uint32_t pollStart = micros();
  protocol.poll(millis(), servo, imu, attitude);
  protocol.recordPollTiming(micros() - pollStart);
#if ENABLE_REMOTE
  remoteInput.update(servo, imu.ready() && !attitude.busy());
#endif
  servo.update(millis());
  pet::poll();
}
