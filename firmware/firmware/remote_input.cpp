#include "remote_input.h"
#if ENABLE_REMOTE
#include "remote_logic.h"
#include "../remote_hand_imu.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <atomic>
#include <string.h>

using namespace RemoteWire;
RemoteInput remoteInput;

namespace {
struct Snapshot {
  Packet packet;
  uint32_t stamp;
  int rssi;
  bool wiredFault;
  RemoteHandReading handReading{};
};

portMUX_TYPE mailboxLock = portMUX_INITIALIZER_UNLOCKED;
Snapshot mailbox{};
RemoteLogic::Reception reception{};
bool receiveRadio = false, peerLocked = false, pendingInvalid = false;
uint8_t peer[6]{};
std::atomic<bool> wiredRunning{false}, wiredStop{false};

uint32_t clockMs() { return uint32_t(esp_timer_get_time() / 1000); }

void radioReceive(const esp_now_recv_info_t* info, const uint8_t* bytes, int length) {
  if (!info || !info->src_addr || !bytes ||
      (length != sizeof(Packet) && length != LegacyPacketSize)) return;
  Packet packet{};
  memcpy(&packet, bytes, length);
  if (!validPacket(packet, length)) return;
  const Snapshot incoming{packet, clockMs(), info->rx_ctrl ? info->rx_ctrl->rssi : 0, false};
  // Wi-Fi callback 在臨界區內過濾來源、計數及更新快照。不做序列埠輸出。
  portENTER_CRITICAL(&mailboxLock);
  if (receiveRadio && (!peerLocked || memcmp(peer, info->src_addr, sizeof(peer)) == 0)) {
    if (!peerLocked) {
      memcpy(peer, info->src_addr, sizeof(peer));
      peerLocked = true;
    }
    reception.recordRadio(packet.seq, incoming.stamp);
    mailbox = incoming;
    pendingInvalid |= !(packet.flags & SensorOK);
  }
  portEXIT_CRITICAL(&mailboxLock);
}

bool take(Snapshot& out, bool& sawInvalid, uint32_t& seqResets) {
  portENTER_CRITICAL(&mailboxLock);
  const bool available = reception.pending;
  if (available) {
    out = mailbox;
    sawInvalid = pendingInvalid;
    seqResets = reception.pendingResets;
    reception.consume();
    pendingInvalid = false;
  }
  portEXIT_CRITICAL(&mailboxLock);
  return available;
}

RemoteLogic::Reception readReception() {
  portENTER_CRITICAL(&mailboxLock);
  const auto counters = reception;
  portEXIT_CRITICAL(&mailboxLock);
  return counters;
}

RemoteHand wiredHand;
void wiredTask(void*) {
  uint16_t seq = 0;
  uint8_t failures = 0;
  TickType_t tick = xTaskGetTickCount();
  while (!wiredStop.load()) {
    const uint32_t now = clockMs();
    wiredHand.sampleButton(now);
    const bool ok = wiredHand.sample(now);
    failures = ok ? 0 : min(uint8_t(5), uint8_t(failures + 1));
    const auto& reading = wiredHand.reading();
    const bool valid = ok && reading.valid;
    const uint8_t flags = (valid ? SensorOK : 0) | (wiredHand.button().pressed ? Button : 0);
    const Snapshot sample{{Magic, Version, flags, seq++,
                           int16_t(lroundf(reading.output.pitch * 100)),
                           int16_t(lroundf(reading.output.roll * 100)), wiredHand.counters()},
                          clockMs(), 0, failures >= 5, reading};
    portENTER_CRITICAL(&mailboxLock);
    reception.record();
    mailbox = sample;
    pendingInvalid |= !valid;
    portEXIT_CRITICAL(&mailboxLock);
    // 通訊逾時後重新排程，不為補齊錯過的時槽而連續讀取。
    if (xTaskGetTickCount() - tick > pdMS_TO_TICKS(PeriodMs)) tick = xTaskGetTickCount();
    vTaskDelayUntil(&tick, pdMS_TO_TICKS(PeriodMs));
  }
  Wire1.end();
  wiredRunning.store(false);
  vTaskDelete(nullptr);
}

bool startWired() {
  if (wiredRunning.load() || !Wire1.begin(25, 26, 100000)) return false;
  Wire1.setTimeOut(50);
  wiredHand = {};
  wiredHand.beginButton(27);
  if (!wiredHand.begin(Wire1)) {
    Wire1.end();
    return false;
  }
  wiredStop.store(false);
  wiredRunning.store(true);
  if (xTaskCreatePinnedToCore(wiredTask, "remote-wired", 3072, nullptr, 1, nullptr,
                              portNUM_PROCESSORS > 1 ? 1 - xPortGetCoreID() : 0) == pdPASS) return true;
  Wire1.end();
  wiredRunning.store(false);
  return false;
}

bool startRadio() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  if (!WiFi.mode(WIFI_STA)) return false;
  WiFi.disconnect(false, false);
  if (esp_wifi_set_channel(Config::REMOTE_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    WiFi.mode(WIFI_OFF);
    return false;
  }
  portENTER_CRITICAL(&mailboxLock);
  memcpy(peer, Config::REMOTE_PEER_MAC, sizeof(peer));
  peerLocked = false;
  for (uint8_t byte : peer) peerLocked |= byte != 0;
  receiveRadio = true;
  portEXIT_CRITICAL(&mailboxLock);
  if (esp_now_register_recv_cb(radioReceive) == ESP_OK) return true;
  portENTER_CRITICAL(&mailboxLock);
  receiveRadio = false;
  portEXIT_CRITICAL(&mailboxLock);
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);
  return false;
}
}

bool RemoteInput::start(Source source) {
  // OFF 與上一個有線工作結束後才重用郵箱，避免舊快照混進新來源。
  if (wiredRunning.load()) return false;
  portENTER_CRITICAL(&mailboxLock);
  reception = {};
  pendingInvalid = false;
  portEXIT_CRITICAL(&mailboxLock);
  return source == Source::EspNow ? startRadio() : startWired();
}

void RemoteInput::stop(ServoCtrl& servo) {
  if (active_) servo.holdTrack(millis());
  if (!failed_ && source_ == Source::EspNow) {
    portENTER_CRITICAL(&mailboxLock);
    receiveRadio = pendingInvalid = false;
    reception.consume();
    portEXIT_CRITICAL(&mailboxLock);
    esp_now_unregister_recv_cb();
    esp_now_deinit();
    WiFi.mode(WIFI_OFF);
  }
  if (!failed_ && source_ == Source::Wired) wiredStop.store(true);
  source_ = Source::Off;
  rawEnabled_ = false;
  active_ = armed_ = link_ = failed_ = false;
}

bool RemoteInput::command(ServoCtrl& servo, const char* verb, const char* arg, const char* value, const char* extra) {
  if (!strcmp(verb, "RAW") && arg && !value &&
      (!strcmp(arg, "ON") || !strcmp(arg, "OFF"))) {
    if (source_ != Source::Wired || failed_) {
      Serial.println("ERR RAW REQUIRES WIRED");
    } else {
      rawEnabled_ = !strcmp(arg, "ON");
      lastRaw_ = clockMs() - 1000;
      Serial.println(rawEnabled_ ? "OK RAW ON" : "OK RAW OFF");
    }
    return true;
  }
  if (strcmp(verb, "REMOTE") != 0) {
    if (source_ != Source::Off && (!strcmp(verb, "HOME") || !strcmp(verb, "ANGLE") ||
                                    !strcmp(verb, "RAW") || !strcmp(verb, "TRACK"))) stop(servo);
    return false;
  }
  if (arg && !strcmp(arg, "OFF") && !value) {
    stop(servo);
    Serial.println("OK REMOTE OFF");
  } else if (arg && !strcmp(arg, "ON") && !extra &&
             (!value || !strcmp(value, "ESPNOW") || !strcmp(value, "WIRED"))) {
    const Source requested = value && !strcmp(value, "WIRED") ? Source::Wired : Source::EspNow;
    if (ENABLE_PET && requested == Source::Wired) {
      Serial.println("ERR REMOTE WIRED DISABLED BY PET");
      return true;
    }
    if (source_ != requested || failed_) {
      stop(servo);
      source_ = requested;
      seqOut_ = 0;
      seen_ = pressed_ = sensorOK_ = test_ = false;
      sensorStatsAvailable_ = false;
      sensorCounters_ = {};
      handPitch_ = handRoll_ = 0;
      rssi_ = 0;
      lastControl_ = lastOutput_ = clockMs();
      failed_ = !start(requested);
      if (!failed_) servo.holdTrack(millis());
    }
    if (failed_) Serial.println(requested == Source::EspNow ? "ERR REMOTE ESPNOW" : "ERR REMOTE IMU");
    else Serial.println(requested == Source::EspNow ? "OK REMOTE ON ESPNOW" : "OK REMOTE ON WIRED");
  } else {
    Serial.println("ERR REMOTE COMMAND");
  }
  return true;
}

void RemoteInput::status() const {
  const auto counters = readReception();
  Serial.printf(" REMOTE=%s SRC=%s LINK=%s RX=%lu RX_LOSS=%lu RX_OVERWRITE=%lu RSSI=%d TEST=%u",
                failed_ ? "ERR" : source_ == Source::Off ? "OFF" : "ON",
                source_ == Source::Wired ? "WIRED" : "ESPNOW", link_ ? "OK" : "LOST",
                (unsigned long)counters.received, (unsigned long)counters.lost,
                (unsigned long)counters.overwritten, rssi_, unsigned(test_));
  if (sensorStatsAvailable_) {
    Serial.printf(" DYN_HOLD=%lu INVALID_RANGE=%lu INVALID_I2C=%lu",
                  (unsigned long)sensorCounters_.dynamicHold, (unsigned long)sensorCounters_.invalidRange,
                  (unsigned long)sensorCounters_.invalidI2c);
  }
}

void RemoteInput::update(ServoCtrl& servo, bool motionReady) {
  if (source_ == Source::Off || failed_) return;
  const uint32_t now = clockMs();
  bool wasLink = link_;
  Snapshot sample;
  bool sawInvalid = false;
  uint32_t seqResets = 0;
  const bool received = take(sample, sawInvalid, seqResets);
  if (received) {
    // 即使更新過快覆蓋了無效快照，也要解除控制並要求重新按下。
    if (sawInvalid) {
      if (active_) servo.holdTrack(millis());
      active_ = armed_ = false;
    }
    const bool startedNewLink = seen_ && !RemoteLogic::linkFresh(sample.stamp, lastRx_);
    if (startedNewLink) {
      if (active_) servo.holdTrack(millis());
      active_ = armed_ = false;
      if (wasLink) Serial.println(source_ == Source::Wired ? "WARN REMOTE IMU" : "WARN REMOTE LINK");
      wasLink = false;
    }
    seen_ = true;
    lastRx_ = sample.stamp;
    rssi_ = sample.rssi;
    handPitch_ = sample.packet.handPitch / 100.0f;
    handRoll_ = sample.packet.handRoll / 100.0f;
    test_ = sample.packet.flags & Test;
    pressed_ = sample.packet.flags & Button;
    sensorOK_ = sample.packet.flags & SensorOK;
    sensorStatsAvailable_ = sample.packet.version == Version;
    sensorCounters_ = sample.packet.sensorCounters;
    link_ = !sample.wiredFault;
  }
  link_ = link_ && seen_ && RemoteLogic::linkFresh(clockMs(), lastRx_);
  if (wasLink && !link_) Serial.println(source_ == Source::Wired ? "WARN REMOTE IMU" : "WARN REMOTE LINK");
  const bool valid = link_ && sensorOK_ && motionReady;
  if (!valid || !pressed_) {
    if (active_) servo.holdTrack(millis());
    active_ = false;
    armed_ = valid;
  }
  if (now - lastControl_ >= PeriodMs) {
    lastControl_ = now;
    const auto next = RemoteLogic::nextButton({armed_, active_}, link_ && sensorOK_ && motionReady, pressed_);
    if (next.active && !active_) {
      zeroPitch_ = handPitch_; zeroRoll_ = handRoll_;
      startPitch_ = servo.targetPitch(); startYaw_ = servo.targetYaw();
    }
    if (active_ && !next.active) servo.holdTrack(millis());
    armed_ = next.armed;
    active_ = next.active;
    if (active_) {
      const float p = Config::REMOTE_PITCH_SIGN * remainderf(handPitch_ - zeroPitch_, 360);
      const float y = Config::REMOTE_ROLL_SIGN * remainderf(handRoll_ - zeroRoll_, 360);
      if (!servo.track(RemoteLogic::relativeTarget(startPitch_, p, Config::PitchMin, Config::PitchTrackMax),
                       RemoteLogic::relativeTarget(startYaw_, y, Config::YawMin, Config::YawMax), millis())) {
        servo.holdTrack(millis());
        active_ = armed_ = false;
      }
    }
  }
  // 從快照取出累計事件後才寫序列埠，即使快照被覆蓋也會記錄每一次重設。
  for (uint32_t i = 0; i < seqResets; ++i) Serial.println("WARN REMOTE SEQ RESET");
  if (received && rawEnabled_ && now - lastRaw_ >= 1000) {
    lastRaw_ = now;
    printRemoteHandRaw(Serial, sample.handReading);
  }
  if (now - lastOutput_ >= 50) {
    lastOutput_ = now;
    const auto counters = readReception();
    // 保留舊 button 的有效性遮罩，另輸出獨立的按鈕與感測器狀態。
    Serial.printf("$R,%lu,%lu,%c,%.2f,%.2f,%u,%u,%u,%d,%lu,%lu,%d,%u\n",
                  (unsigned long)seqOut_++, (unsigned long)now, source_ == Source::Wired ? 'W' : 'E',
                  handPitch_, handRoll_, unsigned(pressed_ && sensorOK_), unsigned(active_), unsigned(link_),
                  rssi_, (unsigned long)counters.lost, (unsigned long)counters.overwritten,
                  sensorStatsAvailable_ || sensorOK_ ? int(pressed_) : -1, unsigned(sensorOK_));
  }
}
#endif
