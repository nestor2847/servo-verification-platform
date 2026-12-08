#include "config.h"
#include "../remote_hand_imu.h"
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

constexpr char ModeNamespace[] = "remote-s2mini";
constexpr char ModeKey[] = "test-mode";

static const uint8_t broadcast[6] = {255, 255, 255, 255, 255, 255};
RemoteHand hand;
bool testMode = DefaultTestMode, imuReady = false, wireOpen = false, radioReady = false;
uint32_t modeStart = 0, lastSend = 0, lastStatus = 0, accepted = 0, failed = 0, lastProbe = 0;
uint16_t seq = 0;
char line[24];
size_t used = 0;
bool overflow = false, rawEnabled = false;
float pitch = 0, roll = 0;

bool loadMode() {
  Preferences preferences;
  if (!preferences.begin(ModeNamespace, true)) return DefaultTestMode;
  return preferences.getBool(ModeKey, DefaultTestMode);
}

bool saveMode(bool test) {
  Preferences preferences;
  if (!preferences.begin(ModeNamespace)) return false;
  // 同一模式已存入時略過寫入；開機讀取本身不會新增資料。
  if (preferences.isKey(ModeKey) && preferences.getBool(ModeKey, !test) == test) return true;
  return preferences.putBool(ModeKey, test) == 1;
}

void selectMode(bool test) {
  testMode = test;
  modeStart = millis();
  imuReady = false;
  if (wireOpen) {
    Wire.end();
    wireOpen = false;
  }
  if (!testMode) lastProbe = millis() - 1000;
  Serial.println(testMode ? "OK MODE TEST" : "OK MODE IMU");
}

void changeMode(bool test) {
  if (!saveMode(test)) Serial.println("WARN MODE NVS");
  selectMode(test);
}

void pollMode() {
  for (int i = 0; i < 32 && Serial.available(); ++i) {
    const int c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[used] = '\0';
      if (!overflow && strcmp(line, "MODE TEST") == 0) changeMode(true);
      else if (!overflow && strcmp(line, "MODE IMU") == 0) changeMode(false);
      else if (!overflow && strcmp(line, "RAW ON") == 0) {
        rawEnabled = true;
        Serial.println("OK RAW ON");
      } else if (!overflow && strcmp(line, "RAW OFF") == 0) {
        rawEnabled = false;
        Serial.println("OK RAW OFF");
      } else if (used) Serial.println("ERR MODE");
      used = 0;
      overflow = false;
    } else if (used < sizeof(line) - 1) {
      line[used++] = (c >= 'a' && c <= 'z') ? char(c - 'a' + 'A') : char(c);
    } else {
      overflow = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  hand.beginButton(HandButton);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  const bool station = WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, false);
  if (station && esp_wifi_set_channel(REMOTE_CHANNEL, WIFI_SECOND_CHAN_NONE) == ESP_OK &&
      esp_now_init() == ESP_OK) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, broadcast, sizeof(broadcast));
    peer.channel = REMOTE_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    radioReady = esp_now_add_peer(&peer) == ESP_OK;
    if (!radioReady) esp_now_deinit();
  }
  if (!radioReady) Serial.println("ERR ESPNOW");
  selectMode(loadMode());
}

void loop() {
  pollMode();
  const uint32_t now = millis();
  if (now - lastSend < RemoteWire::PeriodMs) return;
  lastSend = now;
  bool pressed = false, valid = false;
  if (testMode) {
    const float seconds = (now - modeStart) * 0.001f;
    pitch = 15 * sinf(TWO_PI * 0.2f * seconds);
    roll = 20 * sinf(TWO_PI * 0.1f * seconds);
    pressed = (now - modeStart) % 10000 < 8000;
    valid = true;
  } else {
    hand.sampleButton(now);
    pressed = hand.button().pressed;
    if (!imuReady && now - lastProbe >= 1000) {
      lastProbe = now;
      if (!wireOpen) wireOpen = Wire.begin(HandSda, HandScl, 100000);
      if (wireOpen) {
        Wire.setTimeOut(10);
        imuReady = hand.begin(Wire);
      } else {
        hand.noteI2cFailure();
      }
    }
    if (imuReady) {
      imuReady = hand.sample(millis());
      const auto& reading = hand.reading();
      valid = imuReady && reading.valid;
      pitch = reading.output.pitch;
      roll = reading.output.roll;
    }
    if (!valid) pitch = roll = 0;
  }
  const uint8_t flags = (pressed ? RemoteWire::Button : 0) | (valid ? RemoteWire::SensorOK : 0) |
                        (testMode ? RemoteWire::Test : 0);
  const RemoteWire::Packet packet{RemoteWire::Magic, RemoteWire::Version, flags, seq++,
                                  int16_t(lroundf(pitch * 100)), int16_t(lroundf(roll * 100)), hand.counters()};
  if (radioReady && esp_now_send(broadcast, reinterpret_cast<const uint8_t*>(&packet), sizeof(packet)) == ESP_OK) {
    ++accepted;
  } else {
    ++failed;
  }
  // 閃爍只表示目前模式，ESP-NOW 狀態由序列埠回報。
  const uint32_t ledHalfPeriodMs = testMode ? 500 : 120;
  digitalWrite(LED_BUILTIN, ((now - modeStart) / ledHalfPeriodMs) % 2 == 0 ? HIGH : LOW);
  if (now - lastStatus >= 1000) {
    lastStatus = now;
    const auto& counters = hand.counters();
    const auto& button = hand.button();
    Serial.printf("MODE=%s TX=%lu ERR=%lu P=%.2f R=%.2f SENSOR=%s BUTTON_RAW=%u"
                  " DYN_HOLD=%lu INVALID_RANGE=%lu INVALID_I2C=%lu BTN_EDGES=%lu BTN_GLITCH=%lu\n",
                  testMode ? "TEST" : "IMU", (unsigned long)accepted, (unsigned long)failed,
                  pitch, roll, valid ? "OK" : "ERR", unsigned(pressed),
                  (unsigned long)counters.dynamicHold, (unsigned long)counters.invalidRange,
                  (unsigned long)counters.invalidI2c, (unsigned long)button.edges, (unsigned long)button.glitches);
    if (rawEnabled) printRemoteHandRaw(Serial, !testMode && imuReady ? hand.reading() : RemoteHandReading{});
  }
}
