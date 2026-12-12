#pragma once
// ============================================================
// 寵物模式（獨立測試版，不放進專題 repo）
//
// 功能：雲台閒置時被碰到 → OLED 眼睛嚇一跳＋ISD1820 播放語音
//       短時間內被碰很多次 → 頭暈 @ @
//       雲台轉動時 → 眼睛跟著看同一個方向
//       被輕推 → 眼睛看向被推的方向（不出聲）
//       10 秒沒動靜 → 睡覺 z z z，一碰就醒
//       PET HAPPY／PET SAD 指令 → 笑眼＋PASS／下垂眼＋FAIL，維持 6 秒
//
// 設計重點（為什麼這樣寫）：
//   1. 不加第二顆 MPU：直接用主板已經在讀的雲台 MPU 資料。
//   2. 主板知道自己有沒有在動：目標角度改變後 0.8 秒內不判斷碰觸，
//      避免把 autotest／flight／遙控造成的轉動誤判成「被碰」。
//   3. OLED 畫面放在「另一個核心」的獨立 task：
//      OLED 每畫一次要傳約 1 KB（約 25 ms），放在主迴圈會拖慢 100 Hz 取樣。
//      主迴圈只做「把數字放進共用盒子」這件事，幾微秒就結束。
//   4. 寵物 task 不印任何 Serial：避免跟 $D 資料行混在一起，干擾 Python 解析。
//
// 硬體（使用原本遙控有線備案的腳位，因此「不能」再用 REMOTE ON WIRED）：
//   OLED SSD1306 0.96 吋（0x3C）：VCC->3V3, GND->GND, SDA->GPIO25, SCL->GPIO26（Wire1）
//   ISD1820：VCC->3V3, GND->GND, PLAYE->GPIO27（送一個短脈衝就播完整段錄音）
// 函式庫：Adafruit SSD1306、Adafruit GFX Library、Adafruit BusIO
//
// 關閉寵物模式：把下面的 ENABLE_PET 改成 0，就跟原本韌體行為相同。
// ============================================================

#ifndef ENABLE_PET
#define ENABLE_PET 1
#endif

#include "attitude.h"
#include "servo_ctrl.h"

#if ENABLE_PET
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <string.h>

namespace pet {

// ================= 腳位 =================
constexpr int OledSda = 25, OledScl = 26, SoundPin = 27;
constexpr uint8_t OledAddr = 0x3C;

// ================= 反應靈敏度（太敏感或太遲鈍就調這裡） =================
constexpr float BumpGyroDps = 80.0f;     // 轉動速度超過多少算「被碰」（°/s）→ 嚇一跳＋語音
constexpr float BumpAccelG = 0.25f;      // 加速度偏離 1 g 超過多少算「被碰」
constexpr float NudgeGyroDps = 25.0f;    // 轉動速度超過多少算「被輕推」→ 眼睛看向被推的方向
constexpr uint32_t LookHoldMs = 1200;    // 被推之後，眼睛看那個方向多久
constexpr uint32_t QuietMs = 800;        // 雲台目標角度沒變超過這麼久，才算「閒置」（放開遙控按鈕後多快變回寵物）
constexpr uint32_t BumpDebounceMs = 150; // 這段時間內只算一次碰撞（類似按鈕去彈跳）
constexpr int ShakeBumps = 4;            // 多少次碰撞……
constexpr uint32_t ShakeWindowMs = 1200; // ……發生在這段時間內，算「搖晃」→ 頭暈
constexpr uint32_t SleepAfterMs = 10000; // 多久沒動靜就睡覺（放開遙控後 10 秒）
constexpr uint32_t SoundCooldownMs = 4000;  // 語音最短間隔，避免一直重播
constexpr uint32_t SoundPulseMs = 50;    // PLAYE 脈衝寬度
constexpr uint32_t StaleMs = 200;        // 超過這麼久沒有新 IMU 資料，視為無效（例如 IMU 故障）
constexpr uint32_t FrameMs = 30;         // 畫面約 33 fps

// 眼睛看的方向：如果跟雲台轉的方向相反，把對應的 Sign 改成正負相反
constexpr float EyeYawSign = -1.0f;      // 螢幕面向觀眾：雲台往它的右邊轉，眼睛往觀眾的左邊
constexpr float EyePitchSign = -1.0f;    // 抬頭（正角度）→ 眼睛往上（螢幕 y 往上是負）
// 被推時眼睛看的方向：如果推右邊眼睛卻看左邊，把對應的 Sign 改成正負相反
constexpr float NudgeYawSign = 1.0f;
constexpr float NudgePitchSign = 1.0f;

// ================= 眼睛外觀 =================
constexpr int LeftEyeX = 36, RightEyeX = 92, EyeY = 40;  // 藍色區（第 16~63 行）的中間
constexpr float EyeW = 28, EyeH = 32;

// ================= 主迴圈 → 寵物 task 的共用資料 =================
struct Shared {
  float peakGyroDps = 0, peakAccelDevG = 0;  // 上次取出後的最大值（避免 30 ms 一幀時漏掉短暫碰撞）
  float peakYawRate = 0, peakPitchRate = 0;  // 帶正負號，記錄「被推的方向」
  float pitchDeg = 0, yawTargetDeg = 0, pitchTargetDeg = 0;
  bool quiet = false, valid = false;
  uint32_t stampMs = 0;
};
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Shared shared;
static volatile bool oledFailed = false, taskFailed = false;
static bool reported = false;

// 主迴圈端：偵測「雲台自己有沒有在動」
static float lastTargetP = 0, lastTargetY = 0;
static uint32_t lastChangeMs = 0;

// ================= 主迴圈呼叫（core 1，必須很快） =================
// 每筆濾波後的 IMU 資料呼叫一次（100 Hz）
inline void feed(const ImuSample& s, const ServoCtrl& servo, const Attitude& a) {
  const uint32_t now = millis();
  const float tp = servo.targetPitch(), ty = servo.targetYaw();
  // 目標角度一改變、或 Pitch 正在單向趨近，就重新計時：代表是雲台自己在動
  if (fabsf(tp - lastTargetP) > 0.01f || fabsf(ty - lastTargetY) > 0.01f || servo.busy()) {
    lastTargetP = tp;
    lastTargetY = ty;
    lastChangeMs = now;
  }
  const bool quiet = (now - lastChangeMs >= QuietMs) && a.zeroed() && !a.busy();

  // 陀螺儀：扣掉開機校正的偏移，換算成 °/s（±1000 dps → 32.8 counts/(°/s)）
  const float gx = s.gx - a.biasX(), gy = s.gy - a.biasY(), gz = s.gz - a.biasZ();
  const float gyroDps = sqrtf(gx * gx + gy * gy + gz * gz) / Config::GyroCountsPerDps;
  // 加速度：±2 g → 16384 counts/g；靜止時總加速度約 1 g
  const float ax = s.ax / 16384.0f, ay = s.ay / 16384.0f, az = s.az / 16384.0f;
  const float accelDev = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
  // 被推的方向：Z 軸轉速 ≈ 左右，Pitch 轉速沿用主程式的方向設定
  const float yawRate = gz / Config::GyroCountsPerDps;
  const float pitchRate = Config::GYRO_PITCH_SIGN * gy / Config::GyroCountsPerDps;

  portENTER_CRITICAL(&lock);
  if (quiet) {
    // 只在閒置時累計：雲台自己轉動造成的震動不算
    if (gyroDps > shared.peakGyroDps) shared.peakGyroDps = gyroDps;
    if (accelDev > shared.peakAccelDevG) shared.peakAccelDevG = accelDev;
    if (fabsf(yawRate) > fabsf(shared.peakYawRate)) shared.peakYawRate = yawRate;
    if (fabsf(pitchRate) > fabsf(shared.peakPitchRate)) shared.peakPitchRate = pitchRate;
  } else {
    shared.peakGyroDps = shared.peakAccelDevG = 0;
    shared.peakYawRate = shared.peakPitchRate = 0;
  }
  shared.pitchDeg = a.pitch();
  shared.yawTargetDeg = ty;
  shared.pitchTargetDeg = tp;
  shared.quiet = quiet;
  shared.valid = true;
  shared.stampMs = now;
  portEXIT_CRITICAL(&lock);
}

// 寵物 task 啟動失敗時，由主迴圈印一次警告（只有主迴圈會寫 Serial）
inline void poll() {
  if (reported) return;
  if (oledFailed) {
    reported = true;
    Serial.println("WARN PET OLED");
  } else if (taskFailed) {
    reported = true;
    Serial.println("WARN PET TASK");
  }
}

// ================= 以下都在寵物 task（core 0）執行 =================
enum class Mood { Idle, Surprised, Curious, Dizzy, Sleepy, Happy, Sad };

// 測試結果表情：由主迴圈的 PET 指令設定，寵物 task 取出後切換（-1 = 沒有要求）
constexpr uint32_t ResultHoldMs = 6000;  // 開心／難過表情維持多久
static portMUX_TYPE requestLock = portMUX_INITIALIZER_UNLOCKED;
static int requestedMood = -1;

struct Eyes { float x, y, w, h; };

static Adafruit_SSD1306 display(128, 64, &Wire1, -1);
static Mood mood = Mood::Idle;
static uint32_t moodStartMs = 0;
static Eyes cur = {0, 0, EyeW, EyeH};
static Eyes target = cur;
static uint32_t nextSaccadeMs = 0, nextBlinkMs = 0, blinkEndMs = 0;
static uint32_t lastActivityMs = 0, lastBumpMs = 0;
static uint32_t lastSoundMs = 0, soundOffMs = 0;
static uint32_t bumpTimes[ShakeBumps] = {0};
static int bumpIdx = 0;
// 休息姿勢：雲台閒置時的 Pitch 目標（HOME 是 0；展示姿勢 RAW P -45 約 +70）。
// 眼睛的上下看，用「目前目標 − 休息姿勢」計算，停在展示姿勢時眼睛才會看正前方。
static float restPitchDeg = 0;
// 被推時眼睛要看的方向，以及看到什麼時候
static float lookX = 0, lookY = 0;
static uint32_t lookUntilMs = 0;

// 回傳 [lo, hi) 的亂數（esp_random 是硬體亂數，多個 task 同時用也安全）
static int rnd(int lo, int hi) { return lo + int(esp_random() % uint32_t(hi - lo)); }

static void setMood(Mood m, uint32_t now) {
  mood = m;
  moodStartMs = now;
  blinkEndMs = 0;
}

static void playSound(uint32_t now) {
  if (lastSoundMs != 0 && now - lastSoundMs < SoundCooldownMs) return;
  lastSoundMs = now;
  digitalWrite(SoundPin, HIGH);  // ISD1820 PLAYE：上升緣觸發，播完整段
  soundOffMs = now + SoundPulseMs;
}

// 被碰一下：短時間內碰很多次就頭暈，否則嚇一跳
static void onBump(uint32_t now) {
  bumpTimes[bumpIdx] = now;
  bumpIdx = (bumpIdx + 1) % ShakeBumps;
  const uint32_t oldest = bumpTimes[bumpIdx];  // 環狀陣列：下一格就是最舊的那次
  if (oldest != 0 && now - oldest <= ShakeWindowMs) {
    setMood(Mood::Dizzy, now);
  } else if (mood == Mood::Idle || mood == Mood::Sleepy) {
    setMood(Mood::Surprised, now);
    playSound(now);
  }
}

// 平常的眨眼：隨機 2~5 秒一次，20% 機率連眨兩下
static void updateBlink(uint32_t now) {
  if (now >= nextBlinkMs) {
    blinkEndMs = now + 120;
    nextBlinkMs = (rnd(0, 100) < 20) ? now + 280 : now + rnd(2000, 5000);
  }
}

static void updateMood(const Shared& in, bool valid, uint32_t now) {
  const uint32_t t = now - moodStartMs;
  switch (mood) {
    case Mood::Idle: {
      if (now - lastActivityMs > SleepAfterMs) {
        setMood(Mood::Sleepy, now);
        break;
      }
      target.w = EyeW;
      target.h = EyeH;
      const bool looking = valid && (!in.quiet || fabsf(in.yawTargetDeg) > 3);
      if (int32_t(lookUntilMs - now) > 0) {
        // 剛被推：看向被推的方向
        target.x = lookX;
        target.y = lookY;
      } else if (looking) {
        // 雲台轉向哪邊，眼睛就看哪邊（上下以休息姿勢為基準）
        target.x = constrain(EyeYawSign * in.yawTargetDeg * 0.6f, -22.0f, 22.0f);
        target.y = constrain(EyePitchSign * (in.pitchTargetDeg - restPitchDeg) * 0.3f, -8.0f, 8.0f);
      } else if (now >= nextSaccadeMs) {
        // 東張西望：隨機換一個地方看，一半機率看正前方
        if (rnd(0, 100) < 50) {
          target.x = 0;
          target.y = 0;
        } else {
          target.x = rnd(-20, 21);
          target.y = rnd(-6, 7);
        }
        nextSaccadeMs = now + rnd(800, 3500);
      }
      updateBlink(now);
      break;
    }
    case Mood::Surprised:  // 眼睛睜大，看向被碰的方向
      target = {lookX * 0.6f, lookY * 0.6f - 2, 34, 40};
      if (t > 700) setMood(Mood::Curious, now);
      break;
    case Mood::Curious:  // 快速左看右看，找是誰碰我
      target.x = ((t / 350) % 2 == 0) ? -22 : 22;
      target.y = 0;
      target.w = EyeW;
      target.h = EyeH;
      if (t > 1750) {
        nextSaccadeMs = now + 1000;
        setMood(Mood::Idle, now);
      }
      break;
    case Mood::Dizzy: {  // 眼睛繞圈圈
      const float ang = t * 0.012f;
      target.x = 12 * cosf(ang);
      target.y = 6 * sinf(ang);
      target.w = EyeW;
      target.h = EyeH;
      if (t > 2500) {
        lastActivityMs = now;
        setMood(Mood::Idle, now);
      }
      break;
    }
    case Mood::Sleepy:  // 瞇眼，慢慢「呼吸」
      target.x = 0;
      target.y = 6;
      target.w = EyeW;
      target.h = 6 + 2 * sinf(t * 0.003f);
      if (now - lastActivityMs < 200) setMood(Mood::Surprised, now);  // 一動就醒
      break;
    case Mood::Happy:  // 測試 PASS：笑眼 ^ ^
    case Mood::Sad:    // 測試 FAIL：眼角下垂
      target = {0, 0, EyeW, EyeH};
      if (t > ResultHoldMs) {
        lastActivityMs = now;
        nextSaccadeMs = now + 1000;
        setMood(Mood::Idle, now);
      }
      break;
  }
}

static void drawEye(int cx, int cy, int w, int h, bool blinking, bool ring) {
  if (ring) {  // 頭暈的 @ 眼
    display.drawCircle(cx, cy, 12, SSD1306_WHITE);
    display.drawCircle(cx, cy, 7, SSD1306_WHITE);
    display.fillCircle(cx, cy, 2, SSD1306_WHITE);
    return;
  }
  if (blinking || h < 6) {  // 閉眼或幾乎閉眼：一條線
    display.fillRect(cx - w / 2, cy - 1, w, 3, SSD1306_WHITE);
    return;
  }
  const int radius = min(8, h / 2 - 1);
  display.fillRoundRect(cx - w / 2, cy - h / 2, w, h, radius, SSD1306_WHITE);
}

// 笑眼：畫一個白色圓，再用黑色圓蓋掉下半部，留下上方的彎月 ^
static void drawHappyEye(int cx, int cy) {
  display.fillCircle(cx, cy + 4, 14, SSD1306_WHITE);
  display.fillCircle(cx, cy + 12, 14, SSD1306_BLACK);
}

// 難過的眼：正常的圓角眼，再用黑色三角形蓋掉外側上方，看起來像眼角下垂
static void drawSadEye(int cx, int cy, int w, int h, bool left) {
  const int x0 = cx - w / 2, y0 = cy - h / 2, x1 = x0 + w;
  display.fillRoundRect(x0, y0, w, h, min(8, h / 2 - 1), SSD1306_WHITE);
  if (left) display.fillTriangle(x0, y0 - 1, x1, y0 - 1, x0, y0 + h / 2, SSD1306_BLACK);
  else display.fillTriangle(x0, y0 - 1, x1, y0 - 1, x1, y0 + h / 2, SSD1306_BLACK);
}

static void drawLabel() {
  const char* s = "";
  switch (mood) {
    case Mood::Surprised: s = "!"; break;
    case Mood::Curious: s = "?"; break;
    case Mood::Sleepy: s = "z z z"; break;
    case Mood::Happy: s = "PASS"; break;
    case Mood::Sad: s = "FAIL"; break;
    default: break;
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(64 - int(strlen(s)) * 3, 4);  // 置中（每個字寬 6 像素）
  display.print(s);
}

// 只有畫面內容真的改變才重畫，減少 I2C 傳輸
static void renderIfChanged(bool blinking) {
  static int last[6] = {9999, 9999, 9999, 9999, -1, -1};
  const int now[6] = {int(lroundf(cur.x)), int(lroundf(cur.y)), int(lroundf(cur.w)),
                      int(lroundf(cur.h)), blinking ? 1 : 0, int(mood)};
  if (memcmp(last, now, sizeof(now)) == 0) return;
  memcpy(last, now, sizeof(now));

  const bool ring = (mood == Mood::Dizzy);
  display.clearDisplay();
  drawLabel();
  if (mood == Mood::Happy) {
    drawHappyEye(LeftEyeX + now[0], EyeY + now[1]);
    drawHappyEye(RightEyeX + now[0], EyeY + now[1]);
  } else if (mood == Mood::Sad) {
    drawSadEye(LeftEyeX + now[0], EyeY + now[1], now[2], now[3], true);
    drawSadEye(RightEyeX + now[0], EyeY + now[1], now[2], now[3], false);
  } else {
    drawEye(LeftEyeX + now[0], EyeY + now[1], now[2], now[3], blinking, ring);
    drawEye(RightEyeX + now[0], EyeY + now[1], now[2], now[3], blinking, ring);
  }
  display.display();
}

static void task(void*) {
  pinMode(SoundPin, OUTPUT);
  digitalWrite(SoundPin, LOW);

  // Wire1 只在這個 task 使用（主板的 IMU 用 Wire，兩組互不干擾）
  if (!Wire1.begin(OledSda, OledScl, 400000) ||
      !display.begin(SSD1306_SWITCHCAPVCC, OledAddr, true, false)) {
    oledFailed = true;
    vTaskDelete(nullptr);
    return;
  }
  display.clearDisplay();
  display.display();

  uint32_t now = millis();
  lastActivityMs = now;
  nextBlinkMs = now + 2000;
  setMood(Mood::Idle, now);

  TickType_t tick = xTaskGetTickCount();
  for (;;) {
    // 1. 取出主迴圈放進來的資料，並清掉累計的最大值
    Shared in;
    portENTER_CRITICAL(&lock);
    in = shared;
    shared.peakGyroDps = shared.peakAccelDevG = 0;
    shared.peakYawRate = shared.peakPitchRate = 0;
    portEXIT_CRITICAL(&lock);
    now = millis();
    const bool valid = in.valid && (now - in.stampMs < StaleMs);

    // 1b. 主迴圈的 PET 指令（測試結果表情）
    portENTER_CRITICAL(&requestLock);
    const int req = requestedMood;
    requestedMood = -1;
    portEXIT_CRITICAL(&requestLock);
    if (req >= 0) {
      lastActivityMs = now;
      setMood(static_cast<Mood>(req), now);
    }

    // 2. 判斷有沒有被碰（只在雲台閒置時）
    if (valid && !in.quiet) lastActivityMs = now;  // 雲台自己在動，不睡覺
    if (valid && in.quiet) restPitchDeg = in.pitchTargetDeg;  // 停下來的位置就是新的休息姿勢
    // 被推（含輕推與用力碰）：記下方向，眼睛看過去
    if (valid && in.quiet && in.peakGyroDps > NudgeGyroDps) {
      const float th = NudgeGyroDps * 0.6f;
      lookX = fabsf(in.peakYawRate) > th
                  ? (in.peakYawRate > 0 ? 22.0f : -22.0f) * NudgeYawSign * EyeYawSign : 0.0f;
      lookY = fabsf(in.peakPitchRate) > th
                  ? (in.peakPitchRate > 0 ? 8.0f : -8.0f) * NudgePitchSign * EyePitchSign : 0.0f;
      lookUntilMs = now + LookHoldMs;
      lastActivityMs = now;
    }
    const bool bump = valid && in.quiet &&
                      (in.peakGyroDps > BumpGyroDps || in.peakAccelDevG > BumpAccelG);
    if (bump && now - lastBumpMs > BumpDebounceMs) {
      lastBumpMs = now;
      lastActivityMs = now;
      onBump(now);
    }

    // 3. ISD1820 脈衝結束
    if (soundOffMs != 0 && int32_t(now - soundOffMs) >= 0) {
      digitalWrite(SoundPin, LOW);
      soundOffMs = 0;
    }

    // 4. 決定表情，眼睛往目標靠近 35%，產生滑順的動畫
    updateMood(in, valid, now);
    const float k = 0.35f;
    cur.x += (target.x - cur.x) * k;
    cur.y += (target.y - cur.y) * k;
    cur.w += (target.w - cur.w) * k;
    cur.h += (target.h - cur.h) * k;
    renderIfChanged(now < blinkEndMs);

    vTaskDelayUntil(&tick, pdMS_TO_TICKS(FrameMs));
  }
}

// 主迴圈的 PET 指令呼叫（protocol.cpp）：PET HAPPY／PET SAD。
// 刻意不加 inline／static：pet.h 只被 firmware.ino 引用一次，protocol.cpp 用宣告連結到這裡，
// 兩邊才會共用同一份寵物狀態。
bool command(const char* arg) {
  int m = -1;
  if (strcmp(arg, "HAPPY") == 0) m = int(Mood::Happy);
  else if (strcmp(arg, "SAD") == 0) m = int(Mood::Sad);
  if (m < 0) return false;
  portENTER_CRITICAL(&requestLock);
  requestedMood = m;
  portEXIT_CRITICAL(&requestLock);
  return true;
}

// setup() 呼叫一次：在 core 0 建立寵物 task（主迴圈 loop() 跑在 core 1）
inline void begin() {
  if (xTaskCreatePinnedToCore(task, "pet", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    taskFailed = true;
  }
}

}  // namespace pet

#else  // ENABLE_PET == 0：全部變成空函式，行為與原本韌體相同
namespace pet {
inline void begin() {}
inline void feed(const ImuSample&, const ServoCtrl&, const Attitude&) {}
inline void poll() {}
}  // namespace pet
#endif
