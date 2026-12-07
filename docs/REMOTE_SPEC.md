# REMOTE_SPEC：手持遙控 V1（無線 ESP-NOW 為主、有線為備案）

> 給 Codex：從 `main`（已合併 PR #9，含 `servo.track()`、間隙補償與 PWM 節流）開新分支 `remote-control` 實作。先 commit 本規格，再實作。
> 遙控是**附加功能**，必須與主軸（雲台驗證：autotest、flight）完全分開。完成後先不要合併。
> 重要邏輯用繁體中文註解。
> **硬體現況**：S2 Mini 已在手上；遙控用的第二顆 GY-521 與按鈕**尚未到貨**。因此 S2 Mini 必須有「測試模式」，在沒有感測器的情況下送出模擬的手部角度，讓無線鏈路與控制邏輯今天就能實測。

## 0. 分開原則（最重要）

1. **主軸不受影響**：`REMOTE OFF`（開機預設）、遙控器沒開、或遙控器故障時，韌體行為、`$D` 資料行、autotest 與 flight 的結果必須與現在完全相同。
2. **開機不啟動無線**：主板開機時**不初始化 Wi-Fi／ESP-NOW，也不初始化 `Wire1`**。只有收到 `REMOTE ON` 才啟動對應的來源。
3. **韌體**：遙控邏輯全部放在新檔 `remote_input.h/.cpp`（必要時再拆 `remote_espnow.*`、`remote_wired.*`）；`config.h` 新增 `EnableRemote`（編譯開關，預設 true），設為 false 時遙控程式完全不編譯。既有檔案只允許加入「呼叫遙控模組」的最少幾行。
4. **來源可替換**：控制邏輯只認「手的 pitch、roll、按鈕、資料是否有效」這組輸入，不關心資料從哪裡來。ESP-NOW 與有線（`Wire1`）是兩個可替換的來源。
5. **S2 Mini 韌體獨立**：放在 `firmware/remote_s2mini/`，與主板韌體分開，各自編譯。
6. **Python**：不修改 `uav_hw_v8.py` 的既有功能；新增 `uav_remote.py`，以 import 方式重用 V8 的元件。V8 只允許最小修改（忽略 `$R` 行）。
7. **紀錄**：存 `logs/remote_*`（受 `.gitignore` 排除）；README 新增獨立段落。

## 1. 系統架構

```
無線（主要）：[GY-521 + 按鈕] → S2 Mini ～ESP-NOW 50 Hz～→ 主板 ESP32 → 控制邏輯 → servo.track() → 雲台
有線（備案）：[GY-521 + 按鈕] ──Wire1／GPIO──→ 主板 ESP32 → 控制邏輯 → servo.track() → 雲台
測試模式：    S2 Mini 產生模擬角度（不需感測器）～ESP-NOW～→ 主板（同上）
```

控制在**主板韌體**中完成，不經過電腦，沒有電腦也能操作；`uav_remote.py` 只負責顯示與紀錄。

## 2. 遙控器端：S2 Mini 韌體（`firmware/remote_s2mini/`）

### 硬體（LOLIN S2 Mini，ESP32-S2）

| 元件 | S2 Mini 腳位 |
|---|---|
| GY-521 VCC／GND | 3V3／GND |
| GY-521 SDA／SCL | GPIO33／GPIO35（請 Codex 確認為此板可用的 I²C 腳位，若不適合請改並在 README 註明） |
| 按鈕 | GPIO16 與 GND，`INPUT_PULLUP`，按下為 LOW（同上，請確認） |
| 板載 LED | 傳送中閃爍，用來確認在運作 |

- Arduino-ESP32 core 3.3.12，開發板選 LOLIN S2 Mini；README 寫明需開啟 USB CDC On Boot，以及燒錄失敗時「按住 0 再按 RST」進入下載模式。
- 供電：測試時接筆電 USB；展示時接行動電源。

### 模式

| 模式 | 行為 |
|---|---|
| `TEST`（預設，直到感測器到貨） | 不讀感測器。產生模擬角度：handPitch = 15°·sin(2π·0.2·t)、handRoll = 20°·sin(2π·0.1·t)；按鈕模擬為「按住 8 s、放開 2 s」循環。`sensorOK=1` |
| `IMU` | 讀 GY-521（WHO_AM_I 白名單 0x68／0x70），用與主板相同的加速度計公式算 pitch、roll，一階低通（時間常數約 0.15 s）；讀取失敗時 `sensorOK=0` |

- 模式切換：S2 Mini 的 USB 序列埠指令 `MODE TEST`／`MODE IMU`，並在 `config.h` 有預設值。
- 按鈕去彈跳在 S2 Mini 端完成（狀態持續 20 ms 才算數）。

### 傳送

- 每 20 ms（50 Hz）以 ESP-NOW **廣播**（FF:FF:FF:FF:FF:FF）送出一個封包。
- 固定 Wi-Fi 頻道（`REMOTE_CHANNEL`，預設 1），兩端相同；S2 Mini 不連任何 AP。
- 序列埠每秒印一行狀態（模式、送出數、目前角度），方便除錯。

### 封包格式（兩端共用定義，`__attribute__((packed))`）

| 欄位 | 型別 | 說明 |
|---|---|---|
| magic | uint16 | 固定值（例如 0x5552 'UR'），用來過濾別人的封包 |
| version | uint8 | 1 |
| flags | uint8 | bit0 按鈕按下、bit1 sensorOK、bit2 測試模式 |
| seq | uint16 | 遞增序號，主板用來計算漏包 |
| handPitch | int16 | 0.01° 為單位 |
| handRoll | int16 | 0.01° 為單位 |

主板只接受 magic、version、長度都正確的封包。

## 3. 主板端：`remote_input` 模組

### 指令

| 指令 | 行為 |
|---|---|
| `REMOTE ON` 或 `REMOTE ON ESPNOW` | 啟動 Wi-Fi（STA、不連 AP、固定頻道）與 ESP-NOW 接收；回 `OK REMOTE ON ESPNOW`；初始化失敗回 `ERR REMOTE ESPNOW`，主軸不受影響 |
| `REMOTE ON WIRED` | 初始化 `Wire1` 與遙控 IMU；回 `OK REMOTE ON WIRED`；失敗回 `ERR REMOTE IMU` |
| `REMOTE OFF` | 離開遙控模式，雲台維持目前位置；關閉 ESP-NOW／Wi-Fi（或 `Wire1`）；回 `OK REMOTE OFF` |
| `STATUS` | 原內容後附加 `REMOTE=OFF/ON/ERR SRC=ESPNOW/WIRED LINK=OK/LOST RX=封包數 RX_LOSS=漏包數 RSSI=最近值` |

### ESP-NOW 接收（重要：執行緒安全）

- 接收 callback 在 Wi-Fi 任務中執行，**callback 內只能做「檢查封包、複製到共用結構、記錄時間與 RSSI」**，不可呼叫 servo、Serial 或任何會阻塞的函式。
- 共用結構用 `portMUX` 臨界區或等效方式保護；主迴圈取出最新一筆再處理。
- 配對：預設接受第一個合法來源後**鎖定該 MAC**；`config.h` 可選擇指定 `REMOTE_PEER_MAC`。

### 有線來源（備案）

| 遙控器 | 主板 ESP32 |
|---|---|
| GY-521 VCC／GND | 3.3V／GND |
| GY-521 SDA／SCL | **GPIO25／GPIO26**（`Wire1`，100 kHz，`setTimeOut(50)`） |
| GY-521 AD0 | 不接（0x68，與雲台那顆在不同匯流排，不衝突） |
| 按鈕 | **GPIO27** 與 GND，`INPUT_PULLUP` |

有線來源在主板上計算角度、低通與去彈跳，輸出與 ESP-NOW 相同的輸入組。

### 控制邏輯（兩種來源共用，50 Hz，在主迴圈執行，不可阻塞取樣）

- **deadman**：
  - 按鈕**由放開變按下**的瞬間：記錄手當下的 pitch、roll 作為零點，並記錄雲台當下的目標作為起點（相對控制，手不需要先放平）。
  - 按住期間：雲台目標 = 起點 + 手相對零點的變化量。
  - 放開：雲台停在目前位置。
- **對應**：手前傾／後仰 → 雲台 **Pitch**（抬起前端＝抬頭為正）；手右傾／左傾 → 雲台 **Yaw**（右傾＝右轉為正）。比例 1:1，死區 ±2°，限制 Pitch −40～+30°、Yaw −40～+40°。方向常數 `REMOTE_PITCH_SIGN`、`REMOTE_ROLL_SIGN`（預設 +1），README 寫驗證方法。
- **輸出**：呼叫 `servo.track()`（沿用小數脈寬、Pitch 間隙補償與 PWM 每 20 ms 節流）。按住期間持續餵指令，TRACK 的 500 ms 看門狗不得誤觸發。
- **只在資料有效時控制**：`sensorOK=0` 視同放開按鈕。

### 斷線保護（failsafe）

- 超過 **200 ms** 沒有收到合法封包：`LINK=LOST`，視同放開按鈕，雲台停在目前位置，輸出一次 `WARN REMOTE LINK`。
- 連線恢復後**不可自動繼續控制**：必須看到按鈕再一次「由放開變按下」，才重新歸零並開始控制，避免雲台在恢復瞬間跳動。
- 有線來源：遙控 IMU 連續 5 次讀取失敗，輸出 `WARN REMOTE IMU`，同樣停住。
- 遙控模式中收到 `HOME`、`ANGLE`、`RAW`、`TRACK`：先自動 `REMOTE OFF` 再執行。

### 資料輸出

- 遙控模式時每 50 ms 額外輸出：`$R,序號,時間ms,src(E/W),handPitch,handRoll,button,active,link(0/1),rssi,rxLoss`
- `$D` 格式不變；cmdP、cmdY 反映遙控產生的目標。

## 4. Python：`uav_remote.py`

```
.venv\Scripts\python.exe uav_remote.py --port COM5            # 預設 ESP-NOW
.venv\Scripts\python.exe uav_remote.py --port COM5 --wired    # 有線備案
```

- 連線與握手同 V8（含重新校正流程），之後送 `REMOTE ON ESPNOW` 或 `REMOTE ON WIRED`。
- LiveView 標題 **「REMOTE | HARDWARE（實測）」**；目標線＝遙控產生的目標，實測線＝雲台 MPU6050。
- 狀態區塊：來源、連線狀態（OK／LOST）、RSSI、漏包率、手的 pitch／roll、按鈕（按住時顯示「控制中」）、是否為測試模式。
- 結束（關窗、Esc、Ctrl+C）：送 `REMOTE OFF`、`HOME`。
- 紀錄 `logs/remote_YYYYmmdd_HHMMSS/`：`raw.csv`、`remote.csv`、`events.csv`（含 LINK LOST／恢復時間點）、`report.md`（追蹤 RMSE、延遲估計、控制時長、`$D` 掉包、無線漏包率、斷線次數）、`plot.png`。
- V8 讀到 `$R` 行時必須**忽略，不計入 bad_lines**。

## 5. 測試（Codex 端）

- pytest：封包解析（magic／version／長度錯誤要拒收）、deadman 邊緣觸發、相對控制、死區、範圍限制、200 ms 斷線保護、**恢復後需重新按下才控制**、`$R` 解析、V8 忽略 `$R`。
- FakeDevice 增加遙控模擬（預錄手部角度序列，含斷線片段）。
- **回歸測試**：既有 pytest 全數通過；`EnableRemote = false` 可編譯；`REMOTE OFF` 時 FakeDevice 的 autotest、flight 結果不變。
- 兩份韌體都要編譯通過：主板（ESP32 Dev Module）與 S2 Mini（LOLIN S2 Mini），回報 Flash／RAM。

## 6. 硬體驗證（使用者實測）

**今天就能做（S2 Mini 測試模式，不需新零件）：**
1. 主板 `REMOTE ON`，S2 Mini 未開：`LINK=LOST`，雲台不動，主軸正常。
2. S2 Mini 開機（TEST 模式）：`LINK=OK`，雲台依模擬角度擺動；「放開」的 2 s 內雲台停住。
3. 拔掉 S2 Mini 電源：200 ms 內停住、出現 `WARN REMOTE LINK`；重新插上後，要等下一次模擬按下才恢復，且不跳動。
4. 遙控模式下 `$D` 零掉包；取樣率與 main 的 TRACK 模式相當（約 85 Hz 為已知限制）。用 `TIMING` 比較 `REMOTE ON` 與 `OFF`，確認開啟 Wi-Fi 沒有讓阻塞更嚴重。
5. `REMOTE OFF` 後跑一次 autotest，結果與之前一致。
6. S2 Mini 與主板相距約 1 m、3 m，記錄 RSSI 與漏包率。

**零件到貨後：**
7. GY-521、按鈕接上 S2 Mini，`MODE IMU`：手前傾、後仰、左右傾，雲台方向正確；放開停住。
8. 拔掉 S2 Mini 上 GY-521 的 SDA：`sensorOK=0`，雲台停住。
9. 有線備案：GY-521 改接主板 GPIO25／26、按鈕接 GPIO27，`--wired` 跑一次確認可用。

## 7. 完成後回報

1. 兩份韌體的編譯結果（含 `EnableRemote = false`）與 Flash／RAM
2. pytest 結果
3. 修改了哪些既有檔案、各改了幾行
4. S2 Mini 實際使用的腳位，以及燒錄步驟
5. 第 6 節「今天就能做」的操作步驟（給使用者照著做）
