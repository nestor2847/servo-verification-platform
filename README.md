# Servo Verification Platform

**以 ESP32 與 MPU6050 自動驗證「沒有位置回授」的伺服馬達：自動轉動、量測、判定 PASS／FAIL、產生報告。**

AIoT 職業訓練結訓專題（2026.12）｜作者：吳盈德

> 📹 **展示影片**：[YouTube｜自動檢測、動態追蹤、無線遙控、互動表情](https://www.youtube.com/watch?v=tdKaVmNk-Yw)

---

## 要解決的問題

小型伺服馬達（如 MG90S）只會「照指令轉」，**不會回報自己實際轉到哪裡**。每顆馬達的「脈衝寬度 ↔ 角度」對應都不完全一樣，加上齒輪間隙，實測下指令轉 20°，實際只轉了約 10°。

本專題在雙軸雲台上加裝姿態感測器當作「量尺」，自動量出誤差、校正，並以固定標準判定合格與否。

## 成果

| 項目 | 改善前 | 現在 | 說明 |
| --- | ---: | ---: | --- |
| 角度最大誤差 | 10.5° | **0.65～0.75°** | 找出實際比例 0.52°／格並校正（4 次 autotest，每次 15 點） |
| 零點重複性 | 1.14° | **0.07°** | 歸零前固定「先抬頭再回原點」，讓齒隙停在同一側 |
| 動態追蹤 RMSE | 3.13° | **0.79～0.94°** | 校正＋齒隙補償＋更換零件 |
| 齒隙補償量 | 8° | **2°** | 更換舵臂後機構間隙變小 |
| 無線漏包率 | 16%（量法錯誤） | **0.12%** | 原本把「被新封包覆蓋」誤算成漏包，拆分後約 2,500 包漏 3 包 |

測試報告：[`docs/TEST_REPORT_2026-12-10.md`](docs/TEST_REPORT_2026-12-10.md)、[`docs/TEST_REPORT_2026-12-12.md`](docs/TEST_REPORT_2026-12-12.md)，原始數據保存在 [`logs/`](logs/)。

## 系統架構

```mermaid
flowchart LR
    PC["電腦<br/>Python 測試程式<br/>送指令／判定／報告／3D 畫面"]
    ESP["ESP32-WROOM-32<br/>韌體 C++"]
    SERVO["MG90S ×2<br/>Pitch / Yaw"]
    IMU["MPU6050 相容模組<br/>裝在雲台頭部"]
    OLED["OLED 表情螢幕"]
    REMOTE["S2 Mini 遙控器<br/>＋ MPU6050"]

    PC <-->|"USB 序列埠 921600"| ESP
    ESP -->|PWM 50 Hz| SERVO
    IMU -->|I²C| ESP
    ESP -->|I²C（Wire1）| OLED
    REMOTE -->|ESP-NOW 50 Hz| ESP
```

**兩顆感測器的分工**：遙控器上的負責「下命令」（量手腕角度），雲台上的負責「驗收」（量雲台實際角度）。

## 功能

- **自動檢測（autotest）**：5 個目標角度 × 3 次，自動判定 PASS／FAIL，產生 `report.md`、原始資料與圖表
- **校正前後比較（autotest --compare）**：同一次測試先跑未校正、再跑校正後
- **動態追蹤（flight）**：照劇本連續動作，計算整段 RMSE，即時 3D 畫面
- **Yaw 功能測試（yawtest）**：檢查左右轉的方向與反應
- **無線遙控**：傾斜手腕控制雲台，具失效安全設計
  - 按住按鈕才動作，放開即停（deadman）
  - 0.2 秒收不到訊號判定斷線並停止
  - 重新連線後須重按按鈕，避免暴衝
- **互動表情**：OLED 表情在 ESP32 另一核心的獨立 task 執行，實測不影響量測

## 我解決過的問題

**1. 測試失敗，原因不在機構**
yawtest 第一步失敗，原以為是收納盒晃動。比對資料後發現上一個測試結束時雲台停在抬頭姿勢，下一個測試開始前沒有回原位，感測器隨頭部傾斜，只量到約三分之一的轉動。以舊程式**刻意重現失敗**確認原因後，改為測試前先回 HOME 並補上回歸測試，實機驗證通過。

**2. 用插樁數據找出取樣率瓶頸**
動態測試取樣率只有約 85 Hz（目標 100 Hz）。在韌體加入 TIMING 計數器，發現 Pitch 每次 `ledcWrite()` 約六成超過 20 ms，阻塞主迴圈；並以開關對照實驗確認與 OLED 表情 task 無關。

**3. 不依單次數據修改參數**
曾依一次數據把低頭比例改為 0.485，結果 autotest 反而失敗。比對多日數據後發現每日組裝與歸零本身就有約 0.5° 變動，與欲修正的量同級，因此改回 0.52。

## 已知限制

- **Yaw 沒有絕對角度**：MPU6050 無磁力計，Yaw 只能積分角速度，會漂移，因此只判斷方向與反應，不宣稱角度精度
- **PWM 寫入阻塞**：動態模式取樣率約 85 Hz，根因尚未查明
- **抬頭 +30° 以上未校正**：僅供展示，不列入精度數據
- **無堵轉保護**：伺服卡住時不會回報
- **量測基準未經外部驗證**：MPU6050 本身的準確度尚未以更精準的工具（如數位角度尺）交叉比對

## 下一步

- 以數位角度尺驗證 MPU6050 量測準確度
- 將馬達控制移到獨立 FreeRTOS task 或改用 MCPWM，解決寫入阻塞
- 比對指令角度與實測角度，加入堵轉保護
- 擴大測試範圍至 Pitch −40°～+30°

## 硬體

| 元件 | 說明 |
| --- | --- |
| 主控 | ESP32-WROOM-32（CP2102），Arduino-ESP32 core 3.3.12 |
| 伺服 | MG90S ×2：Yaw GPIO18、Pitch GPIO19；外部 5V 供電並與 ESP32 共地 |
| 姿態感測 | MPU6050 相容模組（WHO_AM_I 回傳 0x70）：SDA 21、SCL 22 |
| 顯示 | SSD1306 OLED 0.96"（0x3C）：GPIO25／26（Wire1） |
| 遙控器 | LOLIN S2 Mini＋GY-521：SDA 33、SCL 35、按鈕 GPIO16 |

## 使用方式

**韌體**：以 Arduino IDE 開啟 `firmware/firmware/firmware.ino` 燒錄至 ESP32；遙控器為 `firmware/remote_s2mini/`。

**測試程式**（Windows，Python 3.12）：

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt

.venv\Scripts\python.exe uav_hw_v8.py autotest --port COM5
.venv\Scripts\python.exe uav_hw_v8.py autotest --port COM5 --compare
.venv\Scripts\python.exe uav_hw_v8.py flight --port COM5 --scenario scenarios\basic_flight.json
.venv\Scripts\python.exe uav_hw_v8.py yawtest --port COM5
.venv\Scripts\python.exe uav_hw_v8.py monitor --port COM5
.venv\Scripts\python.exe uav_remote.py --port COM5

.venv\Scripts\python.exe -m pytest
```

## 開發方式

- **分工**：程式碼由 AI 工具（Codex）協助撰寫；我負責定義需求與規格、接線與燒錄、設計實驗、實機測試、分析數據與驗證結果
- **流程**：每個功能開分支開發，實測通過後以 Pull Request 合併；發表前設功能凍結
- **命名**：本專題最初以「無人機姿態模擬」為情境開發，部分 Python 檔名保留 `uav_` 前綴
