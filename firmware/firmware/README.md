# 正式韌體 V1｜ESP32 桌上型雙軸雲台

從 Arduino IDE 開啟 `firmware.ino`，開發板選 **ESP32 Dev Module**，使用 Arduino-ESP32 core 3.x。實體測試前先固定底座、確認行程與供電，並保持可立即斷電。

| 裝置 | 接線 |
|---|---|
| SG90 Yaw | 訊號 GPIO18 |
| MG90S Pitch | 訊號 GPIO19 |
| MPU6050／MPU6500 相容模組 | SDA GPIO21、SCL GPIO22、VCC 3.3 V |
| 電源 | 伺服使用符合額定規格的供電，並與 ESP32、IMU 共地 |

UART 使用 **921600 baud**，指令以 CR 或 LF 結尾。開機先回 HOME，完成單向趨近並靜置兩秒後，取 200 筆資料校正。看到 `OK ZERO` 後再發運動指令。

| 指令 | 功能 |
|---|---|
| `HOME` | 兩軸回 0° |
| `TRACK -15 30` | 同時設定 Pitch 與 Yaw 目標，Pitch −40°～+70°，Yaw −40°～+40°，略過 Pitch 單向趨近。成功無回應，錯誤回 ERR |
| `BACKLASH 8` | 即時設定 TRACK 抬頭方向補償，允許 0～15°，STATUS 顯示 BACKLASH |
| `ANGLE P 10` | 以實際角度為目標，Pitch −40°～+30°，正值抬頭 |
| `ANGLE Y 10` | 以實際角度為目標，Yaw −40°～+40°，從上往下看順時針為正 |
| `RAW P 90`、`RAW Y 115` | 直接指定整數伺服命令，Pitch −45～180，Yaw 0～180 |
| `ZERO` | HOME 且 Pitch 趨近完成時才能執行；先回 `OK ZERO START`，完成時回 `OK ZERO` |
| `STATUS` | 顯示目標角度、伺服命令、IMU、WHO_AM_I、零點及陀螺儀偏移 |
| `PET HAPPY`、`PET SAD` | 寵物模式開啟時顯示 PASS 或 FAIL 表情 |
| `STREAM ON`、`STREAM OFF` | 開關資料串流，開機預設關閉 |

串流欄位為 `$D,seq,time_ms,cmdP,cmdY,ax,ay,az,gx,gy,gz,roll,pitch`。序號從 0 起，按實際輸出行計數。目標與姿態是度，姿態相對 HOME；加速度為原始 counts，陀螺儀為扣偏移後的 counts（32.8 counts/(°/s)）。資料在校正完成後開始輸出，校正中或 IMU 無有效資料時暫停。

## 方向驗證

1. **YAW_SIGN = −1**。固定底座、回 HOME 後下達 `ANGLE Y 20`，從上往下看應為順時針（右轉為正）。原先 +1 時實測為逆時針。Yaw 比例改為 0.48 °/命令度，取自 yawtest 積分推估的 0.46～0.50 °/命令度，僅供參考，仍待用量具驗證。
2. **GYRO_PITCH_SIGN = −1**。校正後開啟串流，以小角度抬頭，確認實測 `gy` 為負，乘上 −1 後供濾波使用的 Pitch 角速度為正，且 Pitch 最終為正。
3. **GYRO_ROLL_SIGN = +1**：Roll 沒有致動器。以安全方式手動傾斜固定好的測試組件或獨立 IMU，使加速度計 Roll（`atan2(ay,-az)`）增加；確認移動時 `gx` 乘上符號為正。調整後回 HOME 重做校正。

## 校正與實作說明

- 陀螺儀量程為 ±1000°/s（0x1B = 0x10），靈敏度為 32.8 counts/(°/s)。MG90S 實測轉速約 370°/s，原 ±250°/s 量程曾飽和至 −32768。
- Pitch 伺服命令下降時先多轉 20 命令度，等 500 ms 後再到位。先前實測未補償時遲滯約 3.5～5°，補償後約 2°。剩餘誤差可能來自伺服死區，仍待驗證。
- 雲台沒有 Roll 致動器，Pitch 與 Roll 使用單軸互補濾波，和 Python V7 的 `tilt_rates` 不同。濾波用實測 dt，時間常數 τ 由 0.5 s 降為 0.2 s，以縮短轉動後的收斂時間。V8 校正組實測最長穩定時間由 2.85 s 降至 2.28 s，測試 PASS。I2C 逾時可能讓個別樣本錯過 100 Hz 排程。
- Yaw 角度模式可依公式超過伺服命令 180；RAW 模式仍限制在 0～180。兩種模式的 PWM 脈寬都受 500～2400 µs 限制。
- MPU6500 相容晶片另設定 0x1D。MPU6050 的加速度 DLPF 隨 0x1A 設定，避免對其寫入不適用的 0x1D。斷線恢復後回 HOME 並重新校正。

`TRACK` 適用於連續追蹤。它保留伺服命令與脈寬（µs）的小數，最後才換算為最近的 16-bit duty。以 50 Hz 及現有校正比例估算，1 個 duty 約為 0.305 µs、即約 0.029°，Pitch 整數命令每階約 0.52°。這是 PWM 指令解析度，實際行程仍受伺服死區與機構間隙影響。`ANGLE` 與 `RAW` 沿用原本的整數命令、脈寬換算與 Pitch 單向趨近。有效指令超過 500 ms 未更新時，保持當前輸出並只送一次 `WARN TRACK TIMEOUT`。接受 `HOME`、`ANGLE` 或 `RAW` 後退出追蹤。正常結束由 Python 送 HOME。IMU 故障仍沿用既有回 HOME 與復原流程。


TRACK 的 Pitch 原始目標增加時套用間隙補償（預設 2°），減少時歸零，持平時保留方向。TRACK Pitch 目標限制為 −40～+70°，+30° 以上僅供展示，尚未校正。ANGLE 上限維持 +30°。補償後換算成伺服 cmd，再套用獨立的 `PitchTrackCmdMin`／`PitchTrackCmdMax` 與既有脈寬限制。抬頭端 cmd −45 對應已實測的展示姿勢，低頭端以 0.52°／cmd 換算，對應 −40° 的 cmd 約 166.92。資料行 cmdP 維持原始目標。BACKLASH 設定只保存在 RAM，下次 TRACK 取用，設定本身不會移動伺服。ANGLE 與 TRACK 共用 Pitch 分段換算，抬頭和低頭目前均為 0.52°／cmd。ANGLE 仍四捨五入為整數 cmd，RAW 仍直接指定 cmd，Pitch 接受 −45～180，Yaw 接受 0～180。ANGLE 與 RAW 均保留 Pitch 單向趨近。


### TRACK 漸變與取樣診斷

補償預設 2°，`PitchTrackRampMs` 預設 300 ms。抬頭或低頭方向切換時，從當前補償值線性變化，避免瞬間跳動。PWM 以 50 Hz 更新。逾時時維持最後已寫入的輸出並停止推進漸變。`STATUS` 的 `TRACK_COMP` 是最後實際套用的 Pitch 補償（度），`OUT_P` 是最後已寫入 PWM 的 Pitch cmd，`BACKLASH` 是設定的補償值。

遙測採同步傳送。主迴圈依序取樣、格式化及寫入 UART，PWM 同樣在主迴圈處理。每軸獨立節流，兩次 ledcWrite 呼叫開始時間至少相隔 20 ms。等待時保留最新 duty，與已寫入值相同則略過。UART 忙時可延後下一次取樣。取樣排程仍跳過過期時槽，序號只在有資料列時遞增。這項取捨優先避免背景傳送佇列滿而成批遺失已有資料。

monitor 可送 `TIMING` 檢查從開機或上次 `TIMING RESET` 起至今的統計。耗時欄位都是最大單次耗時（微秒），`_MIN_US` 則是最短呼叫間隔，並無平均值。量測值含等待與任務被搶占的時間。

| 欄位 | 意義 |
|---|---|
| TRACK_US | 處理一條 TRACK 指令的最長時間 |
| POLL_US | 一次串列輪詢及其指令處理的最長時間 |
| PWM_US | 一次有呼叫 ledcWrite 的 flushPwm 最長總耗時，含兩軸檢查、驅動呼叫、診斷與輸出狀態更新 |
| PWM_P_US、PWM_Y_US | 各軸只包住單次 ledcWrite 呼叫的最大耗時，含驅動內等待 |
| PWM_P_GT1MS／GT5MS／GT20MS、PWM_Y_GT1MS／GT5MS／GT20MS | 各軸嚴格超過 1、5、20 ms 的累計次數，門檻可重疊 |
| PWM_WORST_AXIS／US／OLD／NEW | 兩軸最慢的單次 ledcWrite 的軸（P 或 Y）、耗時、前一次成功寫入的 duty、本次要求的 duty。尚無呼叫時軸為 - |
| PWM_P_N、PWM_Y_N | Pitch／Yaw 各自累計 ledcWrite 呼叫次數 |
| PWM_P_MIN_US、PWM_Y_MIN_US | reset 後同一軸相鄰兩次呼叫開始的最短間隔（微秒），少於兩次時為 0 |
| IMU_US | 一次 IMU 輪詢的最長時間 |
| FMT_US、TX_US | 單行遙測格式化與 Serial.write 各自的最長耗時 |
| SKIP | 累計跳過的 100 Hz 取樣時槽 |
| TX_DROP | 累計因格式化失敗或 API 回報短寫而未完整送出的列。此版沒有應用層 TX 丟棄佇列 |

`TIMING RESET` 會回 `OK TIMING RESET`，清空上述最大值及累計計數。既有資料流序號、伺服目標與校正狀態維持原樣。

用 TIMING RESET 清統計後，執行同一 flight 劇本並再查 TIMING。兩軸的非零 PWM_MIN_US 應皆至少 20,000。比較 PWM_P_US、PWM_Y_US、SKIP 及 flight 報告中的取樣率與掉包。RESET 只清計數，現有節流時間仍有效。
