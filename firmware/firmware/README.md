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
| `ANGLE P 10` | 以實際角度為目標，Pitch −40°～+30°，正值抬頭 |
| `ANGLE Y 10` | 以實際角度為目標，Yaw −40°～+40° |
| `RAW P 90`、`RAW Y 115` | 直接指定整數伺服命令 0～180，供校正使用 |
| `ZERO` | HOME 且 Pitch 趨近完成時才能執行；先回 `OK ZERO START`，完成時回 `OK ZERO` |
| `STATUS` | 顯示目標角度、伺服命令、IMU、WHO_AM_I、零點及陀螺儀偏移 |
| `STREAM ON`、`STREAM OFF` | 開關資料串流，開機預設關閉 |

串流欄位為 `$D,seq,time_ms,cmdP,cmdY,ax,ay,az,gx,gy,gz,roll,pitch`。序號從 0 起，按實際輸出行計數。目標與姿態是度，姿態相對 HOME；加速度為原始 counts，陀螺儀為扣偏移後的 counts（131 counts/(°/s)）。資料在校正完成後開始輸出，校正中或 IMU 無有效資料時暫停。

## 方向驗證

1. **YAW_SIGN**：固定底座，回 HOME 並下達小角度正值（例如 `ANGLE Y 5`）。從固定觀察方向確認轉動方向符合專題採用的正方向。如方向相反，將 `YAW_SIGN` 改為 −1 後重測。Yaw 比例暫用 0.52 °/命令度，需另用量具驗證。
2. **GYRO_PITCH_SIGN**：校正後開啟串流，以小角度緩慢抬頭，確認 `gy` 乘上符號後在抬頭過程為正，且 Pitch 最終為正。需要時反轉符號。
3. **GYRO_ROLL_SIGN**：Roll 沒有致動器。以安全方式手動傾斜固定好的測試組件或獨立 IMU，使加速度計 Roll（`atan2(ay,-az)`）增加；確認移動時 `gx` 乘上符號為正。調整後回 HOME 重做校正。

## 校正與實作說明

- Pitch 伺服命令下降時先多轉 20 命令度，等 500 ms 後再到位。先前實測未補償時遲滯約 3.5～5°，補償後約 2°。剩餘誤差可能來自伺服死區，仍待驗證。
- 雲台沒有 Roll 致動器，Pitch 與 Roll 使用單軸互補濾波，和 Python V7 的 `tilt_rates` 不同。濾波用實測 dt；I2C 逾時可能讓個別樣本錯過 100 Hz 排程。
- Yaw 角度模式可依公式超過伺服命令 180；RAW 模式仍限制在 0～180。兩種模式的 PWM 脈寬都受 500～2400 µs 限制。
- MPU6500 相容晶片另設定 0x1D。MPU6050 的加速度 DLPF 隨 0x1A 設定，避免對其寫入不適用的 0x1D。斷線恢復後回 HOME 並重新校正。
