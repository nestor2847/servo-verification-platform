# FIRMWARE_V1_SPEC：ESP32 雙軸雲台＋MPU6050 正式韌體規格

> 給 Codex：請依本規格在新分支 `firmware-v1` 的 `firmware/` 資料夾實作。
> 參考程式：`gimbal_imu_test.ino`（12/3～12/5 實測驗證過，參數以本檔為準）。
> 重要邏輯用繁體中文註解。完成後先不要合併。

## 1. 硬體

| 項目 | 設定 |
|---|---|
| 開發板 | ESP32-WROOM-32，Arduino-ESP32 core 3.x（筆電實測 3.3.12） |
| Yaw 伺服 | SG90，GPIO18 |
| Pitch 伺服 | MG90S，GPIO19 |
| MPU6050 | SDA GPIO21、SCL GPIO22，100 kHz，`Wire.setTimeOut(50)` |
| PWM | 50 Hz、16-bit；伺服命令 0～180 對應 1000～2000 µs（**不要改**，中心值是用這個對應校正的） |
| 脈寬安全限制 | 計算後的脈寬一律限制在 500～2400 µs |

## 2. 角度慣例（重要）

- 對外的指令與輸出一律使用**實際角度**（度），0 = HOME（正前方、水平）。
- **Pitch 正值 = 抬頭**（航空慣例）。實測：伺服命令變小 → 雲台抬頭。
- Yaw 正負方向尚未定義，請做成常數 `YAW_SIGN`（預設 +1），在 README 寫出驗證方法。

## 3. 實際角度 → 伺服命令（校正公式）

12/5 實測：伺服命令 30～180 之間，每 1° 命令實際轉 0.52°，偏離直線 ±0.5° 以內。

```
PITCH_DEG_PER_CMD = 0.52
pitchServo = 90 - pitchDeg / PITCH_DEG_PER_CMD     // 抬頭為正

YAW_SERVO_CENTER = 115                              // 重裝底座後的正前方
YAW_DEG_PER_CMD  = 0.52                             // 尚未實測，暫用 Pitch 的值
yawServo = YAW_SERVO_CENTER + YAW_SIGN * yawDeg / YAW_DEG_PER_CMD
```

| 軸 | 允許的實際角度 | 對應伺服命令（約） |
|---|---|---|
| Pitch | −40°（低頭）～ +30°（抬頭） | 167～32 |
| Yaw | −40° ～ +40° | 38～192 |

超出範圍回 `ERR RANGE`，伺服不動作。

## 4. 單向趨近（消除齒輪間隙）

- 只用於 Pitch。新的伺服命令**小於**目前命令時：先轉到 `新命令 − 20`（最低 0），等 500 ms，再轉到新命令。
- 新命令大於目前命令時直接轉過去。
- **不能用 `delay()`**，要用狀態機，不能中斷 100 Hz 取樣。
- 實測結果（寫進 README）：不處理時遲滯 3.5～5°；多轉 20 後約 2°，剩餘誤差推測為伺服死區。

## 5. MPU6050

- WHO_AM_I（0x75）白名單：0x68（MPU6050）、0x70（MPU6500 相容，本專題實測的模組）；其他值回 `ERR IMU`。
- 喚醒：0x6B = 0x00。DLPF：0x1A = 0x03；加速度 DLPF 另寫 0x1D = 0x03（兩種晶片都適用）。
- 連續 5 次讀取失敗：輸出 `ERR IMU`、兩軸回 HOME，執行 I2C bus recovery（SCL 手動打 9 個脈衝，再重新 `Wire.begin`），之後每秒重試。

## 6. 安裝方向（12/3 實測）

- HOME 時重力在 −Z（模組接近水平、晶片朝下）。Pitch 轉動時 ax 變化、ay 幾乎不變。
- 加速度計：`pitch = -atan2(ax, -az)`（加負號，讓抬頭為正）；`roll = atan2(ay, -az)`。
- 陀螺儀：Pitch 角速度用 gy，Roll 用 gx，Yaw 用 gz。正負號用常數 `GYRO_PITCH_SIGN`、`GYRO_ROLL_SIGN`（預設 +1），在 README 寫出驗證方法：抬頭時 Pitch 角速度應為正。

## 7. 零點校正

- 開機：Yaw 到 HOME；Pitch 以單向趨近到 HOME；等 2 秒；取 200 筆。
- 陀螺儀：平均值當偏移，之後每筆扣掉（實測每次開機偏移不同，差 30～60，所以每次開機都要做）。
- 加速度計：**不扣偏移**，只記下 HOME 時的 pitch0、roll0。輸出一律是相對 HOME 的角度。
- `ZERO` 指令可重做，必須在 HOME，否則回 `ERR ZERO not at HOME`。

## 8. 互補濾波

- 固定 100 Hz，用 `micros()` 排程，實際量測 dt。
- `alpha = exp(-dt / tau)`，tau = 0.5 s（與 Python V7 相同）。
- 第一筆用加速度計角度初始化。
- Pitch、Roll 各自用單軸公式：`angle = alpha * (angle + rate * dt) + (1 - alpha) * accelAngle`
- README 註明：雲台沒有 Roll 動作，所以用單軸公式簡化，與 V7 的 `tilt_rates` 不同。

## 9. UART 協定（921600 baud）

資料行（`STREAM ON` 時 100 Hz 輸出，角度保留 2 位小數）：

```
$D,序號,時間ms,cmdP,cmdY,ax,ay,az,gx,gy,gz,roll,pitch
```

`cmdP`、`cmdY` 是目前的**目標實際角度**（不是伺服命令）。

| 指令 | 說明 |
|---|---|
| `HOME` | 兩軸回 0° |
| `ANGLE P <度>` | Pitch 到指定實際角度（抬頭為正） |
| `ANGLE Y <度>` | Yaw 到指定實際角度 |
| `RAW P <命令>`、`RAW Y <命令>` | 直接送伺服命令 0～180（測試、校正用，仍套用單向趨近與脈寬限制） |
| `ZERO` | 重做零點校正 |
| `STATUS` | 目前角度、伺服命令、IMU 狀態、WHO_AM_I、pitch0、陀螺儀偏移 |
| `STREAM ON` / `STREAM OFF` | 開關資料行 |

回應：成功 `OK ...`；失敗 `ERR <原因>`（`ERR RANGE`、`ERR IMU`、`ERR UNKNOWN`、`ERR ZERO ...`）。

## 10. 程式架構

```
firmware/
├── firmware.ino      // setup() 與 100 Hz 排程，loop() 內不使用 delay()
├── config.h          // 所有腳位、中心、範圍、校正係數集中在這裡
├── servo_ctrl.*      // 角度換算、範圍檢查、單向趨近狀態機、脈寬限制
├── imu_mpu6050.*     // I2C、WHO_AM_I、DLPF、錯誤計數、bus recovery
├── attitude.*        // 零點校正、互補濾波
└── protocol.*        // 指令解析、資料行輸出
```

## 11. 完成後回報

1. 編譯結果、Flash／RAM 用量
2. 各檔案職責
3. README：接線表、指令表、三個正負號（YAW_SIGN、GYRO_PITCH_SIGN、GYRO_ROLL_SIGN）的驗證方法
