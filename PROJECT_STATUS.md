# 專題進度

更新日期 2026-12-01（台北）。目前進度為 STEP 11，已實作 V6 的姿態角雜訊 **SIMULATION** 並通過雲端 headless 驗證。

## 已完成

- **軟體**：保留 V1～V5。V1 為 3D 姿態展示，V2 增加 Roll／Pitch／Yaw 滑桿，V3～V4 提供即時模擬與波形監看，V5 新增 CSV 記錄。這次驗證集中於 V6。
- **STEP 11**：V6 保留 V5 的 3D 載具、時間序列、FPS、CSV 與關窗寫檔流程。新增理想與估算曲線、雜訊開關、標準差滑桿、逐軸誤差與累計 RMSE。
- **硬體（使用者回報）**：第一軸 PWM 伺服控制、Serial 指令及自動循環測試已完成。本次雲端沒有連接硬體，這些功能未經本次實測。本儲存庫目前未包含可供重跑的韌體與硬體測試紀錄。

## 硬體配置與待整合項目

| 項目 | 規劃與狀態 |
| --- | --- |
| 控制器 | ESP32-WROOM-32 |
| 雲台與致動器 | 桌上型雙軸雲台，規劃 SG90／MG90S 伺服與 PWM 控制。第一軸完成狀態來自使用者回報，第二軸尚待整合 |
| 姿態感測 | MPU6050 六軸感測器，規劃使用 I2C。尚待整合與校正 |
| 通訊 | ESP32 與 Python 規劃透過 UART Serial。第一軸 Serial 指令已由使用者回報完成，Python 端對接及雙軸驗證待進行 |

## 執行 V6

```bash
python uav_attitude_v6.py --seed 42 --noise-std 2
python uav_attitude_v6.py --seed 42 --noise-std 2 --headless-frames 100
```

GUI 預設開啟高斯雜訊，標準差為 2°。使用 **Gaussian noise** 啟閉，並用 **Noise σ (deg)** 在 0～10° 調整標準差。也可加上 `--no-noise` 以無雜訊啟動。3D 模型跟隨估算角度。程式在腳本旁的 `logs/` 以含微秒的檔名獨占建立 CSV，並於視窗關閉或 headless 執行結束時關檔。

- `Time_s` 為經過秒數，V5 的 `Roll_deg`、`Pitch_deg`、`Yaw_deg` 欄位在 V6 代表理想角。
- 每軸 `*_Est_deg` 是理想角加上獨立、零均值的高斯雜訊，`*_Error_deg` 是估算角減理想角。
- 每軸 `*_RMSE_deg` 是本次執行至當前取樣的累計均方根誤差。切換雜訊或調整強度時會保留先前取樣。計算採完整精度，輸出固定三位小數。

## 已知限制與待驗證

- **SIMULATION** 使用角度層級的白雜訊，未建立 MPU6050 原始加速度、陀螺儀量測、漂移或實體校正模型。STEP 11 未加入互補濾波、TensorFlow、MediaPipe 或實體通訊。
- 固定種子可重現相同設定與取樣順序下的雜訊。headless 以固定 33 ms 步長取樣，可重現整份 CSV。GUI 取樣時間受事件迴圈影響。
- 雲端 Agg 驗證涵蓋 3D 資料更新、滑桿與開關回呼、繪製及模擬關窗。仍需在本機互動式 GUI 驗證視窗配置、滑鼠操作與原生關窗。

## 最新測試

2026-12-01，雲端 Python 3.12.14、NumPy 2.3.5、Matplotlib 3.10.8。使用環境既有套件，未驗證 `requirements.txt` 內的固定版本組合。

```bash
MPLBACKEND=Agg python -m unittest discover -s tests -v
```

4 項通過。確認零標準差及關閉雜訊時誤差與 RMSE 為零。固定種子的 3,000 筆誤差在各軸的均值距 0° 小於 0.15°、標準差距 2° 小於 0.15°，累計 RMSE 與獨立計算一致。另驗證控制項、比較曲線、3D 更新、CSV 的 13 個欄位與三位小數格式、相同種子輸出一致，以及模擬關窗與 headless 結束後檔案正常關閉。

## 後續路線

1. 在本機完成 V6 互動式 GUI 驗證。
2. 整合第二軸 PWM，驗證行程、零位及雙軸自動循環。
3. 整合 MPU6050 的 I2C 讀取與校正，再評估姿態估算及互補濾波。
4. 定義 UART 資料格式與錯誤處理，整合 Python 收集、回放與自動化驗證。

## 韌體 V1 驗證（2026-12-05）

以 Windows 上 Arduino IDE 內附的 Arduino CLI 1.6.0、Arduino-ESP32 core 3.3.12 編譯 ESP32 Dev Module。

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware
```

編譯成功。Flash 316,975 / 1,310,720 bytes（24%）；全域變數 RAM 23,880 / 327,680 bytes（7%）。

正式版尚未燒錄。待驗證項目包括兩款 IMU 的初始化、斷線恢復、UART 吞吐與 100 Hz 實測、零點及濾波誤差、伺服行程、Yaw 的校正係數和三個方向符號。12/3～12/5 報告的實測結果來自測試程式。

硬體驗證後，以同一環境及命令重新編譯，成功使用 Flash 316,987 bytes（24%）、全域變數 RAM 23,880 bytes（7%）。使用者已驗證 Pitch／Yaw 正負方向、陀螺儀量程調整、Pitch 校正及遲滯。實測細節見 [正式韌體 V1 硬體驗證](docs/TEST_REPORT_2026-12-05.md#正式韌體-v1-硬體驗證)。本次未重新燒錄或重測，其餘項目仍待驗證。
