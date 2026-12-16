# Servo Verification Platform 專題進度

公開版儲存庫為 nestor2847/servo-verification-platform，本機專案資料夾名稱為 servo-verification-platform。

更新日期 2026-12-06（Perth）。韌體 V1 與 Python V8 已整合，V8 經 PR #7 進入 main。桌上型雙軸雲台已實測姿態監看、Pitch 自動測試與校正比較。V7 繼續保留為六軸感測與互補濾波的模擬版本。

## 已完成

- **軟體**：保留 V1～V5。V1 為 3D 姿態展示，V2 增加 Roll／Pitch／Yaw 滑桿，V3～V4 提供即時模擬與波形監看，V5 新增 CSV 記錄。
- **STEP 11**：V6 保留 V5 的 3D 載具、時間序列、FPS、CSV 與關窗寫檔流程。新增理想與估算曲線、雜訊開關、標準差滑桿、逐軸誤差與累計 RMSE。
- **STEP 12**：V7 模擬三軸加速度與三軸角速度，並以 3D 模型、趨勢圖與 CSV 比較 Roll／Pitch 的理想值、加速度計傾角、陀螺儀積分與互補濾波。V6 保留供對照。
- **韌體 V1＋Python V8**：雙軸控制、MPU6050 相容模組、互補濾波及 100 Hz UART 已整合。V8 可接收資料、顯示目標與實測 3D 姿態、輸出 CSV、執行 Pitch autotest／校正比較與 Yaw 功能測試、回放實測資料。
- **實機驗證（使用者回報）**：約 3 分鐘收到 18,165 筆，100 Hz、零掉包，畫面 12.2 Hz。Pitch 與 Yaw 顯示方向正確，視角快捷鍵 1／2／3 切換順暢。連線未重開機，結束未卡住。固定零點路徑後，兩次 compare 均 PASS，已校正組 0° 平均誤差相差 0.071°，各目標最大差距 0.244°。[V8 實測報告](docs/TEST_REPORT_2026-12-05_V8.md)

## 目前硬體配置

| 項目 | 規劃與狀態 |
| --- | --- |
| 控制器 | ESP32-WROOM-32 |
| 雲台與致動器 | 桌上型雙軸雲台，Yaw 已由 SG90 換成金屬齒輪 MG90S，Pitch 保留 MG90S 並換新舵臂 |
| 姿態感測 | MPU6050 相容六軸模組（WHO_AM_I = 0x70），I2C 連線與零點校正已實測 |
| 通訊 | ESP32 與 Python V8 以 UART 921600 baud 傳輸 100 Hz 遙測並收發指令 |

## 執行 V6

```bash
python uav_attitude_v6.py --seed 42 --noise-std 2
python uav_attitude_v6.py --seed 42 --noise-std 2 --headless-frames 100
```

GUI 預設開啟高斯雜訊，標準差為 2°。使用 **Gaussian noise** 啟閉，並用 **Noise σ (deg)** 在 0～10° 調整標準差。也可加上 `--no-noise` 以無雜訊啟動。3D 模型跟隨估算角度。程式在腳本旁的 `logs/` 以含微秒的檔名獨占建立 CSV，並於視窗關閉或 headless 執行結束時關檔。

- `Time_s` 為經過秒數，V5 的 `Roll_deg`、`Pitch_deg`、`Yaw_deg` 欄位在 V6 代表理想角。
- 每軸 `*_Est_deg` 是理想角加上獨立、零均值的高斯雜訊，`*_Error_deg` 是估算角減理想角。
- 每軸 `*_RMSE_deg` 是本次執行至當前取樣的累計均方根誤差。切換雜訊或調整強度時會保留先前取樣。計算採完整精度，輸出固定三位小數。

## 執行 V7

```bash
python uav_attitude_v7.py --seed 42 --tau 0.5
python uav_attitude_v7.py --seed 42 --headless-frames 2000
```

- 加速度計將靜態比力投影至機體座標，以 g 為單位。陀螺儀將理想姿態的歐拉角變化率轉換成機體角速度，以 deg/s 為單位。兩者均疊加三軸固定偏移及高斯白雜訊，陀螺儀另有隨機漫步漂移。模型參數是示範值。使用 `--ideal-sensors` 可停用這些量測誤差。
- 互補濾波從加速度計傾角初始化，以陀螺儀預測下一個 Roll／Pitch，再用加速度計傾角修正。陀螺儀預測權重為 `exp(-dt/tau)`，預設時間常數為 0.5 秒。headless 固定每 33 ms 取樣。
- `logs/uav_v7_*.csv` 有 27 欄，包含取樣時間、六軸原始模擬量測、四組 Roll／Pitch，以及三種估算相對於理想值的逐筆誤差與累計 RMSE。3D 視圖的 Yaw 固定為 0°，CSV 僅保留 Z 軸角速度。MPU6050 的六軸量測缺少絕對航向參考。
- V7 採重力主導的簡化模型，未模擬平移加速度、振動、溫漂、量化或實體校正。歐拉角積分也有離散誤差及接近 ±90° Pitch 時的奇異點。

## 已知限制與待驗證

- **V6 SIMULATION** 使用角度層級的白雜訊，未建立 MPU6050 原始加速度、陀螺儀量測、漂移或實體校正模型。STEP 11 未加入互補濾波、TensorFlow、MediaPipe 或實體通訊。
- 固定種子可重現相同設定與取樣順序下的雜訊。headless 以固定 33 ms 步長取樣，可重現整份 CSV。GUI 取樣時間受事件迴圈影響。
- 雲端 Agg 驗證涵蓋 3D 資料更新、滑桿與開關回呼、繪製及模擬關窗。V7 的 Agg 測試另外驗證六軸量測、曲線繪製、CSV 與圖形清理。V7 的視窗、四組趨勢圖及 3D 模型已由使用者在筆電上目視確認。V6 的桌面 GUI，以及 V7 的滑鼠操作與原生關窗未包含於這次回報。

## 最新測試

2026-12-01，雲端 Python 3.12.14、NumPy 2.3.5、Matplotlib 3.10.8。使用環境既有套件，未驗證 `requirements.txt` 內的固定版本組合。

```bash
MPLBACKEND=Agg python -m unittest discover -s tests -v
```

8 項通過（V6、V7 各 4 項）。V7 驗證理想感測器的重力與角速度轉換、重力沒有 Yaw 參考、固定種子與漂移、累計 RMSE、CSV 與資源清理。種子 42、2,000 幀、預設時間常數的逐軸 RMSE 如下。結果適用於這組模擬條件。

| 方法 | Roll RMSE | Pitch RMSE |
| --- | ---: | ---: |
| 加速度計傾角 | 2.148° | 2.165° |
| 陀螺儀積分 | 7.898° | 5.264° |
| 互補濾波 | 0.688° | 0.893° |

V6 回歸測試確認零標準差及關閉雜訊時誤差與 RMSE 為零。固定種子的 3,000 筆誤差在各軸的均值距 0° 小於 0.15°、標準差距 2° 小於 0.15°，累計 RMSE 與獨立計算一致。另驗證控制項、比較曲線、3D 更新、CSV 的 13 個欄位與三位小數格式、相同種子輸出一致，以及模擬關窗與 headless 結束後檔案正常關閉。

2026-12-05（Perth）在 Windows 以既有 Python 3.12.10 環境執行 Agg 自動測試（PowerShell 設定 `$env:MPLBACKEND = "Agg"`，執行 `python -B -m unittest discover -s tests -v`），V6、V7 共 8 項通過。

## 後續路線

1. 完成 Yaw 功能測試、方向與角度比例驗證。
2. 實測 IMU 故障注入及匯流排復原，並比對原速回放與實際動作。
3. 評估低頭方向約 +0.9～+1.4° 的偏差，以及抬頭／低頭分開校正的效果。

## 韌體 V1 驗證（2026-12-05）

以 Windows 上 Arduino IDE 內附的 Arduino CLI 1.6.0、Arduino-ESP32 core 3.3.12 編譯 ESP32 Dev Module。

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware
```

編譯成功。Flash 316,975 / 1,310,720 bytes（24%）；全域變數 RAM 23,880 / 327,680 bytes（7%）。

正式版尚未燒錄。待驗證項目包括兩款 IMU 的初始化、斷線恢復、UART 吞吐與 100 Hz 實測、零點及濾波誤差、伺服行程、Yaw 的校正係數和三個方向符號。12/3～12/5 報告的實測結果來自測試程式。

硬體驗證後，以同一環境及命令重新編譯，成功使用 Flash 316,987 bytes（24%）、全域變數 RAM 23,880 bytes（7%）。使用者已驗證 Pitch／Yaw 正負方向、陀螺儀量程調整、Pitch 校正及遲滯。實測細節見 [正式韌體 V1 硬體驗證](docs/TEST_REPORT_2026-12-05.md#正式韌體-v1-硬體驗證)。本次未重新燒錄或重測，其餘項目仍待驗證。


## Python V8 驗證（2026-12-05，Perth）

新增硬體監看、Pitch autotest 與校正前後比較、Yaw 功能測試及 CSV 回放。規格見 [PYTHON_V8_SPEC.md](docs/PYTHON_V8_SPEC.md)。執行方式見 README。

在 Windows 的專案 `.venv` 執行 `python -B -m pytest -q`，pytest 9.2.0、Matplotlib Agg，27 項通過（含 V6／V7）。另以 FakeDevice、5 個目標、每組 3 次執行兩組 Pitch 校正比較，30/30 次穩定，PASS，掉包及壞資料行皆為 0，有效取樣率 100 Hz。以上為模擬。

待硬體驗證：COM 埠重開機／校正握手、持續 UART 吞吐與掉包、GUI／終端指令及關閉清理、Pitch 固定方向與穩定門檻、Yaw `YAW_GYRO_SIGN` 與反應時間。FakeDevice 未連接 ESP32。


### V8 即時圖表與序列埠修正（2026-12-05，Perth）

- Windows 專案 .venv 執行 `python -B -m pytest -q`，pytest 9.2.0、Matplotlib Agg，33 項通過。涵蓋 DTR／RTS 設定順序、STATUS／HOME／ZERO 握手、樣本標準差、關埠時佇列尾端資料，以及即時圖表與取樣分離。
- 以 FakeDevice 和 TkAgg 執行 `autotest --compare --live`，單一目標兩組各兩次，4/4 穩定、PASS。GUI 完成 55 次重繪後自動關閉。報告與 CSV 均為 1,714 筆有效資料，零掉包。以上為模擬。
- 待實測 Windows COM 埠的控制線行為、連線前兩種校正狀態、回 HOME 後關埠是否仍會抽動或卡住，以及開啟即時圖表時的串流品質與穩定判定。


### V8 3D 即時畫面（2026-12-05，Perth）

- Windows 專案 .venv 執行 `python -B -m pytest -q`，pytest 9.2.0、Matplotlib Agg，共 43 項通過。驗證姿態方向、模型重疊與色彩、視角保留、背景重繪及不同速度的回放時間軸。
- TkAgg 與 FakeDevice 模擬測試，monitor 為 12.80 Hz、autotest --compare --live 為 12.90 Hz，兩次均為 100 Hz 資料取樣及 0 掉包。autotest 4/4 次穩定、PASS。截圖存於本機忽略的 logs。
- 以 100 倍速驗證 21:41:33 compare 的 raw.csv 能播放至結尾，共 15,090 筆。尚待用原速與真實動作比對，以及確認實機的 Pitch、Yaw、長時間傳輸與滑鼠旋轉。


### V8 視角快捷鍵、繪圖限點與測試前校正

- 使用者回報前版實機驗證通過。抬頭與 Yaw 右轉方向正確，連線未重開機、結束未卡住，約 3 分鐘收到 18,165 筆、100 Hz、零掉包，畫面 12.2 Hz。
- Windows 專案 .venv 執行 `python -B -m pytest -q`，pytest 9.2.0、Matplotlib Agg，48 項通過。包含視角快捷鍵、繪圖限點、校正順序與報告欄位。
- 同一筆電的 FakeDevice／TkAgg monitor 對照使用約 10 秒預填資料及 6.5 秒顯示。最終一組由 11.96 Hz（42a3022）到 12.33 Hz（本次），均 100 Hz、零掉包。短測更新率會波動，尚未實機測量本次版本。


### 韌體濾波與 V8 回 HOME 校正路徑（2026-12-06，Perth）

- 使用者實測：τ 從 0.5 s 調為 0.2 s 後，已校正組最長穩定時間從 2.85 s 降至 2.28 s，結果 PASS。另兩次 0° 誤差為 +1.25° 與 +0.11°，懷疑 HOME 到達方向受遲滯影響。
- autotest（含 compare）校正前依序送 ANGLE P 30、等 1.5 秒、HOME、等 2 秒、ZERO。固定到達路徑是否改善零點重複性，仍待使用者實機複測。
- Windows 專案 .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q`，48 項通過。ESP32 Dev Module 以 Arduino-ESP32 core 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware`，成功，Flash 316,995 bytes（24%）、全域 RAM 23,880 bytes（7%）。


## V8 飛行姿態展示（flight-sim 分支）

- 韌體新增 TRACK，支援雙軸直接追蹤與逾時保位。Python flight 支援 24 秒劇本、鍵盤控制、LiveView 與 Pitch 動態追蹤報告。適用於桌上型雙軸雲台的姿態展示。
- Windows 專案 .venv 使用 Python 3.12.10、pytest 9.2.0 與 Matplotlib Agg 執行 `python -B -m pytest -q`，62 項通過，含原有 48 項。ESP32 Dev Module 使用 Arduino-ESP32 core 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware`，Flash 317,551 bytes（24%）、全域 RAM 23,880 bytes（7%）。
- FakeDevice／TkAgg 完成預設劇本，601 筆 TRACK、100 Hz 串流、零掉包，畫面 14.73 Hz。Pitch RMSE 0.497°、最大絕對誤差 3.001°、互相關延遲 40 ms，皆為模擬。
- 待實機驗證劇本平順度、Pitch 動態誤差與延遲、鍵盤各鍵方向與反應、通訊中斷看門狗及長時間掉包。正常結束送 HOME。


### TRACK 浮點 PWM 修正

- 使用者實機觀察到 TRACK 連續追蹤卡頓。TRACK 改為保留浮點命令及微秒脈寬，到 16-bit duty 才量化，標稱解析度約 0.029°／duty。ANGLE／RAW 沿用原整數路徑。
- 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q`，63 項通過。ESP32 Dev Module 使用 Arduino-ESP32 core 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 成功。Flash 317,803 bytes（24%），全域 RAM 23,880 bytes（7%）。編譯檢查兩軸 duty 細分、500～2400 µs 脈寬限制和既有 HOME duty。
- 本次未燒錄。改版後的劇本平順度和實際機構解析度仍待實機驗證。


### 飛行實測與 TRACK 間隙補償

- 已封存四組飛行劇本與一組 yawtest。使用者觀察抬頭少約 8～10°，舵盤螺絲鎖緊後一度堵轉過熱，調整後恢復。Yaw 功能測試 PASS、反應皆為 32 ms。詳見 [飛行實測報告](docs/TEST_REPORT_2026-12-06_FLIGHT.md)。
- TRACK 限抬頭方向補償，預設 8°；可用 BACKLASH 調至 0～15°。cmdP 仍記錄原始目標。Yaw 暫用 0.48°／命令度，待外部量具驗證。
- Windows 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q`，65 項通過。ESP32 Dev Module 以既有 Arduino-ESP32 core 3.3.12 編譯成功，Flash 318,147 bytes（24%）、全域 RAM 23,880 bytes（7%）。新版未燒錄，待實測機構行程、補償效果與 Yaw 回正。


### TRACK 補償漸變、取樣隔離與 Ctrl+C（2026-12-07，Perth）

- 12/7 實測 8° 補償的 Pitch RMSE 1.03°、最大誤差 3.36°，低於 7° 補償的 1.18°／5.03°，因此保留預設 8°。兩組補償紀錄分別為 79.26／78.08 Hz、序號連續、裝置最大間隔 37 ms。
- TRACK 補償改用 300 ms 連續漸變。LEDC 寫入及遙測格式化／UART 寫入已移到背景工作，TIMING 回報各段最長耗時與跳過時槽、傳送丟棄。舊紀錄無逐段耗時，確切阻塞點與新版實機 100 Hz 待驗證。
- Windows 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q`，71 項通過。以 FakeDevice／TkAgg 在 monitor 觸發 SIGINT，正常回報資料摘要及「已中止」，並嘗試送 STREAM OFF、HOME，裝置已關閉。
- ESP32 Dev Module、Arduino-ESP32 core 3.3.12 以 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯成功。Flash 319,487 bytes（24%）、全域 RAM 23,944 bytes（7%）。背景工作堆疊及佇列另使用執行期記憶體。未燒錄。


### 同步輸出回退與 TIMING RESET（2026-12-07，Perth）

- a18b08c 的 flight 實機有五個序號缺口，共 379 筆，與 TX_DROP 完全相符。最大間隔 1,750 ms，SKIP=0，TX_US=502,036，PWM_US=40,049。相同韌體不更新伺服的 monitor 約 90 秒取得 8,903 筆，100 Hz、零掉包、最大 10 ms。使用者已確認 Ctrl+C 無 traceback。
- 本機 Arduino-ESP32 3.3.12 預設 UART TX 軟體緩衝為 0。讀寫都經同一 Arduino UART mutex，IDF 寫入路徑還可能等待 TX FIFO。舊 PWM worker 的優先權高於同核心的 TX worker。LEDC 驅動的 duty 設定／更新包含臨界區，fade semaphore 僅在該通道的 fade 記錄存在時啟用。本專題未啟用 fade。舊最大值包含呼叫與排程等待，無法確認哪個等待點佔主要時間。
- 回退到同步傳送與同一迴圈的 PWM 寫入，移除會丟資料的兩個背景佇列。保留 300 ms 補償漸變與 Ctrl+C。TIMING RESET 清零，另拆分單軸 PWM、格式化及 UART 寫入最大耗時。UART 忙時可能延後取樣，需實機複測掉包及頻率。
- Windows 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q`，71 項通過。ESP32 Dev Module／Arduino-ESP32 core 3.3.12 以 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯成功，Flash 319,379 bytes（24%）、全域 RAM 23,960 bytes（7%）。未燒錄。


### PWM 各軸更新節流（2026-12-07，Perth）

- 使用者實機確認 6836f93 零掉包、84.64 Hz、最大間隔 40 ms，Pitch RMSE 1.10°，第 9 段漸變有效。PWM_P_US=37,972、PWM_Y_US=37,435、TX_US=46、FMT_US=275、IMU_US=1,761、SKIP=371、TX_DROP=0。
- 核對 Arduino-ESP32 3.3.12 與 ESP-IDF LEDC 實作，普通 duty 寫入在下一 PWM 週期生效，呼叫沒有為此輪詢等待週期邊界。驅動有臨界區，且 fade 啟用時有等待路徑，本專題未啟用 fade。37 ms 的確切等待來源仍待定位。[Arduino-ESP32 原始碼](https://github.com/espressif/arduino-esp32/blob/3.3.12/cores/esp32/esp32-hal-ledc.c) [ESP-IDF LEDC 說明](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html)
- 每軸只在 duty 改變且離上次呼叫已滿 20,000 µs 時寫入，等待期間保留最新目標。TIMING 新增各軸呼叫次數與起始間隔的最小值。資料輸出沿用同步方式。編譯檢查重複 duty、20,000 µs 門檻與 micros 回捲。
- Windows 專案 .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q`，71 項通過。ESP32 Dev Module／Arduino-ESP32 core 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 成功，Flash 319,547 bytes（24%）、全域 RAM 24,008 bytes（7%）。本機只偵測到藍牙 COM 埠，未燒錄，待實機比較 TIMING 與零掉包。

PWM 慢呼叫診斷分別記錄各軸單次 ledcWrite、整段 flushPwm、三個慢呼叫門檻與最慢一次的軸和 duty。ESP32 Dev Module／Arduino-ESP32 core 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 成功，Flash 320,027 bytes（24%）、全域 RAM 24,040 bytes（7%）。本次未燒錄。


## 手持遙控 V1（remote-control 分支）

- 主板預設關閉。ESP-NOW callback 只驗證及複製快照，主迴圈處理 deadman、角度與連線保護。有線 Wire1 連續讀取由獨立工作處理。S2 Mini 預設 TEST，Python 遙控監看與既有 autotest／flight 分開。
- ESP32 Dev Module／Arduino-ESP32 core 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware`。開啟遙控編譯成功，Flash 935,295 bytes、全域 RAM 47,788 bytes。另加 `--build-property compiler.cpp.extra_flags=-DENABLE_REMOTE=0` 編譯成功，Flash 320,075 bytes、全域 RAM 24,040 bytes。
- LOLIN S2 Mini 使用 `arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini` 成功，Flash 905,531 bytes、全域 RAM 74,572 bytes。
- Windows 專案 .venv、Matplotlib Agg，以 `python -B -m pytest -q` 執行 84 項通過，含原有 71 項及 FakeDevice 遙控斷線、重按與 CSV／報告回歸。C++ 編譯斷言另驗證封包格式、deadman、200 ms 邊界、死區與相對角度限制。
- 本次未燒錄或實機驗證。待測無線 TEST、斷線復連、距離與 RSSI、遙控 ON／OFF 取樣率比較、有線與 IMU。

S2 Mini IMU 模式依使用者確認的 90° 安裝預設交換 Pitch／Roll，腳位與方向符號維持。使用 Arduino-ESP32 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini`，成功，Flash 905,531 bytes、全域 RAM 74,572 bytes。新版未燒錄。


### 手持 IMU 角度修正

- 無線與 Wire1 共用加速度計公式、軸交換與 τ = 0.15 s 濾波。超過 80° 標為無效，回到範圍後須再次放開並按下。兩條路徑均提供每秒一次的 RAW 診斷。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware`，Flash 936,499 bytes、全域 RAM 47,860 bytes。`arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini`，Flash 905,955 bytes、全域 RAM 74,588 bytes。兩板編譯期斷言覆蓋固定輸入、軸交換、80° 邊界、角度正規化與收斂。
- Windows 專案 .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，84 項通過。未燒錄，待實機驗證平放、前傾與左歪方向、30 秒漂移及越界後重按。


### S2 Mini 模式記憶

- `MODE TEST`／`MODE IMU` 存入 NVS，缺少設定時使用 `DefaultTestMode`。板載 LED 在 TEST 約每秒閃 1 次，IMU 約每秒閃 4 次。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini` 編譯通過，Flash 907,755 bytes（69%）、全域 RAM 74,588 bytes（22%）。未燒錄，待用行動電源斷電重開，驗證模式恢復與 LED 閃爍。


### 遙控接收統計

- ESP-NOW callback 在既有臨界區內累計接收缺口與快照覆蓋。主迴圈輸出序號基準重設事件，`STATUS`、`$R`、`remote.csv` 與 `report.md` 分開記錄兩項統計。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯通過，Flash 936,679 bytes、全域 RAM 47,868 bytes。S2 也以 `arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini` 編譯通過，Flash 907,755 bytes、全域 RAM 74,588 bytes。編譯期測試涵蓋缺口、覆蓋、重複封包、16 位元繞回、遙控器重開及復連。
- Windows 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，85 項通過。未燒錄，待實機比對雲台靜止與運動時兩項計數。


### 手持感測器與按鈕診斷

- 兩條遙控路徑分開回報按鈕與感測器狀態，共用 0.25 g 動態判定、300 ms 動態寬限及 200 ms 濾波角度越界寬限。報告從 20 Hz 的 active 下降沿分類控制中斷。S2 Mini 另提供去彈跳計數。主板可接收舊版無線封包，完整資料需要兩板都更新。
- Arduino-ESP32 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 與 `arduino-cli compile --fqbn esp32:esp32:lolin_s2_mini:CDCOnBoot=default firmware/remote_s2mini` 均通過。主板 Flash 937,347 bytes、全域 RAM 47,956 bytes。S2 Mini Flash 908,319 bytes、全域 RAM 74,652 bytes。 編譯期測試驗證動態與越界門檻、按鈕診斷及感測器無效後的重按條件。
- Windows 專案 .venv 使用 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，89 項通過。未燒錄，待驗證實機快速揮動、越界後重新按下，以及按鈕與感測器各自的中斷計數。


### TRACK Pitch 伺服輸出界限

- 使用者目標維持 −40°～+30°。補償後伺服輸出在 cmd 12～約 166.92 之間限制，前者源自 ANGLE 預定位已使用的單向趨近，後者對應原本 −40° 的低頭行程。`STATUS` 的 `TRACK_COMP` 與 `OUT_P` 顯示實際補償及已寫入 cmd。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯通過，Flash 937,435 bytes、全域 RAM 47,972 bytes。編譯期測試確認預設補償下 +22°～+30° 的 cmd 與 duty 逐步變化、cmd 12 下限和低頭端界限。Windows 專案 .venv 執行 `python -B -m pytest -q -p no:cacheprovider`，89 項通過。待實機驗證端點追蹤及長時間持續輸出。


## MG90S 硬體與 Pitch 校正（2026-12-08 實測）

- Yaw 已從 SG90 換成金屬齒輪 MG90S。Pitch 更換舵臂後，HOME 機構姿態上仰約 30°，`pitch0` 約 +20°。依使用者實測，`ZERO` 校正後可正常量測相對角度。後續改善 HOME 的機構水平位置。此配置的 `roll0` 由 5.9° 降至約 0.1°。
- Flight 實測補償 8° 時，抬頭多衝約 6°，RMSE 2.563°；補償 2° 時多衝消失、RMSE 0.902°，因此預設改為 2°。
- Autotest 的 −20°／−10° 分別量到 −18.76°／−9.02°，正角度誤差 ≤0.33°，三次重複標準差 ≤0.06°。ANGLE 與 TRACK 共用正向 0.52°／cmd、負向 0.485°／cmd，保留原本的角度目標範圍。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯通過，Flash 937,487 bytes、全域 RAM 47,972 bytes。編譯期測試涵蓋正負角度換算、跨零補償與伺服界限。Windows 專案 .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，89 項通過。本次未燒錄，待以新係數重測低頭角度及低頭端點。


### 2026-12-09 低頭係數複測

- 低頭係數 0.485°／cmd 的 autotest 為 FAIL。−10° 量到 −11.1°，−20° 有一筆未在 3 秒內穩定。0° 與 +10° 較前一天整體偏移約 −0.4～−0.5°，組裝與歸零的日間變動與欲修正的約 1° 偏差同量級。低頭係數恢復為 0.52°／cmd，保留分段架構與預設補償 2°。
- Arduino-ESP32 3.3.12 執行 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 通過，Flash 937,431 bytes、全域 RAM 47,972 bytes。Windows 專案 .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，89 項通過。本次未燒錄。


## 寵物模式（pet-mode 分支）

- 移植已實機測試的 `pet.h`，沿用背景 OLED 動畫與 ISD1820 語音。啟用時保留 ESP-NOW 並拒絕 Wire1 有線遙控。autotest 報告完成後才使用獨立串列連線送 `RAW P -45` 與 `PET HAPPY`／`PET SAD`，支援 `--no-pet-pose`。下次 autotest 先回 HOME，再走原有歸零路徑。
- TRACK 與手持遙控的 Pitch 上限擴為 +70°，Pitch RAW 與 TRACK 的伺服命令下限為 −45。ANGLE 維持 +30° 的校正上限，Yaw RAW 下限維持 0。+30° 以上僅供展示。
- Arduino-ESP32 3.3.12 使用 `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/firmware` 編譯通過，Flash 959,075 bytes、全域 RAM 48,340 bytes。另加 `--build-property compiler.cpp.extra_flags=-DENABLE_PET=0` 編譯通過，Flash 937,463 bytes、全域 RAM 47,972 bytes。
- Windows .venv 以 Matplotlib Agg 執行 `python -B -m pytest -q -p no:cacheprovider`，92 項通過。合併版本未燒錄。待實機確認報告後重新開啟序列埠的展示流程與 Wire1 互斥。


### Yawtest 起始回位（2026-12-11）

- yawtest 完成既有零點檢查後送 HOME 並等 2 秒才開串流，避免從上一輪展示姿勢開始量測。已校正時沿用原零點。
- Windows 專案 .venv、Python 3.12.10、Matplotlib Agg 執行 `.venv\Scripts\python.exe -m pytest`，92 項通過。模擬測試確認回位指令的順序與等待時間。本次未燒錄，待在實機比較展示姿勢回位前後。


## 公開版 README 與 Python 依賴

- 公開版 README 的 repo 內連結與使用範例均已核對。`requirements.txt` 由公開版 .venv 的 `pip freeze` 產生。
- Windows、Python 3.12.10、Matplotlib Agg 執行 `.venv\Scripts\python.exe -m pytest`，92 項通過。此次為文件與套件清單更新，未燒錄。
