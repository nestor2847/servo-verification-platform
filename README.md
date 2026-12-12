# AI-UAV-Smart-Test-Platform
ESP32 UAV Attitude Simulation and Automated Validation Platform


## V8｜ESP32 雲台監看與驗證

在已啟用的專案 `.venv` 安裝開發依賴：

```powershell
pip install -r requirements-dev.txt
```

固定雲台底座、確認供電與行程，並關閉 Arduino Serial Monitor 或其他佔用序列埠的程式。將下列 `COM5` 換成 ESP32 的實際序列埠。V8 在開啟與關閉序列埠前都會將 DTR／RTS 設為 False。連線時先送 STATUS 檢查 ZERO=YES。尚未校正時會等待開機校正完成，或依狀態送 HOME、ZERO 並等待 OK ZERO。

```powershell
python uav_hw_v8.py monitor --port COM5
python uav_hw_v8.py autotest --port COM5
python uav_hw_v8.py autotest --port COM5 --compare --targets -20 -10 0 10 20 --repeats 3
python uav_hw_v8.py autotest --port COM5 --compare --live
python uav_hw_v8.py yawtest --port COM5
python uav_hw_v8.py replay logs/autotest_YYYYmmdd_HHMMSS/raw.csv --speed 1.0
python -m pytest -q
```

`monitor` 顯示 3D 雲台姿態和最近 10 秒的 Pitch／Roll／Yaw 命令趨勢，終端機可輸入 `STATUS`、`ANGLE P 10` 等指令。測試會輸出 `results.csv`、`report.md` 與 `plot.png`，預設寫入 Git 忽略的 `logs/`。可用 `--out` 更改目錄，`--max-drop-rate` 以百分比輸入。自動測試的程序結束碼為 0（PASS）、1（FAIL）、2（操作錯誤）或 130（Ctrl+C）。Yaw 角度積分僅供參考。

`autotest` 和 `--compare` 可加 `--live`，顯示相同的 3D 畫面及當前目標、重複次數與模式。測試完成會自動關窗。提早關窗會中止測試並嘗試關閉串流、回 HOME。樣本標準差採 ddof=1，有效量測少於兩筆時顯示 —。新產生的報告以關埠並收完佇列後的資料品質為準，與終端機及 raw.csv 採相同口徑。

`FakeDevice` 為離線模擬。硬體模式會標示實測，回放資料的來源應依原始紀錄辨識。規格見 [PYTHON_V8_SPEC.md](docs/PYTHON_V8_SPEC.md)。

3D 模型的實線為實測 Pitch／Roll，半透明虛線為目標姿態。兩架的 Yaw 都採命令值。可以拖曳旋轉視角，或按 `1` 切到斜上方（預設）、`2` 切到側面觀察 Pitch、`3` 切到正上方觀察 Yaw。畫面會標示目前視角，關窗後終端機顯示實際更新率。最近 10 秒的曲線每條最多繪製 300 點，CSV、穩定判斷與資料品質統計仍使用完整資料。回放按 raw.csv 的 PC 時間間距播放，`--speed 1.0` 為原速，播完保留最後畫面供檢視。畫面規格見 [PYTHON_V8_LIVEVIEW_SPEC.md](docs/PYTHON_V8_LIVEVIEW_SPEC.md)。

`autotest`（含 `--compare`）每次執行先送 `ANGLE P 30`，等 1.5 秒，再送 `HOME`，等 2 秒後送 `ZERO`，讓校正前的 HOME 都從同一側到達。收到 `OK ZERO` 確認校正完成後才開始測試，報告會記錄當次的 pitch0 與三軸陀螺儀偏移。校正時請保持雲台靜止。已校正的雲台在 `monitor` 連線時可以直接監看，如雲台曾被移動，請在 `HOME` 後輸入 `ZERO`。


## V8｜桌上型雲台飛行姿態展示

```powershell
python uav_hw_v8.py flight --port COM5 --scenario scenarios/basic_flight.json
python uav_hw_v8.py flight --port COM5 --interactive
```

請先更新支援 TRACK 的 ESP32 韌體。每次開始前依 V8 的固定路徑回 HOME 並重新校正。預設劇本約 24 秒，使用 cosine easing 平滑過渡，並以 25 Hz 送出 TRACK。

鍵盤模式可按 W 前進、放開 W 回正，S 煞車，A／D 左右轉，H 懸停，R 雙軸重設。空白鍵停止 TRACK 並送 HOME，Esc 結束。視角仍可用 1／2／3 切換。正常關窗會送 HOME；若程式意外中止或通訊中斷，韌體看門狗會保持當前位置。

輸出包含 raw.csv、events.csv、report.md、plot.png。報告以實測 Pitch 減目標 Pitch 計算追蹤誤差，互相關延遲僅為估計值。Yaw 是命令值且未納入誤差。TRACK 的動態誤差包含遲滯，與 autotest 定點精度採不同量測方式。詳見 [FLIGHT_SIM_SPEC.md](docs/FLIGHT_SIM_SPEC.md)。


在 monitor 可輸入 `BACKLASH 8`（0～15°）調整 TRACK 抬頭補償，再以 `STATUS` 確認。同一輪上電可從設定後的 monitor 切換到 flight，飛行報告開頭會記錄開始時的補償值。monitor 手動送 TRACK 不等待 ACK，指令逾時只顯示警告。鍵盤模式的報告圖用小標記表示按鍵時刻，劇本圖仍以底色區分各段。

Yaw 比例暫採 0.48°／命令度，取自陀螺儀積分推估，仍需外部量具驗證。[飛行與 Yaw 實測報告](docs/TEST_REPORT_2026-12-06_FLIGHT.md)


TRACK 抬頭補償預設 2°，方向反轉時以 300 ms 線性加減。Pitch 的 ANGLE 與 TRACK 共用分段換算，抬頭與低頭目前均為 0.52°／cmd。ANGLE 的 Pitch 目標維持 −40～+30°。主板 TRACK 及遙控可到 +70°，超過 +30° 的區間僅供展示，尚未校正。TRACK 補償後使用獨立的伺服界限。可用 `STATUS` 比對 `TRACK_COMP`（實際補償角度）與 `OUT_P`（已寫入的 Pitch cmd）。比較 monitor 與 flight 的取樣率時，可在 monitor 輸入 `TIMING` 查看從上電或上次 TIMING RESET 起的各階段最大耗時，以及累計跳過時槽和傳送失敗。可先送 TIMING RESET 清零，再測量同一趟。韌體以同步方式送出遙測，優先保留已取得的資料。Ctrl+C 會讓 GUI 在安全點退出，連線模式會嘗試送 STREAM OFF、HOME，關閉序列埠並印出資料摘要。


## 手持遙控 V1｜桌上型雲台

遙控由 ESP32 主板執行。主板開機為 REMOTE OFF，只有收到 REMOTE ON 才啟動指定來源。監看工具獨立於 autotest／flight。

```powershell
.venv\Scripts\python.exe uav_remote.py --port COM5
.venv\Scripts\python.exe uav_remote.py --port COM5 --wired
```

主板串列指令支援 REMOTE ON［ESPNOW／WIRED］、REMOTE OFF、STATUS。使用 Wire1 有線備案時須以 `ENABLE_PET=0` 編譯主板韌體。任何 HOME、ANGLE、RAW P／Y 或 TRACK 指令先接管並關閉遙控。監看視窗可用 Esc 或 Ctrl+C 結束，會送 REMOTE OFF、停串流、回 HOME。輸出儲存於 Git 忽略的 logs/remote_*。無線與有線使用相同的 deadman、相對角度及行程限制。

### 板卡與接線

| 裝置 | SDA | SCL | 按鈕接 GND |
| --- | --- | --- | --- |
| LOLIN S2 Mini（無線遙控） | GPIO33 | GPIO35 | GPIO16 |
| 主板 ESP32（有線備案，Wire1） | GPIO25 | GPIO26 | GPIO27 |

GY-521 使用 3.3 V／GND，AD0 使用預設 0x68。S2 Mini 板載 LED 為 GPIO15。S2 Mini 使用 USB 或行動電源供電。沒有已儲存的設定時，使用 `firmware/remote_s2mini/config.h` 的 `DefaultTestMode`（目前為 TEST，模擬時不需感測器或按鈕）。

在 S2 Mini 的 115200 baud USB 序列埠輸入 `MODE IMU` 使用手持感測器，或輸入 `MODE TEST` 切回模擬。指令會把模式寫入 NVS，下次用行動電源開機時會自動恢復。若出現 `WARN MODE NVS`，本次仍會切換，但重開後可能回到原設定；可重新送指令再儲存一次。

接行動電源時可用板載 LED 辨識模式。TEST 慢閃，約每秒 1 次；IMU 快閃，約每秒 4 次。LED 顯示的是模式，連線和感測器狀態請看串列輸出。

S2 Mini 與主板 Wire1 共用 `firmware/remote_hand_math.h`，手持參數在 `firmware/remote_hand_config.h`。手持感測器僅使用加速度計，公式為 `pitch = degrees(atan2(-ax, sqrt(ay² + az²)))`、`roll = degrees(atan2(ay, az))`。`REMOTE_SWAP_AXES` 預設為 `true`，對應 GY-521 在麵包板上旋轉 90°，讓手的 Pitch 取感測器 Roll，手的 Roll 取感測器 Pitch。主板方向係數維持 +1。角度依實際取樣間隔做 τ = 0.15 s 的一階低通，輸出正規化至 `[-180°, 180°)`。

加速度向量大小偏離 1 g 超過 `REMOTE_DYNAMIC_G_TOL`（預設 0.25 g）時，跳過該筆濾波，保留上一筆有效姿態。連續動態超過 `REMOTE_DYNAMIC_HOLD_MS`（300 ms）才判定無效。交換後任一軸的濾波角度絕對值超過 80° 持續 `REMOTE_OUT_OF_RANGE_MS`（200 ms）才判定無效，寬限期間維持前一次範圍內的角度。初始沒有有效姿態或 I²C 讀取失敗時，感測器狀態立即為無效。回到有效範圍後須先讓主板讀到按鈕放開，再按下才恢復控制。

`$R` 與 `remote.csv` 新增 `button_raw`（去彈跳後的實體按鈕，TEST 時為模擬按鈕）及 `sensor_ok`，原 `button` 保留感測器有效性遮罩。主板仍需按住、感測器有效、連線且就緒，並通過放開再按下的條件才會控制。報告依 20 Hz 的 `active` 下降沿將中斷分為斷線、感測器無效或放開按鈕。證據不足時列為無法判定。

S2 Mini 狀態行及主板 `STATUS` 提供 `DYN_HOLD`（動態樣本數）、`INVALID_RANGE`（超過越界寬限的樣本數）及 `INVALID_I2C`（讀取或初始化失敗次數）。S2 Mini 另顯示 `BTN_EDGES`（通過去彈跳的變化）和 `BTN_GLITCH`（被觀測到但未通過去彈跳的候選變化）。S2 Mini 計數從開機累計，Wire1 計數從本次啟用累計。請先更新主板再更新 S2 Mini。新版主板仍可接收舊版遙控器封包，但舊版缺少獨立的無效期間按鈕狀態及感測器計數。

可在 S2 Mini 的 USB 序列埠切至 `MODE IMU`，或在主板啟用 `REMOTE ON WIRED`，再送 `RAW ON` 開啟每秒一次的診斷、`RAW OFF` 停止。開機預設關閉。診斷從同一筆取樣輸出 `MS`（板上毫秒時間）、`AX/AY/AZ`（加速度計的有號原始計數）、`RAW_P/RAW_R`（交換後未濾波角度）、`P/R`（濾波角度，單位為度）與 `SENSOR_OK`（1 為有效）、`DYNAMIC`（1 為動態樣本）。無樣本時顯示 `RAW SENSOR=UNAVAILABLE`。

驗收時先比對無線與有線兩種來源。手持板面朝上平放時，P／R 應接近 0°；前傾時 P 為負，左歪時 R 為負；靜置 30 秒的每軸漂移應小於 1°。最後在固定的桌上型雲台驗證：短暫揮動時應保持上次有效角度，持續越界超過門檻時應停住，回到範圍內並持續按住時應保持停止，放開後重新按下才恢復控制。

ESP-NOW 兩端預設頻道 1，主板會鎖定第一個合法 MAC，或以 REMOTE_PEER_MAC 指定。配對只比對來源地址，廣播封包未加密。接收統計分為 `RX_LOSS`（ESP-NOW callback 沒收到的序號數）和 `RX_OVERWRITE`（無線或有線已接收、但主迴圈讀取前被覆蓋的快照數）。`STATUS` 的 `RX` 是已接收的總數，包含被覆蓋的快照。`$R` 在原有 `RX_LOSS` 後面追加 `RX_OVERWRITE`，Python 會把兩項寫入 CSV 與報告。舊版韌體的混合計數會在報告標明。

首次接收、超過 200 ms 後復連，或序號差超過 1000 時會重設基準，並記錄 `WARN REMOTE SEQ RESET` 至 `events.csv`。正常的 65535 → 0 繞回維持連續。接收端只知道哪些序號未到達，無法區分發送端送出失敗與空中遺失。

### 燒錄與上機確認

1. 主板用 Arduino IDE 選 ESP32 Dev Module，開啟 firmware/firmware/firmware.ino。S2 Mini 另開 firmware/remote_s2mini/remote_s2mini.ino，選 LOLIN S2 Mini 並將 USB CDC On Boot 設為 Enabled。兩板各選自己的序列埠，使用 Arduino-ESP32 3.3.12。S2 Mini 若無法進入燒錄，按住 0，按一下 RST，再放開 0，選重新出現的埠上傳。
2. 固定桌上型雲台，先保持 S2 Mini 斷電，再啟動 Python 監看。主板應顯示 LINK LOST、雲台保持不動。開啟 S2 Mini 後應顯示 LINK OK／TEST。測試模式需先經歷一次 2 秒的放開期，之後才會在按住的 8 秒區間控制。
3. 控制中拔掉 S2 Mini 電源，確認逾時停住並記錄 WARN REMOTE LINK。重新上電確認不會沿用上一次手勢，待下一個放開後的按下才恢復。
4. 分別在約 1 m、3 m 記錄 RSSI 與漏包率。使用 TIMING RESET、TIMING 對比遙控 ON／OFF 的耗時與 $D 掉包，並在 REMOTE OFF 後重跑同一組 autotest。
5. 有線測試在 OFF 後若立即重新打開，可能需等上一輪 Wire1 讀取完成後再送一次 REMOTE ON WIRED。

[手持遙控 V1 規格](docs/REMOTE_SPEC.md)

## 寵物模式

主板的 `ENABLE_PET` 預設為 1。OLED 與語音由另一核心負責，使用雲台既有的 IMU 資料。

| 動作 | 顯示與反應 |
| --- | --- |
| 雲台轉動 | 眼睛跟隨轉向 |
| 閒置時輕推 | 眼睛看向受推方向 |
| 閒置時碰觸 | 眼睛嚇一跳，ISD1820 播放語音 |
| 短時間連續碰觸 | 顯示頭暈 |
| 閒置約 10 秒 | 進入睡眠，碰觸後喚醒 |
| `PET HAPPY`／`PET SAD` | 顯示笑眼與 PASS，或下垂眼與 FAIL，維持 6 秒 |

| 模組 | 接線 |
| --- | --- |
| OLED SSD1306 128×64（I²C 0x3C） | VCC→3V3、GND→GND、SDA→GPIO25、SCL→GPIO26（Wire1） |
| ISD1820 | VCC→3V3、GND→GND、PLAYE→GPIO27 |

主板編譯使用 Adafruit SSD1306、Adafruit GFX Library、Adafruit BusIO。OLED 與 ISD1820 的腳位和有線備案共用，開啟寵物模式時 `REMOTE ON WIRED` 回覆 `ERR REMOTE WIRED DISABLED BY PET`。ESP-NOW 仍可使用。

手動展示時，可在 monitor 送 `RAW P -45`，再送 `PET HAPPY` 或 `PET SAD`，最後送 `HOME` 回位。執行 autotest 時，Python 先完成量測、關閉紀錄並產生報告，再以獨立串列連線送展示姿勢及 PASS／FAIL 表情。使用 `--no-pet-pose` 可跳過展示，舊韌體不支援時只顯示提示。下次 autotest 從 HOME 開始，再執行原有的固定路徑歸零。TRACK 和遙控的 +30° 以上、以及 `RAW P -45` 均僅供未校正的展示。

| `pet.h` 參數 | 預設值與用途 |
| --- | --- |
| `BumpGyroDps` | 80°／s，碰觸的角速度門檻 |
| `NudgeGyroDps` | 25°／s，輕推的角速度門檻 |
| `QuietMs` | 800 ms，目標角度停止改變後才啟用閒置互動 |
| `SleepAfterMs` | 10,000 ms，進入睡眠前的閒置時間 |
| `EyeYawSign` | −1，控制眼睛跟隨 Yaw 的左右方向 |
| `NudgeYawSign` | +1，可單獨反轉輕推時眼睛的左右方向 |
