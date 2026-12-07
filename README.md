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


TRACK 抬頭補償預設 8°，方向反轉時以 300 ms 線性加減。比較 monitor 與 flight 的取樣率時，可在 monitor 輸入 `TIMING` 查看從上電或上次 TIMING RESET 起的各階段最大耗時，以及累計跳過時槽和傳送失敗。可先送 TIMING RESET 清零，再測量同一趟。韌體以同步方式送出遙測，優先保留已取得的資料。Ctrl+C 會讓 GUI 在安全點退出，連線模式會嘗試送 STREAM OFF、HOME，關閉序列埠並印出資料摘要。
