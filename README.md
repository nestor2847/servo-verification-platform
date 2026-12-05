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

3D 模型的實線為實測 Pitch／Roll，半透明虛線為目標姿態。兩架的 Yaw 都採命令值。可以拖曳旋轉視角，關窗後終端機顯示實際畫面更新率。回放按 raw.csv 的 PC 時間間距播放，`--speed 1.0` 為原速，播完保留最後畫面供檢視。畫面規格見 [PYTHON_V8_LIVEVIEW_SPEC.md](docs/PYTHON_V8_LIVEVIEW_SPEC.md)。
