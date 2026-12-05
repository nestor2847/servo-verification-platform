# AI-UAV-Smart-Test-Platform
ESP32 UAV Attitude Simulation and Automated Validation Platform


## V8｜ESP32 雲台監看與驗證

在已啟用的專案 `.venv` 安裝開發依賴：

```powershell
pip install -r requirements-dev.txt
```

固定雲台底座、確認供電與行程，並關閉 Arduino Serial Monitor 或其他佔用序列埠的程式。將下列 `COM5` 換成 ESP32 的實際序列埠。開啟序列埠後等待 ESP32 回 HOME 並完成零點校正。

```powershell
python uav_hw_v8.py monitor --port COM5
python uav_hw_v8.py autotest --port COM5
python uav_hw_v8.py autotest --port COM5 --compare --targets -20 -10 0 10 20 --repeats 3
python uav_hw_v8.py yawtest --port COM5
python uav_hw_v8.py replay logs/autotest_YYYYmmdd_HHMMSS/raw.csv
python -m pytest -q
```

`monitor` 顯示最近 10 秒，終端機可輸入 `STATUS`、`ANGLE P 10` 等指令。測試會輸出 `results.csv`、`report.md` 與 `plot.png`，預設寫入 Git 忽略的 `logs/`。可用 `--out` 更改目錄，`--max-drop-rate` 以百分比輸入。自動測試的程序結束碼為 0（PASS）、1（FAIL）、2（操作錯誤）或 130（Ctrl+C）。Yaw 角度積分僅供參考。

`FakeDevice` 為離線模擬。硬體模式會標示實測，回放資料的來源應依原始紀錄辨識。規格見 [PYTHON_V8_SPEC.md](docs/PYTHON_V8_SPEC.md)。
