# PYTHON_V8_SPEC：硬體接收與自動化驗證程式規格

> 給 Codex：請依本規格在新分支 `python-v8`（從 `main` 開出）實作 `uav_hw_v8.py` 與對應測試。
> 背景：`docs/TEST_REPORT_2026-12-05.md`、`firmware/firmware/README.md`（UART 協定）、`uav_attitude_v7.py`（介面風格）。
> 重要邏輯用繁體中文註解。完成後先不要合併。

## 1. 目標

1. 從 ESP32 讀取 `$D` 資料行，即時畫圖、存 CSV、計算掉包。
2. **一鍵自動測試**：Pitch 依序到多個角度，每個重複 3 次，判定 PASS／FAIL 並輸出報告。
3. **校正前後比較**（加做 A）：同一組角度，用「未校正」與「已校正」兩種方式各跑一次，輸出誤差比較。
4. 沒有硬體時，也能用錄下的 CSV 開發與測試。

## 2. 執行方式（argparse 子命令）

```
python uav_hw_v8.py monitor  --port COM5            # 即時監看＋存 CSV
python uav_hw_v8.py autotest --port COM5            # 自動測試（已校正，ANGLE 指令）
python uav_hw_v8.py autotest --port COM5 --compare  # 校正前後比較（加做 A）
python uav_hw_v8.py yawtest  --port COM5            # Yaw 功能測試
python uav_hw_v8.py replay   logs/xxx/raw.csv       # 讀 CSV 重畫圖（不需要硬體）
```

共用參數：`--port`（必填，replay 除外）、`--baud`（預設 921600）、`--out`（預設 `logs/`）。

## 3. 序列埠與協定（依韌體 V1）

- 鮑率 921600。
- **打開序列埠會讓 ESP32 重開機**（DTR/RTS 觸發），開機要約 5 秒完成 HOME 與零點校正。連線後：
  1. 印出「連線中，ESP32 重開機並校正，請勿觸碰雲台」。
  2. 等待 `OK ZERO`，最多 10 秒；沒等到就送 `STATUS`，若 `ZERO=YES` 也算完成。逾時則結束並說明原因。
- 用**背景執行緒**持續讀序列埠，資料放進 queue，主程式不會因讀取而卡住。
- 資料行：`$D,seq,time_ms,cmdP,cmdY,ax,ay,az,gx,gy,gz,roll,pitch`（13 欄）。欄位數不對或無法轉成數字的行，計入 `bad_lines`，不中斷程式。
- 送指令的函式 `send_command(text, timeout=2.0)`：送出後等待 `OK ...` 或 `ERR ...`（略過中間的 `$D` 行），回傳結果；逾時拋出例外。
- 程式結束（含 Ctrl+C）時送 `STREAM OFF`、`HOME` 再關閉序列埠。

## 4. 資料品質

- **掉包**：依 `seq` 計算跳號數與掉包率。
- **取樣率**：依 `time_ms` 計算實際平均間隔、最大間隔。
- 每次執行結束時印出：總行數、掉包數、掉包率、`bad_lines`、實際取樣率。

## 5. CSV

每次執行建立資料夾 `logs/<子命令>_YYYYmmdd_HHMMSS/`，內含：

- `raw.csv`：`pc_time,seq,time_ms,cmdP,cmdY,ax,ay,az,gx,gy,gz,roll,pitch`
- `events.csv`：送出的指令與回應（含時間），例如 `ANGLE P 10`、`OK ANGLE P 10.00`
- autotest 另有 `results.csv`、`report.md`、`plot.png`（見第 7 節）

## 6. monitor 模式

- matplotlib 即時圖，更新頻率約 10～20 Hz，顯示最近 10 秒：
  - 上圖：Pitch 目標（cmdP）與實測（pitch）
  - 下圖：Roll（應接近 0）
- 標題標示 **「V8 | HARDWARE（實測）」**，與 V7 的 SIMULATION 區分。
- 終端機可輸入指令（如 `ANGLE P 10`）直接轉送給 ESP32。

## 7. autotest 模式（核心）

### 測試流程

- 目標角度（實際角度，抬頭為正）：預設 `[-20, -10, 0, 10, 20]`，可用 `--targets` 修改。允許範圍 −40～+30。
- 每個角度重複 3 次（`--repeats`）。
- **固定接近方向**（實測遲滯約 1.7～2°，與方向有關）：每次先到預備位置 `ANGLE P 30`，等 1.5 秒，再送目標角度。這樣每次都從同一側到達，且與 12/5 校正表的量測方向一致。
- 從送出目標指令開始計時，判斷是否「穩定」：
  - 最近 0.5 秒內 pitch 的最大值減最小值 < 0.5°，且持續 1 秒 → 穩定。
  - 3 秒內沒穩定 → 該次記為「未穩定」。
- 穩定後取接下來 1 秒的 pitch 平均值作為實測值。

### 每次記錄

`target, repeat, measured, error(= measured − target), settle_time_s, settled(bool)`

### 每個角度統計

平均誤差、標準差（3 次實測值）、最大 |誤差|、平均穩定時間。

### 判定（門檻可用參數修改，預設如下）

| 項目 | 門檻 |
|---|---|
| 每個角度的 \|平均誤差\| | ≤ 3° |
| 每個角度的標準差 | ≤ 1° |
| 每次都在 3 秒內穩定 | 是 |
| 掉包率 | ≤ 0.1% |

全部通過才是 **PASS**；否則 **FAIL**，並列出未通過的項目。

### 輸出

- `results.csv`：每次的記錄。
- `report.md`：測試時間、韌體 STATUS 回應（含 WHO_AM_I、pitch0、陀螺儀偏移）、每個角度的統計表、PASS／FAIL、資料品質。
- `plot.png`：整段測試的目標 vs 實測時間圖。
- 終端機最後印出摘要與 PASS／FAIL。

## 8. 校正前後比較（`--compare`，加做 A）

- **未校正**：假設「命令 1° = 實際 1°」，送 `RAW P <90 − θ>`（限制在 0～180）。
- **已校正**：送 `ANGLE P θ`（韌體內建校正公式）。
- 兩種方式用相同的目標、次數、接近方向（預備位置分別用 `RAW P 60` 與 `ANGLE P 30`）。
- `report.md` 加一張比較表：每個角度「未校正誤差 vs 已校正誤差」，以及整體最大 |誤差| 的改善。
- `plot.png` 加一張圖：x = 目標角度，y = 實測角度，畫出兩組資料與 y = x 理想線。

## 9. yawtest 模式（只驗證功能，不驗證絕對角度）

MPU6050 沒有磁力計，Yaw 只驗證「有轉、方向對、反應時間」：

- 依序送 `ANGLE Y 20`、`HOME`、`ANGLE Y -20`、`HOME`，每次等 2 秒。
- 用 gz（已扣偏移，32.8 counts = 1°/s）判斷：
  - 有轉：|gz| 超過 20°/s。
  - 方向：gz 乘上常數 `YAW_GYRO_SIGN`（預設 +1，需實測確認）後，正角度指令應為正。
  - 反應時間：從送出指令到 |gz| 超過 20°/s 的時間。
  - 參考值：把 gz 積分得到旋轉角度，報告中標明「陀螺儀積分，僅供參考，會漂移」。
- 輸出 PASS／FAIL 與報告（格式同 autotest）。

## 10. replay 模式

讀取 `raw.csv`，畫出與 monitor 相同的圖，並計算資料品質。用來在沒有硬體時開發與檢查。

## 11. 測試（pytest，不需要硬體）

`tests/test_v8.py`，使用 matplotlib Agg：

- 解析：正常行、欄位數錯誤、非數字、`OK`／`ERR` 行。
- 掉包計算：連續、跳號、多處跳號。
- 穩定判斷：會穩定、3 秒內不穩定、雜訊在門檻邊緣。
- 統計與 PASS／FAIL 判定：剛好在門檻、超過門檻。
- `FakeDevice`：模擬 ESP32 的指令回應與 `$D` 輸出（例如用一階延遲模擬伺服移動），讓 autotest 流程能在沒有硬體時完整跑一次。

## 12. 其他

- 只用現有套件（numpy、matplotlib、pyserial）；若需新增套件須先說明理由並更新 `requirements.txt`。
- 不修改韌體、V1～V7 檔案。
- README 新增 V8 使用說明；`PROJECT_STATUS.md` 更新 V8 狀態。
- 報告與文件中一律區分「模擬」與「實測」。

## 13. 完成後回報

1. pytest 結果
2. 用 FakeDevice 跑一次 autotest 的輸出範例（終端機摘要與 report.md）
3. 規格中有疑問或做了不同決定的地方
4. 需要在硬體上驗證的項目清單
