# 2026-12-10｜雙 MG90S 與寵物模式裝盒實測

## 1. 測試環境

- ESP32-WROOM-32，Pitch／Yaw 均使用 MG90S，Pitch 已換新舵臂。收納盒固定：是（底部未墊平）。
- 韌體 `dc6e7f9`，`ENABLE_PET=1`。Pitch 0.52°／cmd（抬頭與低頭相同）、Yaw 0.48°／cmd、BACKLASH 2.0°。
- 零點 `pitch0` 約 +17.5～+18.1°，`roll0` 約 −0.6～−1.0°；16:58 flight 的 `roll0` 為 −1.12°，是當日報告中最低的一筆。[16:58 flight][f1658]、[16:59 autotest][a1659]、[17:10 compare][cmp]

## 2. 試跑（寵物開啟）

- 16:57 第一次 flight 出現 `WARN TRACK TIMEOUT`（使用者回報畫面 0 幀）。事件檔留有警告，該次無 `report.md`；16:58 重跑正常。[16:57 事件檔][f1657]、[16:58 flight][f1658]
- 16:59 autotest PASS，15/15；最大絕對誤差 0.707°，99.99 Hz，最大間隔 20 ms，掉包 1 筆（0.014%）。[16:59 autotest][a1659]

### TIMING（三次完整讀值）

來源：使用者終端機輸出（以 pyserial 單行指令讀取，原始輸出未另存檔）。

**試跑（TIMING RESET 後含 16:57、16:58 兩次 flight）**

```text
OK TIMING TRACK_US=49 POLL_US=2561 PWM_US=37841 PWM_P_US=37831 PWM_Y_US=19920 IMU_US=1806 FMT_US=382 TX_US=42 SKIP=354 TX_DROP=0 PWM_P_N=197 PWM_Y_N=104 PWM_P_MIN_US=20000 PWM_Y_MIN_US=20004 PWM_P_GT1MS=180 PWM_P_GT5MS=152 PWM_P_GT20MS=124 PWM_Y_GT1MS=56 PWM_Y_GT5MS=27 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=37831 PWM_WORST_OLD=4431 PWM_WORST_NEW=4437
```

**17:04 flight**

```text
OK TIMING TRACK_US=44 POLL_US=2578 PWM_US=37806 PWM_P_US=37796 PWM_Y_US=37284 IMU_US=1820 FMT_US=372 TX_US=43 SKIP=468 TX_DROP=0 PWM_P_N=194 PWM_Y_N=101 PWM_P_MIN_US=20000 PWM_Y_MIN_US=20001 PWM_P_GT1MS=147 PWM_P_GT5MS=127 PWM_P_GT20MS=124 PWM_Y_GT1MS=62 PWM_Y_GT5MS=62 PWM_Y_GT20MS=60 PWM_WORST_AXIS=P PWM_WORST_US=37796 PWM_WORST_OLD=4431 PWM_WORST_NEW=4436
```

**17:07 flight**

```text
OK TIMING TRACK_US=65 POLL_US=2611 PWM_US=37774 PWM_P_US=37763 PWM_Y_US=19964 IMU_US=1829 FMT_US=404 TX_US=42 SKIP=311 TX_DROP=0 PWM_P_N=192 PWM_Y_N=100 PWM_P_MIN_US=20000 PWM_Y_MIN_US=20001 PWM_P_GT1MS=140 PWM_P_GT5MS=124 PWM_P_GT20MS=121 PWM_Y_GT1MS=15 PWM_Y_GT5MS=1 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=37763 PWM_WORST_OLD=4851 PWM_WORST_NEW=4842
```

`PWM_*_GT20MS` 累計各軸單次 `ledcWrite()` 呼叫耗時嚴格超過 20 ms 的次數；相鄰寫入呼叫的最短間隔另由 `PWM_*_MIN_US` 記錄。`SKIP` 累計主迴圈逾期時跳過的 100 Hz（每 10 ms）取樣時槽，每次輪詢只取一筆並累加 `slots - 1`。[PWM 計時](../firmware/firmware/servo_ctrl.cpp#L112)／[取樣排程](../firmware/firmware/firmware.ino#L25)／[SKIP 計數](../firmware/firmware/protocol.cpp#L14)

換算比例（GT20MS／寫入次數 N）

| 讀值 | Pitch | Yaw |
| --- | ---: | ---: |
| 試跑 | 124/197 = 63% | 0/104 = 0% |
| 17:04 | 124/194 = 64% | 60/101 = 59% |
| 17:07 | 121/192 = 63% | 0/100 = 0% |

三次讀值中，Pitch 單次 `ledcWrite()` 耗時超過 20 ms 的比例穩定在約 63%，屬於常態。「偶發阻塞」適用於本次的 Yaw 觀察：試跑和 17:07 都為 0%，17:04 升至 59%，同時取樣率降至 80.6 Hz。

阻塞根因尚未查明，12/11 凍結相關程式，列入未來工作。12/9 無 TIMING 紀錄，目前無法判斷阻塞與寵物 task 的關係。12/11 執行 `ENABLE_PET=0` 對照時一併讀取 TIMING。

## 3. 正式數據

### Flight（三次完成）

| 時間 | Pitch RMSE | 最大絕對誤差 | 取樣率 | 最大間隔／掉包 | 出處 |
| --- | ---: | ---: | ---: | --- | --- |
| 16:58（試跑重跑） | 0.817° | 3.200° | 85.31 Hz | 40 ms／0 筆 | [Flight 16:58][f1658] |
| 17:04 | 1.351° | 4.140° | 80.60 Hz | 40 ms／0 筆 | [Flight 17:04][f1704] |
| 17:07 | 0.943° | 3.100° | 87.11 Hz | 40 ms／0 筆 | [Flight 17:07][f1707] |

- 17:04 降至 80.60 Hz，`PWM_Y_GT20MS=60`、RMSE 1.351°。其餘兩次 `PWM_Y_GT20MS=0`、RMSE 約 0.82～0.94°。推測 Yaw `ledcWrite()` 偶發阻塞拖慢主迴圈，列為已知限制。Pitch 寫入阻塞為常態，見第 2 節。
- 排除 17:04，12/10 的 RMSE 較 12/9 的 0.64～0.69° 約高 0.2°。裝盒、零點與寵物 task 的影響尚未區分，待 12/11 以 `ENABLE_PET=0` 對照。[12/9 裝螢幕前][f1209a]、[12/9 裝螢幕後][f1209b]

### Pitch autotest 與 compare

| 時間／測項 | 判定／有效量測 | 最大絕對誤差 | 取樣率／掉包 | 出處 |
| --- | --- | --- | --- | --- |
| 16:59 autotest（試跑） | PASS／15/15 | 0.707° | 99.99 Hz／1 筆（0.014%） | [16:59 報告][a1659] |
| 17:08 autotest（正式） | PASS／15/15 | 0.710° | 100.00 Hz／0 筆 | [17:08 報告][a1708] |
| 17:10 autotest --compare | PASS／未校正與已校正各 15/15 | 未校正 10.536°；已校正 1.302° | 100.00 Hz／0 筆 | [17:10 報告][cmp] |

Compare 已校正段的 −20°／−10° 最大誤差為 1.302°／1.070°，較 17:08 單獨 autotest 的 0.710°／0.622° 各高 0.592°／0.448°，約 0.5°。推測測試順序改變齒隙位置，尚待驗證。[17:08 報告][a1708]、[17:10 報告][cmp]

### Yawtest

各列四步依序為右轉 +20°、回 HOME、左轉 −20°、回 HOME。

| 時間 | 判定／方向 | 反應時間（ms） | 陀螺儀積分（°） | 掉包 | 出處 |
| --- | --- | --- | --- | --- | --- |
| 17:13 | FAIL／首步方向不符，其餘正確 | 46／46／31／31 | +2.791／−9.458／−16.416／+16.607 | 0 筆 | [17:13 報告][y1713] |
| 17:16 | PASS／四步正確 | 47／16／31／16 | +16.626／−16.808／−18.039／+17.098 | 0 筆 | [17:16 報告][y1716] |
| 17:17 | FAIL／四步皆有轉動且方向正確 | 32／16／16／16 | +17.943／−16.748／−18.136／+16.604 | 1 筆（0.125%） | [17:17 報告][y1717] |

- 17:13 的 +20° 步驟初期量到反向轉動，積分僅約 +2.8°。較可能的原因是 yawtest 開始前未回 HOME，Pitch 仍停在 compare 結束後的展示姿勢（命令 `P≈+70°`、`OUT_P=-45`）。若實際上仰接近 70°，MPU6050 的陀螺儀 Z 軸與 Yaw 轉軸約成 70°，量到的 Yaw 角速度約只剩 `cos(70°) ≈ 34%`。以其他測次約 17～18° 的積分估計，預期約 6°，與實測 +2.8° 同量級；此投影可解釋幅度偏小，首段反向仍待驗證。第 2 步 HOME 時 Pitch 同時回正，可能影響積分，第 3、4 步正常。收納盒底板晃動列為次要假設。待 12/11 對照「`RAW P -45` 後執行 yawtest」與「`HOME` 後執行 yawtest」。[17:13 報告][y1713]、[17:16 報告][y1716]
- 17:17 只因掉包 1 筆（0.125%）超過 0.1% 門檻而 FAIL。約 800 筆的短測試在此門檻下等於零容忍；短測試門檻列為後續改善，本次維持 0.1%。[17:17 報告][y1717]

### 遙控（17:18）

`RX_LOSS` 3 筆（0.12%）、`RX_OVERWRITE` 570 筆。控制中斷 12 次，其中放開按鈕 11 次、感測器無效 1 次；`INVALID_RANGE=8`。RSSI 未在報告記錄。Pitch RMSE 4.951° 為跟手誤差，不作為精度指標。[17:18 遙控報告][r1718]

## 4. 換馬達前後對照

| 指標 | 舊基準（Yaw SG90） | 12/9 新硬體（寵物關，main `0fa1941`） | 12/10 新硬體（寵物開） |
| --- | --- | --- | --- |
| Autotest 判定／最大絕對誤差 | PASS 15/15、1.092° [舊報告][old-a] | PASS 15/15、0.703° [12/9 報告][a1209] | PASS 15/15、0.710° [17:08 報告][a1708] |
| Autotest 取樣率／最大間隔／掉包 | 100.00 Hz／10 ms／0 筆 [舊報告][old-a] | 100.00 Hz／10 ms／0 筆 [12/9 報告][a1209] | 100.00 Hz／10 ms／0 筆 [17:08 報告][a1708] |
| Autotest 校正前後比較（最大誤差） | 待填（指定舊來源未找到） | 待填（12/9 紀錄未找到） | 10.536° → 1.302° [17:10 報告][cmp] |
| Flight 對照：12/9 裝螢幕前 | RMSE 1.087°、最大誤差 4.700°、85.35 Hz、最大間隔 40 ms、0 掉包 [舊報告][old-f] | 0.691°／3.050°／85.41 Hz／40 ms／0 筆 [14:43 報告][f1209a] | 三次 RMSE 為 0.817°／1.351°／0.943°，詳見第 3 節 |
| Flight 對照：12/9 裝螢幕後（寵物關） | 同上舊基準 | 0.644°／3.160°／85.90 Hz／40 ms／0 筆 [15:32 報告][f1209b] | 同上三次紀錄 |
| Flight 未補償參考（RMSE／最大誤差） | 3.13°／11.14° [12/6 21:31][old-flight-doc] | 待填（12/9 紀錄未找到） | 本次使用補償 2° |
| Yawtest 判定／反應時間 | PASS，四步各 32 ms [舊報告][old-y] | PASS，四步各 32 ms [12/9 報告][y1209] | FAIL／PASS／FAIL，16～47 ms，詳見第 3 節 |
| Yawtest 陀螺儀積分角度 | +17.4°／−17.9°／−19.1°／+19.2° [舊報告][old-flight-doc] | +17.048°／−17.451°／−19.101°／+17.554° [12/9 報告][y1209] | 三次完整數據見第 3 節 |
| 遙控 RX_LOSS／RSSI | 待填（指定舊來源未找到） | 13 筆（0.53%）／報告未列 RSSI [12/9 報告][r1209] | 3 筆（0.12%）／報告未列 RSSI [17:18 報告][r1718] |
| TIMING | 待填（指定舊來源未找到逐項輸出） | 待填（12/9 紀錄未找到） | 三次完整終端機輸出見第 2 節 |

- 舊基準是 Yaw SG90、舊舵臂與 BACKLASH 8°。新硬體是 Yaw MG90S、新舵臂與 BACKLASH 2°。馬達與舵臂同時更換，改善無法單獨歸因於馬達。[舊 Yaw 規格][old-motor]
- 舊報告的 flight 延遲 50 ms、40 ms 為互相關估計，同一方法曾出現 0～130 ms。以 `raw.csv` 平移後找最小 RMSE 的約 70 ms 估計為準，各段約 10～110 ms；本表不做前後延遲比較。[舊 flight][old-f]、[12/6 flight][old-flight-doc]
- 12/9 原始報告未列韌體 commit，`0fa1941` 依指定的測試條件標示。已搜尋 `UAV_Project_sync` 的 Git 追蹤檔案及本機 `docs/`、`logs/`，未找到當日 compare、未補償 flight 或逐項 TIMING 紀錄。
- Yawtest 反應時間以約 16 ms 為刻度跳動，紀錄可見 16、31／32、46／47 ms。陀螺儀積分角度會漂移，僅供參考，不用於判定角度精度。[12/9 Yawtest][y1209]、[12/10 Yawtest][y1713]

## 5. 已知限制與觀察

- TRACK／遙控超過 +30° 的範圍尚未校正，僅供展示。
- 首次 flight 發生 TRACK timeout，重跑成功。17:04 疑似因 Yaw PWM 偶發阻塞降頻；裝盒、零點及寵物 task 的影響待 12/11 對照。
- yawtest 開始前未先回 HOME，autotest 則有此步驟。疑為測試前置條件缺漏，待 12/11 對照驗證後決定是否修正。
- Yawtest 短測試的掉包門檻與收納盒底部平整度列為後續改善。三份 12/10 yawtest 報告皆未提供停穩時間。

[old-a]: <C:/Users/nesto/UAV_baseline_old_motor/autotest_20261207_150311/report.md>
[old-f]: <C:/Users/nesto/UAV_baseline_old_motor/flight_20261207_150141/report.md>
[old-motor]: FIRMWARE_V1_SPEC.md#1-硬體
[old-flight-doc]: TEST_REPORT_2026-12-06_FLIGHT.md
[old-y]: ../logs/yawtest_20261206_214934/report.md
[a1209]: ../logs/autotest_20261209_144134/report.md
[f1209a]: ../logs/flight_20261209_144340/report.md
[f1209b]: ../logs/flight_20261209_153214/report.md
[y1209]: ../logs/yawtest_20261209_144525/report.md
[r1209]: ../logs/remote_20261209_144749/report.md
[f1657]: ../logs/flight_20261210_165722/events.csv
[f1658]: ../logs/flight_20261210_165801/report.md
[f1704]: ../logs/flight_20261210_170438/report.md
[f1707]: ../logs/flight_20261210_170726/report.md
[a1659]: ../logs/autotest_20261210_165959/report.md
[a1708]: ../logs/autotest_20261210_170859/report.md
[cmp]: ../logs/autotest_20261210_171023/report.md
[y1713]: ../logs/yawtest_20261210_171346/report.md
[y1716]: ../logs/yawtest_20261210_171605/report.md
[y1717]: ../logs/yawtest_20261210_171705/report.md
[r1718]: ../logs/remote_20261210_171846/report.md
