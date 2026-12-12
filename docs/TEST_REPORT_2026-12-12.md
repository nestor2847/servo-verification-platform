# 2026-12-12｜Yawtest 回位驗證與寵物開關對照

## 測試環境

- 盒底墊厚紙板，雲台重新固定。16:03 裝好並 ZERO 後，`roll0=0.00°`（12/10 約 −1.0°），`pitch0=19.38°`。當日各正式報告的 `pitch0` 約 +19.4～+19.7°，其中 16:39 記錄為 +19.75°。[16:03 校正事件][zero-setup]、[12/10 報告][dec10]、[16:39 flight][flight-on1]
- 約 17:00 拔插電源並重燒後，`roll0` 約 −0.39°～−0.45°，之後維持在附近。推測拔插電源時雲台輕微移位；ZERO 扣除新的零點，預期不影響相對角度量測。[重燒後校正事件][zero-after]
- 韌體 `dc6e7f9`。修正後的 Python 為 `11426bb`，yawtest 在開串流前先回 HOME。16:05 和 16:06 的前置條件對照使用舊程式。
- 寵物關閉對照（17:01、17:12）使用 `dc6e7f9`，本機暫將 `config.h` 的 `ENABLE_PET` 改為 0，未提交。依使用者回報，測完已改回 1 並重燒，OLED 表情正常運作。已確認 `git status` 無 `config.h` 修改。

## Yawtest 前置條件驗證

四步積分依序為右轉 +20°、回 HOME、左轉 −20°、回 HOME。積分角度僅供參考。

| 時間 | 起始姿勢 | 程式 | 結果 | 四步積分（°） | 出處 |
| --- | --- | --- | --- | --- | --- |
| 16:05 | Autotest 後的抬頭展示姿勢 | 舊程式 | FAIL，第一步方向不符 | +3.297／−7.916／−18.067／+17.439 | [16:05 yawtest][yaw-old-posed] |
| 16:06 | HOME | 舊程式 | PASS | +18.434／−16.603／−18.700／+17.408 | [16:06 yawtest][yaw-old-home] |
| 16:36 | 抬頭展示姿勢，開串流前自動回 HOME | 新程式 `11426bb` | PASS | +18.456／−16.177／−18.986／+17.369 | [16:36 yawtest][yaw-new]、[回位事件][yaw-new-events] |

重新固定、墊平盒底後，舊程式仍在抬頭姿勢重現 12/10 17:13 的 FAIL，回 HOME 後即通過；新程式從相同展示姿勢啟動也通過。對照確認起始姿勢是可重現的失敗條件，回位修正已實機驗證。盒底晃動可排除為重現此失敗的必要條件。[12/10 報告][dec10]

## Autotest（新機構）

| 時間 | 判定 | 最大絕對誤差 | 出處 |
| --- | --- | ---: | --- |
| 16:04 | PASS，15/15 | 0.648° | [16:04 autotest][auto1] |
| 16:35 | PASS，15/15 | 0.746° | [16:35 autotest][auto2] |

重新安裝後，兩次最大誤差約 0.65～0.75°。差約 0.10°，依本次觀察仍屬自然變動。

## 寵物開關對照（flight 各兩次）

| 模式 | 時間 | Pitch RMSE | 最大絕對誤差 | 取樣率 | 掉包 | 出處 |
| --- | --- | ---: | ---: | ---: | --- | --- |
| 寵物開 | 16:39 | 0.935° | 4.370° | 85.45 Hz | 0 筆 | [16:39 flight][flight-on1] |
| 寵物開 | 16:42 | 0.908° | 4.690° | 85.22 Hz | 0 筆 | [16:42 flight][flight-on2] |
| 寵物關（`ENABLE_PET=0`） | 17:01 | 0.915° | 3.900° | 86.18 Hz | 0 筆 | [17:01 flight][flight-off1] |
| 寵物關（`ENABLE_PET=0`） | 17:12 | 0.786° | 3.650° | 84.70 Hz | 1 筆（0.049%） | [17:12 flight][flight-off2] |

### 四次 TIMING 原文

來源：使用者終端機輸出，未另存檔。

**寵物開 #1**

```text
OK TIMING TRACK_US=47 POLL_US=2631 PWM_US=37819 PWM_P_US=37810 PWM_Y_US=19959 IMU_US=1841 FMT_US=371 TX_US=67 SKIP=351 TX_DROP=0 PWM_P_N=194 PWM_Y_N=102 PWM_P_MIN_US=20000 PWM_Y_MIN_US=20001 PWM_P_GT1MS=144 PWM_P_GT5MS=128 PWM_P_GT20MS=124 PWM_Y_GT1MS=19 PWM_Y_GT5MS=3 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=37810 PWM_WORST_OLD=4431 PWM_WORST_NEW=4436
```

**寵物開 #2**

```text
OK TIMING TRACK_US=44 POLL_US=2594 PWM_US=37818 PWM_P_US=37808 PWM_Y_US=19926 IMU_US=1831 FMT_US=388 TX_US=66 SKIP=358 TX_DROP=0 PWM_P_N=194 PWM_Y_N=102 PWM_P_MIN_US=20001 PWM_Y_MIN_US=20000 PWM_P_GT1MS=150 PWM_P_GT5MS=131 PWM_P_GT20MS=124 PWM_Y_GT1MS=23 PWM_Y_GT5MS=7 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=37808 PWM_WORST_OLD=4431 PWM_WORST_NEW=4436
```

**寵物關 #1**

```text
OK TIMING TRACK_US=37 POLL_US=2211 PWM_US=38020 PWM_P_US=38018 PWM_Y_US=19928 IMU_US=1788 FMT_US=266 TX_US=34 SKIP=335 TX_DROP=0 PWM_P_N=193 PWM_Y_N=102 PWM_P_MIN_US=20009 PWM_Y_MIN_US=20005 PWM_P_GT1MS=132 PWM_P_GT5MS=125 PWM_P_GT20MS=123 PWM_Y_GT1MS=15 PWM_Y_GT5MS=1 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=38018 PWM_WORST_OLD=4431 PWM_WORST_NEW=4436
```

**寵物關 #2**

```text
OK TIMING TRACK_US=28 POLL_US=2224 PWM_US=37974 PWM_P_US=37971 PWM_Y_US=19923 IMU_US=1795 FMT_US=264 TX_US=56 SKIP=368 TX_DROP=0 PWM_P_N=194 PWM_Y_N=102 PWM_P_MIN_US=20000 PWM_Y_MIN_US=20004 PWM_P_GT1MS=152 PWM_P_GT5MS=139 PWM_P_GT20MS=124 PWM_Y_GT1MS=51 PWM_Y_GT5MS=21 PWM_Y_GT20MS=0 PWM_WORST_AXIS=P PWM_WORST_US=37971 PWM_WORST_OLD=4900 PWM_WORST_NEW=4894
```

### 結論

- 四次 Pitch `ledcWrite()` 超過 20 ms 的比例皆約 64%（124/194、124/194、123/193、124/194）。關閉寵物 task 後仍然重現，為韌體的已知限制。四次 Yaw 均未出現超過 20 ms 的寫入。
- 寵物開的平均 RMSE 約 0.92°，關閉約 0.85°。差約 0.07°，小於關閉組內的約 0.13° 變動，本次無法辨識寵物 task 對 RMSE 的影響。
- 寵物開的兩次最大誤差約 4.4～4.7°，均高於關閉的約 3.7～3.9°。每組兩次，暫列為觀察。
- 關閉時 `POLL_US`、`FMT_US`、`TX_US` 的最大耗時較低，與寵物 task 分用少量 CPU 的推測一致。這四次量測未顯示可辨識的 RMSE 影響。
- 12/9 的 RMSE 約 0.64～0.69°，比本次開啟寵物組的平均低約 0.2～0.25°。關閉寵物後仍有差距，裝盒或機構差異較能解釋此結果，各因素的貢獻仍未單獨量測。[12/9 裝螢幕前][dec09a]、[12/9 裝螢幕後][dec09b]

## 觀察

- 16:56 重燒後立即執行 flight，使用者回報開機歸零與 Python 的 ZERO 重疊，終端機顯示「未在期限內回覆 OK ZERO」。`logs/flight_20261212_165649/` 的事件檔可見 `OK ZERO START` 後未收到 `OK ZERO`，未產生 `report.md`。等開機完成並手動歸零後，17:01 flight 正常完成。[16:56 事件檔][zero-timeout]、[手動歸零事件][zero-after]、[17:01 flight][flight-off1]
- 新機構下寵物開啟的最大誤差為 4.370°、4.690°，高於 12/10 兩次代表值 3.100°、3.200°，原因未查。[12/10 報告][dec10]

[dec10]: TEST_REPORT_2026-12-10.md
[dec09a]: ../logs/flight_20261209_144340/report.md
[dec09b]: ../logs/flight_20261209_153214/report.md
[zero-setup]: ../logs/monitor_20261212_160130/events.csv
[zero-after]: ../logs/monitor_20261212_165902/events.csv
[zero-timeout]: ../logs/flight_20261212_165649/events.csv
[yaw-old-posed]: ../logs/yawtest_20261212_160548/report.md
[yaw-old-home]: ../logs/yawtest_20261212_160606/report.md
[yaw-new]: ../logs/yawtest_20261212_163659/report.md
[yaw-new-events]: ../logs/yawtest_20261212_163659/events.csv
[auto1]: ../logs/autotest_20261212_160401/report.md
[auto2]: ../logs/autotest_20261212_163530/report.md
[flight-on1]: ../logs/flight_20261212_163907/report.md
[flight-on2]: ../logs/flight_20261212_164204/report.md
[flight-off1]: ../logs/flight_20261212_170110/report.md
[flight-off2]: ../logs/flight_20261212_171215/report.md
