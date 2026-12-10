# V8 Yaw 功能測試｜實測

- 測試時間：2026-12-10T17:13:46.561944+08:00
- 韌體 STATUS：`OK STATUS P=70.20 Y=0.00 SERVO_P=-45 OUT_P=-45 SERVO_Y=115 IMU=OK WHO_AM_I=0x70 ZERO=YES pitch0=17.51 roll0=-0.62 gyroBias=23.67,62.16,-17.73 BACKLASH=2.000 TRACK_COMP=0.000 REMOTE=OFF SRC=ESPNOW LINK=LOST RX=0 RX_LOSS=0 RX_OVERWRITE=0 RSSI=0 TEST=0`
- 判定：**FAIL**
- 資料品質：總行數 809｜有效資料 801｜掉包 0 (0.000%)｜bad_lines 0｜取樣率 100.00 Hz （平均間隔 10.00 ms，最大 10 ms）｜序列中斷 0

| 指令 | 有轉 | 方向符合 | 反應時間 (s) | 積分角度 (°) |
| --- | --- | --- | ---: | ---: |
| ANGLE Y 20 | True | False | 0.046 | 2.791 |
| HOME | True | True | 0.046 | -9.458 |
| ANGLE Y -20 | True | True | 0.031 | -16.416 |
| HOME | True | True | 0.031 | 16.607 |

角度來自陀螺儀積分，僅供參考，會漂移。

## 未通過項目

- ANGLE Y 20：未偵測到轉動或方向不符（預期符號 +1）
