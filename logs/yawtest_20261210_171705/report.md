# V8 Yaw 功能測試｜實測

- 測試時間：2026-12-10T17:17:05.746420+08:00
- 韌體 STATUS：`OK STATUS P=0.00 Y=0.00 SERVO_P=90 OUT_P=90 SERVO_Y=115 IMU=OK WHO_AM_I=0x70 ZERO=YES pitch0=17.51 roll0=-0.62 gyroBias=23.67,62.16,-17.73 BACKLASH=2.000 TRACK_COMP=0.000 REMOTE=OFF SRC=ESPNOW LINK=LOST RX=0 RX_LOSS=0 RX_OVERWRITE=0 RSSI=0 TEST=0`
- 判定：**FAIL**
- 資料品質：總行數 807｜有效資料 798｜掉包 1 (0.125%)｜bad_lines 0｜取樣率 99.87 Hz （平均間隔 10.01 ms，最大 20 ms）｜序列中斷 0

| 指令 | 有轉 | 方向符合 | 反應時間 (s) | 積分角度 (°) |
| --- | --- | --- | ---: | ---: |
| ANGLE Y 20 | True | True | 0.032 | 17.943 |
| HOME | True | True | 0.016 | -16.748 |
| ANGLE Y -20 | True | True | 0.016 | -18.136 |
| HOME | True | True | 0.016 | 16.604 |

角度來自陀螺儀積分，僅供參考，會漂移。

## 未通過項目

- 串流掉包率超標或序列中斷
