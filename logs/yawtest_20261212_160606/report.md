# V8 Yaw 功能測試｜實測

- 測試時間：2026-12-12T16:06:06.418425+08:00
- 韌體 STATUS：`OK STATUS P=0.00 Y=0.00 SERVO_P=90 OUT_P=90 SERVO_Y=115 IMU=OK WHO_AM_I=0x70 ZERO=YES pitch0=19.50 roll0=0.04 gyroBias=21.03,61.81,-16.95 BACKLASH=2.000 TRACK_COMP=0.000 REMOTE=OFF SRC=ESPNOW LINK=LOST RX=0 RX_LOSS=0 RX_OVERWRITE=0 RSSI=0 TEST=0`
- 判定：**PASS**
- 資料品質：總行數 808｜有效資料 800｜掉包 0 (0.000%)｜bad_lines 0｜取樣率 100.00 Hz （平均間隔 10.00 ms，最大 10 ms）｜序列中斷 0

| 指令 | 有轉 | 方向符合 | 反應時間 (s) | 積分角度 (°) |
| --- | --- | --- | ---: | ---: |
| ANGLE Y 20 | True | True | 0.016 | 18.434 |
| HOME | True | True | 0.016 | -16.603 |
| ANGLE Y -20 | True | True | 0.016 | -18.700 |
| HOME | True | True | 0.016 | 17.408 |

角度來自陀螺儀積分，僅供參考，會漂移。
