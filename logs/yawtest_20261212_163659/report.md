# V8 Yaw 功能測試｜實測

- 測試時間：2026-12-12T16:36:59.489625+08:00
- 韌體 STATUS：`OK STATUS P=70.20 Y=0.00 SERVO_P=-45 OUT_P=-45 SERVO_Y=115 IMU=OK WHO_AM_I=0x70 ZERO=YES pitch0=19.61 roll0=-0.25 gyroBias=23.33,62.89,-18.75 BACKLASH=2.000 TRACK_COMP=0.000 REMOTE=OFF SRC=ESPNOW LINK=LOST RX=0 RX_LOSS=0 RX_OVERWRITE=0 RSSI=0 TEST=0`
- 判定：**PASS**
- 資料品質：總行數 810｜有效資料 801｜掉包 0 (0.000%)｜bad_lines 0｜取樣率 100.00 Hz （平均間隔 10.00 ms，最大 10 ms）｜序列中斷 0

| 指令 | 有轉 | 方向符合 | 反應時間 (s) | 積分角度 (°) |
| --- | --- | --- | ---: | ---: |
| ANGLE Y 20 | True | True | 0.032 | 18.456 |
| HOME | True | True | 0.032 | -16.177 |
| ANGLE Y -20 | True | True | 0.032 | -18.986 |
| HOME | True | True | 0.032 | 17.369 |

角度來自陀螺儀積分，僅供參考，會漂移。
