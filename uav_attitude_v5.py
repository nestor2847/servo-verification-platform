
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import time
import csv
from datetime import datetime
from pathlib import Path

# ==============================
# 1. 系統參數
# ==============================

UPDATE_MS = 33
HISTORY_SIZE = 400
HISTORY_SECONDS = 10

start_time = time.monotonic()
last_frame = None

# ==============================
# 數據紀錄系統
# ==============================

# 建立 logs 資料夾
log_dir = Path(__file__).resolve().parent / "logs"
log_dir.mkdir(exist_ok=True)

# 使用日期及時間產生檔名
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

filename = log_dir / f"uav_log_{timestamp}.csv"

# 建立 CSV 檔案
log_file = open(filename, "x", newline="", encoding="utf-8")

csv_writer = csv.writer(log_file)

# 寫入欄位名稱
csv_writer.writerow([
    "Time_s",
    "Roll_deg",
    "Pitch_deg",
    "Yaw_deg"
])

log_file.flush()

print(f"Logging started: {filename}")

# 數據緩衝區
time_data = deque(maxlen=HISTORY_SIZE)
roll_data = deque(maxlen=HISTORY_SIZE)
pitch_data = deque(maxlen=HISTORY_SIZE)
yaw_data = deque(maxlen=HISTORY_SIZE)

# FPS 計算緩衝區
frame_times = deque(maxlen=30)

motors = np.array([
    [1, 1, 0],
    [-1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0]
])


# ==============================
# 2. 模擬姿態數據
# ==============================

def read_sensor():

    t = time.monotonic() - start_time

    roll = 20 * np.sin(t * 0.8)
    pitch = 15 * np.sin(t * 0.5)
    yaw = 45 * np.sin(t * 0.3)

    return t, roll, pitch, yaw


# ==============================
# 3. 旋轉矩陣
# ==============================

def rotation_matrix(roll, pitch, yaw):

    r, p, y = np.radians([roll, pitch, yaw])

    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(r), -np.sin(r)],
        [0, np.sin(r), np.cos(r)]
    ])

    Ry = np.array([
        [np.cos(p), 0, np.sin(p)],
        [0, 1, 0],
        [-np.sin(p), 0, np.cos(p)]
    ])

    Rz = np.array([
        [np.cos(y), -np.sin(y), 0],
        [np.sin(y), np.cos(y), 0],
        [0, 0, 1]
    ])

    return Rz @ Ry @ Rx


# ==============================
# 4. 建立監控介面
# ==============================

plt.style.use('dark_background')

fig = plt.figure(figsize=(13, 7))
gs = fig.add_gridspec(3, 2)

ax3d = fig.add_subplot(gs[:, 0], projection='3d')

ax_roll = fig.add_subplot(gs[0, 1])
ax_pitch = fig.add_subplot(gs[1, 1])
ax_yaw = fig.add_subplot(gs[2, 1])

fig.subplots_adjust(
    top=0.82,
    bottom=0.10,
    hspace=0.65,
    wspace=0.25
)

fig.suptitle(
    'UAV SMART TEST PLATFORM',
    fontsize=18,
    fontweight='bold'
)

status_text = fig.text(
    0.5, 0.89, '',
    ha='center',
    fontsize=11,
    color='cyan'
)


# ==============================
# 5. 初始化 3D 模型
# 只建立一次
# ==============================

arms = []
motor_points = []

for motor in motors:

    arm, = ax3d.plot(
        [0, motor[0]],
        [0, motor[1]],
        [0, motor[2]],
        color='silver',
        linewidth=4
    )

    arms.append(arm)

    point, = ax3d.plot(
        [motor[0]],
        [motor[1]],
        [motor[2]],
        marker='o',
        markersize=12,
        color='deepskyblue',
        linestyle='None'
    )

    motor_points.append(point)

# 機體中心
ax3d.scatter(0, 0, 0, color='red', s=120)

# 機頭方向
front_line, = ax3d.plot(
    [0, 1.5],
    [0, 0],
    [0, 0],
    color='orange',
    linewidth=3,
    marker='>',
    markevery=[1]
)

# 座標軸只設定一次
ax3d.set_xlim(-2, 2)
ax3d.set_ylim(-2, 2)
ax3d.set_zlim(-2, 2)

ax3d.set_box_aspect([1, 1, 1])

ax3d.set_xlabel('X')
ax3d.set_ylabel('Y')
ax3d.set_zlabel('Z')

ax3d.set_title('3D UAV Attitude')


# ==============================
# 6. 初始化波形圖
# ==============================

line_roll, = ax_roll.plot([], [], color='deepskyblue')
line_pitch, = ax_pitch.plot([], [], color='limegreen')
line_yaw, = ax_yaw.plot([], [], color='orange')

for ax, name, limit in [
    (ax_roll, 'Roll', 30),
    (ax_pitch, 'Pitch', 25),
    (ax_yaw, 'Yaw', 60)
]:
    ax.set_title(name)
    ax.set_ylabel('Angle (deg)')
    ax.set_ylim(-limit, limit)
    ax.set_xlim(-HISTORY_SECONDS, 0)
    ax.grid(True, alpha=0.2)

ax_yaw.set_xlabel('Relative Time (s)')


# ==============================
# 7. 更新既有 3D 模型
# ==============================

def draw_uav(roll, pitch, yaw):

    R = rotation_matrix(roll, pitch, yaw)
    rotated = (R @ motors.T).T

    for i, motor in enumerate(rotated):

        x, y, z = motor

        # 更新機臂座標
        arms[i].set_data_3d(
            [0, x],
            [0, y],
            [0, z]
        )

        # 更新馬達座標
        motor_points[i].set_data_3d(
            [x], [y], [z]
        )

    # 更新機頭方向
    front = R @ np.array([1.5, 0, 0])

    front_line.set_data_3d(
        [0, front[0]],
        [0, front[1]],
        [0, front[2]]
    )


# ==============================
# 8. 即時更新與 FPS 計算
# ==============================

def update(frame):

    global last_frame

    now = time.monotonic()

    if last_frame is not None:
        frame_times.append(now - last_frame)

    last_frame = now

    fps = 0

    if frame_times:
        fps = 1 / np.mean(frame_times)

    # 取得姿態數據
    t, roll, pitch, yaw = read_sensor()

    # 將最新姿態數據寫入 CSV
    csv_writer.writerow([
    round(t, 3),
    round(roll, 3),
    round(pitch, 3),
    round(yaw, 3)
    ])

    time_data.append(t)
    roll_data.append(roll)
    pitch_data.append(pitch)
    yaw_data.append(yaw)

    # 更新 3D 模型
    draw_uav(roll, pitch, yaw)

    # 使用相對時間，避免反覆修改座標軸
    relative_time = np.array(time_data) - t

    line_roll.set_data(relative_time, roll_data)
    line_pitch.set_data(relative_time, pitch_data)
    line_yaw.set_data(relative_time, yaw_data)

    # 更新狀態及 FPS
    status_text.set_text(
        f'SIMULATION | '
        f'Roll: {roll:+.1f} | '
        f'Pitch: {pitch:+.1f} | '
        f'Yaw: {yaw:+.1f} | '
        f'Time: {t:.1f}s | '
        f'FPS: {fps:.1f}'
    )


# ==============================
# 9. 啟動系統
# ==============================

ani = FuncAnimation(
    fig,
    update,
    interval=UPDATE_MS,
    cache_frame_data=False
)

try:
    plt.show()

finally:
    log_file.close()
    print("Logging completed.")
    print(f"File saved: {filename}")