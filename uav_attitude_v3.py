
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import time

# 四顆馬達的初始座標
motors = np.array([
    [1, 1, 0],
    [-1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0]
])

# 記錄系統啟動時間
start_time = time.monotonic()


# 模擬 ESP32 輸出的姿態數據
def read_sensor():

    t = time.monotonic() - start_time

    roll = 20 * np.sin(t * 0.8)
    pitch = 15 * np.sin(t * 0.5)
    yaw = 45 * np.sin(t * 0.3)

    return roll, pitch, yaw


# 姿態旋轉矩陣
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


# 建立 3D 視窗
fig = plt.figure(figsize=(9, 7))
ax = fig.add_subplot(111, projection='3d')


# 即時更新畫面
def update(frame):

    # 取得模擬姿態數據
    roll, pitch, yaw = read_sensor()

    # 計算旋轉後的馬達座標
    R = rotation_matrix(roll, pitch, yaw)
    rotated = (R @ motors.T).T

    ax.clear()

    # 繪製機臂及馬達
    for motor in rotated:

        ax.plot(
            [0, motor[0]],
            [0, motor[1]],
            [0, motor[2]],
            color='black',
            linewidth=4
        )

        ax.scatter(*motor, color='blue', s=200)

    # 機體中心
    ax.scatter(0, 0, 0, color='red', s=150)

    # 機頭方向
    front = R @ np.array([1.5, 0, 0])

    ax.quiver(
        0, 0, 0,
        front[0], front[1], front[2],
        color='orange',
        linewidth=3
    )

    # 固定座標範圍
    ax.set_xlim(-2, 2)
    ax.set_ylim(-2, 2)
    ax.set_zlim(-2, 2)
    ax.set_box_aspect([1, 1, 1])

    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')

    ax.set_title(
        f'UAV Attitude Monitor - SIMULATION\n'
        f'Roll: {roll:.1f} | '
        f'Pitch: {pitch:.1f} | '
        f'Yaw: {yaw:.1f}'
    )


# 每 100ms 自動更新畫面
ani = FuncAnimation(
    fig,
    update,
    interval=100,
    cache_frame_data=False
)

plt.show()
