
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button

# 四顆馬達的初始座標
motors = np.array([
    [1, 1, 0],
    [-1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0]
])

# 建立姿態旋轉矩陣
def rotation_matrix(roll, pitch, yaw):

    # 將角度轉換為弧度
    r, p, y = np.radians([roll, pitch, yaw])

    # Roll：繞 X 軸旋轉
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(r), -np.sin(r)],
        [0, np.sin(r), np.cos(r)]
    ])

    # Pitch：繞 Y 軸旋轉
    Ry = np.array([
        [np.cos(p), 0, np.sin(p)],
        [0, 1, 0],
        [-np.sin(p), 0, np.cos(p)]
    ])

    # Yaw：繞 Z 軸旋轉
    Rz = np.array([
        [np.cos(y), -np.sin(y), 0],
        [np.sin(y), np.cos(y), 0],
        [0, 0, 1]
    ])

    return Rz @ Ry @ Rx


# 建立 3D 視窗
fig = plt.figure(figsize=(9, 8))
ax = fig.add_subplot(111, projection='3d')

# 底部保留滑桿空間
plt.subplots_adjust(bottom=0.30)


# 更新無人機畫面
def update(val=None):

    roll = slider_roll.val
    pitch = slider_pitch.val
    yaw = slider_yaw.val

    # 計算旋轉後的馬達座標
    R = rotation_matrix(roll, pitch, yaw)
    rotated = (R @ motors.T).T

    # 清除上一個畫面
    ax.clear()

    # 繪製機臂與馬達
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
        f'Roll: {roll:.1f} | '
        f'Pitch: {pitch:.1f} | '
        f'Yaw: {yaw:.1f}'
    )

    fig.canvas.draw_idle()


# 建立三個滑桿
slider_roll = Slider(
    fig.add_axes([0.20, 0.20, 0.65, 0.03]),
    'Roll', -60, 60, valinit=0
)

slider_pitch = Slider(
    fig.add_axes([0.20, 0.14, 0.65, 0.03]),
    'Pitch', -60, 60, valinit=0
)

slider_yaw = Slider(
    fig.add_axes([0.20, 0.08, 0.65, 0.03]),
    'Yaw', -180, 180, valinit=0
)

# 滑桿改變時，執行 update()
slider_roll.on_changed(update)
slider_pitch.on_changed(update)
slider_yaw.on_changed(update)


# 歸零功能
def reset(event):
    slider_roll.reset()
    slider_pitch.reset()
    slider_yaw.reset()


# 建立 Reset 按鈕
reset_button = Button(
    fig.add_axes([0.80, 0.015, 0.12, 0.04]),
    'Reset'
)

reset_button.on_clicked(reset)

# 顯示初始畫面
update()

plt.show()
