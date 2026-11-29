
import numpy as np
import matplotlib.pyplot as plt

# 建立 3D 畫面
fig = plt.figure(figsize=(8, 6))
ax = fig.add_subplot(111, projection='3d')

# 定義無人機四個馬達的位置
motors = np.array([
    [1, 1, 0],
    [-1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0]
])

# 繪製無人機機臂與馬達
for motor in motors:
    ax.plot(
        [0, motor[0]],
        [0, motor[1]],
        [0, motor[2]],
        color='black',
        linewidth=4
    )

    ax.scatter(*motor, color='blue', s=200)

# 無人機中心
ax.scatter(0, 0, 0, color='red', s=150)

# 設定座標軸
ax.set_xlim(-2, 2)
ax.set_ylim(-2, 2)
ax.set_zlim(-2, 2)
ax.set_box_aspect([1, 1, 1])

ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')

ax.set_title('UAV Attitude Simulation')

plt.show()
