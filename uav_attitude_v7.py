"""V7 模擬 MPU6050 類型的六軸量測與 Roll/Pitch 互補濾波。"""

import argparse
from collections import deque
import csv
from datetime import datetime
from pathlib import Path
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

from uav_attitude_v6 import HISTORY_SECONDS, HISTORY_SIZE, MOTORS, NOSE, UPDATE_MS, rotation_matrix


AMPLITUDES = np.array([20, 15, 45])
FREQUENCIES = np.array([0.8, 0.5, 0.3])
STREAMS = ("Ideal", "Accel", "Gyro", "Filtered")
CSV_HEADER = (
    "Time_s",
    *(f"Accel_{axis}_g" for axis in "XYZ"),
    *(f"Gyro_{axis}_deg_s" for axis in "XYZ"),
    *(f"{axis}_{stream}_deg" for stream in STREAMS for axis in ("Roll", "Pitch")),
    *(f"{axis}_{stream}_{metric}_deg"
      for metric in ("Error", "RMSE") for stream in STREAMS[1:] for axis in ("Roll", "Pitch")),
)


def body_rates(attitude, euler_rates):
    # ZYX 歐拉角的時間導數轉換為機體座標系的角速度。
    roll, pitch = np.radians(attitude[:2])
    roll_rate, pitch_rate, yaw_rate = euler_rates
    return np.array([
        roll_rate - yaw_rate * np.sin(pitch),
        pitch_rate * np.cos(roll) + yaw_rate * np.sin(roll) * np.cos(pitch),
        -pitch_rate * np.sin(roll) + yaw_rate * np.cos(roll) * np.cos(pitch),
    ])


def tilt_rates(tilt, gyro):
    roll, pitch = np.radians(tilt)
    x, y, z = gyro
    # 歐拉角速率在 Pitch 接近 ±90° 時有奇異點，限制分母以免數值發散。
    projection = y * np.sin(roll) + z * np.cos(roll)
    cosine = np.cos(pitch)
    denominator = np.copysign(max(abs(cosine), 1e-3), cosine)
    return np.array([
        x + projection * np.sin(pitch) / denominator,
        y * np.cos(roll) - z * np.sin(roll),
    ])


class SensorSimulation:
    def __init__(self, seed=None, tau=0.5, imperfections=True):
        self.rng = np.random.default_rng(seed)
        self.tau = tau
        self.scale = float(imperfections)
        self.previous_time = None
        self.gyro_drift = np.zeros(3)
        self.gyro_tilt = None
        self.filtered_tilt = None
        self.error_squares = np.zeros((3, 2))
        self.count = 0

    def sample(self, elapsed):
        attitude = AMPLITUDES * np.sin(FREQUENCIES * elapsed)
        euler_rates = AMPLITUDES * FREQUENCIES * np.cos(FREQUENCIES * elapsed)
        dt = 0 if self.previous_time is None else elapsed - self.previous_time
        if dt < 0 or not np.isfinite(dt) or not np.isfinite(elapsed):
            raise ValueError("取樣時間須為有限且不得倒退")

        # 靜止水平時 Z 軸為 +1 g。此模型只投影重力對應的靜態比力。
        accel = rotation_matrix(*attitude)[2]
        accel += self.scale * (np.array([0.012, -0.010, 0.018]) + self.rng.normal(0, 0.035, 3))
        # 漂移採隨機漫步，增量標準差隨取樣間隔的平方根變化。
        self.gyro_drift += self.scale * self.rng.normal(0, 0.06 * np.sqrt(dt), 3)
        gyro = body_rates(attitude, euler_rates)
        gyro += self.scale * (np.array([0.45, -0.30, 0.25]) + self.rng.normal(0, 0.25, 3))
        gyro += self.gyro_drift

        ax, ay, az = accel
        accel_tilt = np.degrees([np.arctan2(ay, az), np.arctan2(-ax, np.hypot(ay, az))])
        if self.previous_time is None:
            self.gyro_tilt = accel_tilt.copy()
            self.filtered_tilt = accel_tilt.copy()
        else:
            self.gyro_tilt += dt * tilt_rates(self.gyro_tilt, gyro)
            prediction = self.filtered_tilt + dt * tilt_rates(self.filtered_tilt, gyro)
            weight = np.exp(-dt / self.tau)
            self.filtered_tilt = weight * prediction + (1 - weight) * accel_tilt

        self.previous_time = elapsed
        angles = np.array([attitude[:2], accel_tilt, self.gyro_tilt, self.filtered_tilt])
        errors = angles[1:] - angles[0]
        self.error_squares += errors ** 2
        self.count += 1
        return accel, gyro, angles, errors, np.sqrt(self.error_squares / self.count)


class Display:
    def __init__(self, simulation, writer):
        self.simulation = simulation
        self.writer = writer
        self.start = time.monotonic()
        self.history = deque(maxlen=HISTORY_SIZE)
        self.fig = plt.figure(figsize=(13, 7))
        self.fig.suptitle("V7 | SIMULATION · 6-axis IMU and Complementary Filter", fontweight="bold")
        grid = self.fig.add_gridspec(2, 2, top=0.86, bottom=0.14, wspace=0.28, hspace=0.42)
        model = self.fig.add_subplot(grid[:, 0], projection="3d")
        model.set(xlim=(-2, 2), ylim=(-2, 2), zlim=(-2, 2),
                  xlabel="X", ylabel="Y", zlabel="Z", title="Filtered tilt | Yaw held at 0°")
        model.set_box_aspect((1, 1, 1))
        self.arms = [model.plot([], [], [], "o-", color="deepskyblue")[0] for _ in MOTORS]
        self.nose, = model.plot([], [], [], color="orange", linewidth=3)
        self.axes = []
        self.lines = []
        for index, name in enumerate(("Roll", "Pitch")):
            axis = self.fig.add_subplot(grid[index, 1])
            axis.set(title=name, ylabel="Angle (deg)", xlim=(-HISTORY_SECONDS, 0))
            axis.grid(alpha=0.2)
            self.axes.append(axis)
            self.lines.append([
                axis.plot([], [], style, label=stream, color=color)[0]
                for stream, style, color in zip(STREAMS, ("--", ":", "-.", "-"),
                                                ("white", "orange", "violet", "deepskyblue"))
            ])
        self.axes[0].legend(ncol=2)
        self.axes[1].set_xlabel("Relative time (s)")
        self.metrics = self.fig.text(0.5, 0.04, "", ha="center", fontsize=9)

    def update(self, _frame, *, elapsed=None):
        if elapsed is None:
            elapsed = time.monotonic() - self.start
        accel, gyro, angles, errors, rmse = self.simulation.sample(elapsed)
        self.writer.writerow(f"{value:.6f}" for value in (
            elapsed, *accel, *gyro, *angles.flat, *errors.flat, *rmse.flat,
        ))
        self.history.append((elapsed, angles))
        times, angle_history = zip(*self.history)
        relative = np.asarray(times) - elapsed
        visible = relative >= -HISTORY_SECONDS
        angle_history = np.asarray(angle_history)[visible]
        for index, (axis, lines) in enumerate(zip(self.axes, self.lines)):
            for stream, line in enumerate(lines):
                line.set_data(relative[visible], angle_history[:, stream, index])
            axis.relim()
            axis.autoscale_view(scalex=False)

        # 六軸量測缺少絕對航向參考，3D 視圖只呈現 Roll/Pitch。
        rotation = rotation_matrix(*angles[-1], 0)
        for line, (x, y, z) in zip((*self.arms, self.nose), np.vstack((MOTORS, NOSE)) @ rotation.T):
            line.set_data_3d([0, x], [0, y], [0, z])
        metrics = "  |  ".join(
            f"{name} RMSE (R/P) {roll:.2f}° / {pitch:.2f}°"
            for name, (roll, pitch) in zip(STREAMS[1:], rmse)
        )
        self.metrics.set_text(metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, help="固定亂數種子")
    parser.add_argument("--tau", type=float, default=0.5, help="互補濾波時間常數（秒）")
    parser.add_argument("--ideal-sensors", action="store_true", help="停用量測雜訊、偏移與漂移")
    parser.add_argument("--headless-frames", type=int, help="用固定步長產生指定幀數")
    args = parser.parse_args()
    if args.seed is not None and args.seed < 0:
        parser.error("--seed 須為非負整數")
    if not np.isfinite(args.tau) or args.tau <= 0:
        parser.error("--tau 須為有限正數")
    if args.headless_frames is not None:
        if args.headless_frames < 1:
            parser.error("--headless-frames 須為正整數")
        plt.switch_backend("Agg")

    log_dir = Path(__file__).resolve().parent / "logs"
    log_dir.mkdir(exist_ok=True)
    filename = log_dir / f"uav_v7_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
    simulation = SensorSimulation(args.seed, args.tau, not args.ideal_sensors)
    with filename.open("x", newline="", encoding="utf-8") as log, plt.style.context("dark_background"):
        writer = csv.writer(log)
        writer.writerow(CSV_HEADER)
        display = Display(simulation, writer)
        try:
            if args.headless_frames is None:
                animation = FuncAnimation(
                    display.fig, display.update, init_func=lambda: (),
                    interval=UPDATE_MS, cache_frame_data=False,
                )
                plt.show(block=True)
            else:
                for frame in range(args.headless_frames):
                    display.update(frame, elapsed=frame * UPDATE_MS / 1000)
                display.fig.canvas.draw()
        finally:
            plt.close(display.fig)
    print(f"File saved: {filename}")


if __name__ == "__main__":
    main()
