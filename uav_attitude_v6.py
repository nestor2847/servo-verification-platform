"""V6 姿態角與簡化高斯雜訊模擬。"""

import argparse
from collections import deque
import csv
from datetime import datetime
from pathlib import Path
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import CheckButtons, Slider
import numpy as np


UPDATE_MS = 33
HISTORY_SIZE = 400
HISTORY_SECONDS = 10
MAX_SIGMA = 10
AXES = ("Roll", "Pitch", "Yaw")
CSV_HEADER = (
    "Time_s",
    *(f"{axis}_deg" for axis in AXES),
    *(f"{axis}_Est_deg" for axis in AXES),
    *(f"{axis}_Error_deg" for axis in AXES),
    *(f"{axis}_RMSE_deg" for axis in AXES),
)
MOTORS = np.array([[1, 1, 0], [-1, 1, 0], [-1, -1, 0], [1, -1, 0]])
NOSE = np.array([1.5, 0, 0])


class AttitudeSimulation:
    def __init__(self, seed, sigma, enabled):
        self.rng = np.random.default_rng(seed)
        self.sigma = sigma
        self.enabled = enabled
        self.squared_error_sum = np.zeros(3)
        self.sample_count = 0

    def sample(self, elapsed):
        # 延用 V5 的理想姿態波形，直接在角度上加入各軸獨立的白雜訊。
        ideal = np.array([20, 15, 45]) * np.sin(elapsed * np.array([0.8, 0.5, 0.3]))
        sigma = self.sigma if self.enabled else 0
        estimate = ideal + self.rng.normal(0, sigma, size=3)
        error = estimate - ideal
        self.squared_error_sum += error ** 2
        self.sample_count += 1
        rmse = np.sqrt(self.squared_error_sum / self.sample_count)
        return ideal, estimate, error, rmse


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


class AttitudeDisplay:
    def __init__(self, simulation, writer):
        self.simulation = simulation
        self.writer = writer
        self.start_time = time.monotonic()
        self.last_frame = None
        self.frame_times = deque(maxlen=30)
        self.history = deque(maxlen=HISTORY_SIZE)

        self.fig = plt.figure(figsize=(13, 7))
        self.fig.suptitle("UAV SMART TEST PLATFORM | SIMULATION", fontsize=18, fontweight="bold")
        grid = self.fig.add_gridspec(
            3, 2, top=0.80, bottom=0.18, left=0.06, right=0.96, hspace=0.65, wspace=0.27
        )
        self.status = self.fig.text(0.5, 0.88, "", ha="center", color="cyan")
        self.errors = self.fig.text(0.5, 0.84, "", ha="center", fontsize=9)
        self.fig.text(
            0.5, 0.035, "SIMULATION | Angle-level Gaussian noise model", ha="center", fontsize=9
        )

        model = self.fig.add_subplot(grid[:, 0], projection="3d")
        model.set(
            xlim=(-2, 2), ylim=(-2, 2), zlim=(-2, 2),
            xlabel="X", ylabel="Y", zlabel="Z", title="3D UAV Attitude (Estimate)",
        )
        model.set_box_aspect([1, 1, 1])
        self.arms = [model.plot([], [], [], color="silver", linewidth=4)[0] for _ in MOTORS]
        self.motor_points = [
            model.plot([], [], [], marker="o", markersize=12, color="deepskyblue")[0]
            for _ in MOTORS
        ]
        model.scatter(0, 0, 0, color="red", s=120)
        self.front_line, = model.plot(
            [], [], [], color="orange", linewidth=3, marker=">", markevery=[1]
        )
        self.draw_uav(np.zeros(3))

        self.ideal_lines = []
        self.estimate_lines = []
        for index, (name, color, limit) in enumerate(zip(
            AXES, ("deepskyblue", "limegreen", "orange"), (20, 15, 45)
        )):
            axis = self.fig.add_subplot(grid[index, 1])
            axis.set(
                title=name, ylabel="Angle (deg)", xlim=(-HISTORY_SECONDS, 0),
                ylim=(-limit - 4 * MAX_SIGMA, limit + 4 * MAX_SIGMA),
            )
            axis.grid(True, alpha=0.2)
            ideal_line, = axis.plot([], [], "--", color="white", label="Ideal")
            estimate_line, = axis.plot([], [], color=color, label="Estimate", alpha=0.8)
            self.ideal_lines.append(ideal_line)
            self.estimate_lines.append(estimate_line)
            if index == 0:
                axis.legend(loc="upper right")
        axis.set_xlabel("Relative Time (s)")

        self.noise_toggle = CheckButtons(
            self.fig.add_axes([0.13, 0.065, 0.15, 0.05]), ["Gaussian noise"], [simulation.enabled]
        )
        self.noise_toggle.on_clicked(self.toggle_noise)
        self.noise_slider = Slider(
            self.fig.add_axes([0.47, 0.08, 0.40, 0.025]), "Noise σ (deg)",
            0, MAX_SIGMA, valinit=simulation.sigma,
        )
        self.noise_slider.on_changed(self.set_sigma)

    def toggle_noise(self, _label):
        self.simulation.enabled = self.noise_toggle.get_status()[0]

    def set_sigma(self, sigma):
        self.simulation.sigma = sigma

    def draw_uav(self, estimate):
        rotation = rotation_matrix(*estimate)
        for arm, point, (x, y, z) in zip(self.arms, self.motor_points, MOTORS @ rotation.T):
            arm.set_data_3d([0, x], [0, y], [0, z])
            point.set_data_3d([x], [y], [z])
        x, y, z = rotation @ NOSE
        self.front_line.set_data_3d([0, x], [0, y], [0, z])

    def update(self, _frame, *, elapsed=None):
        now = time.monotonic()
        if self.last_frame is not None and now > self.last_frame:
            self.frame_times.append(now - self.last_frame)
        self.last_frame = now
        fps = 1 / np.mean(self.frame_times) if self.frame_times else 0
        if elapsed is None:
            elapsed = now - self.start_time

        ideal, estimate, error, rmse = self.simulation.sample(elapsed)
        self.writer.writerow(
            f"{value:.3f}" for value in (elapsed, *ideal, *estimate, *error, *rmse)
        )

        self.draw_uav(estimate)
        self.history.append((elapsed, *ideal, *estimate))
        history = np.asarray(self.history)
        relative_time = history[:, 0] - elapsed
        for index, (ideal_line, estimate_line) in enumerate(zip(self.ideal_lines, self.estimate_lines)):
            ideal_line.set_data(relative_time, history[:, 1 + index])
            estimate_line.set_data(relative_time, history[:, 4 + index])

        angles = " | ".join(f"{axis} {value:+.1f}°" for axis, value in zip(AXES, estimate))
        self.status.set_text(f"Estimate  {angles}  |  Time {elapsed:.1f}s  |  FPS {fps:.1f}")
        metrics = "   |   ".join(
            f"{axis} error {err:+.2f}° / RMSE {rms:.2f}°"
            for axis, err, rms in zip(AXES, error, rmse)
        )
        self.errors.set_text(metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, help="固定亂數種子")
    parser.add_argument("--noise-std", type=float, default=2.0, help="高斯雜訊標準差（度）")
    parser.add_argument("--no-noise", action="store_true", help="啟動時關閉雜訊")
    parser.add_argument("--headless-frames", type=int, help="以固定時間步長執行指定幀數")
    args = parser.parse_args()
    if args.seed is not None and args.seed < 0:
        parser.error("--seed 須為非負整數")
    if not 0 <= args.noise_std <= MAX_SIGMA:
        parser.error(f"--noise-std 須介於 0 與 {MAX_SIGMA} 度")
    if args.headless_frames is not None:
        if args.headless_frames < 1:
            parser.error("--headless-frames 須為正整數")
        plt.switch_backend("Agg")

    log_dir = Path(__file__).resolve().parent / "logs"
    log_dir.mkdir(exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    filename = log_dir / f"uav_log_{timestamp}.csv"
    simulation = AttitudeSimulation(args.seed, args.noise_std, not args.no_noise)

    with filename.open("x", newline="", encoding="utf-8") as log_file:
        writer = csv.writer(log_file)
        writer.writerow(CSV_HEADER)
        log_file.flush()
        print(f"Logging started: {filename}")

        with plt.style.context("dark_background"):
            display = AttitudeDisplay(simulation, writer)
            try:
                if args.headless_frames is None:
                    animation = FuncAnimation(
                        display.fig, display.update, init_func=lambda: (),
                        interval=UPDATE_MS, cache_frame_data=False,
                    )
                    plt.show(block=True)
                else:
                    # 固定取樣時間讓相同種子與設定重現整份 CSV。
                    for frame in range(args.headless_frames):
                        display.update(frame, elapsed=frame * UPDATE_MS / 1000)
                    display.fig.canvas.draw()
            finally:
                plt.close(display.fig)

    print(f"File saved: {filename}")


if __name__ == "__main__":
    main()
