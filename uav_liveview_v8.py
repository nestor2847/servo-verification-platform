"""V8 的共用 3D 即時畫面與回放時鐘。"""
from bisect import bisect_right
import time

import numpy as np

HISTORY_SECONDS = 10
UPDATE_MS = 67
MAX_TREND_POINTS = 300
CAMERAS = {
    "1": ("斜上方", 25, -140),
    "2": ("側面", 0, -90),
    "3": ("正上方", 90, -90),
}


def attitude_to_xyz(points, roll, pitch, yaw):
    # 機頭沿 +X，機身左側沿 +Y，+Z 朝上。抬頭與右轉分別對應 −Y、−Z 旋轉。
    roll, pitch, yaw = np.deg2rad((roll, -pitch, -yaw))
    cr, cp, cy = np.cos((roll, pitch, yaw))
    sr, sp, sy = np.sin((roll, pitch, yaw))
    rx = np.array(((1, 0, 0), (0, cr, -sr), (0, sr, cr)))
    ry = np.array(((cp, 0, sp), (0, 1, 0), (-sp, 0, cp)))
    rz = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)))
    return np.asarray(points) @ (rz @ ry @ rx).T


class ReplayTimeline:
    def __init__(self, samples, speed, *, clock=time.monotonic):
        self.times = [sample.pc_time for sample in samples]
        self.speed = speed
        self.clock = clock
        self.start = None

    def visible_count(self):
        # 第一次重繪才開始計時。以原 CSV 的相對時間控制播放，不用每幀推進一筆。
        now = self.clock()
        if self.start is None:
            self.start = now
        return bisect_right(self.times, self.times[0] + (now - self.start) * self.speed)


def model_segments():
    hubs = np.array(((1, 1, 0), (-1, 1, 0), (-1, -1, 0), (1, -1, 0)))
    phase = np.linspace(0, 2 * np.pi, 33)
    circle = np.column_stack((0.26 * np.cos(phase), 0.26 * np.sin(phase), np.zeros(len(phase))))
    nose = np.array(((0, 0, 0), (1.55, 0, 0), (1.23, 0.18, 0),
                     (1.55, 0, 0), (1.23, -0.18, 0)))
    return [hubs[[0, 2]], hubs[[1, 3]], *(hub + circle for hub in hubs), nose]


class LiveView:
    """只消費姿態快照。呼叫端可提供 UART、回放或其他模擬來源。"""

    def __init__(self, figure, title, *, blit=False, key_help=""):
        from matplotlib.font_manager import fontManager

        self.figure = figure
        fonts = {font.name for font in fontManager.ttflist}
        cjk = next((name for name in ("Microsoft JhengHei", "Noto Sans CJK TC",
                                     "PingFang TC", "SimHei") if name in fonts), None)
        font = {"fontfamily": cjk} if cjk else {}
        figure.suptitle(title, y=0.97, fontweight="bold", **font)
        self.subtitle = figure.text(0.5, 0.915, "", ha="center", **font)
        if key_help:
            figure.text(0.5, 0.89, key_help, ha="center", fontsize=9, **font)
        grid = figure.add_gridspec(3, 2, width_ratios=(1, 1.15), left=0.045, right=0.975,
                                   top=0.86, bottom=0.16, wspace=0.23, hspace=0.72)
        self.model = figure.add_subplot(grid[:, 0], projection="3d")
        self.model.set(xlim=(-1.8, 1.8), ylim=(-1.8, 1.8), zlim=(-1.8, 1.8),
                       xlabel="X", ylabel="Y", zlabel="Z")
        self.model.set_box_aspect((1, 1, 1))
        _, elevation, azimuth = CAMERAS["1"]
        self.model.view_init(elev=elevation, azim=azimuth)
        self.camera_caption = figure.text(0.25, 0.865, "", ha="center", fontsize=9, **font)
        self.camera_pose = None
        self._update_camera_caption()
        self.model.text2D(0.5, -0.04, "Yaw 為命令值（MPU6050 無磁力計）",
                          transform=self.model.transAxes, ha="center", **font)
        segments = model_segments()
        self.model_points = np.concatenate(segments)
        self.segment_ends = np.cumsum([len(segment) for segment in segments[:-1]])
        self.models = []
        for name, body, nose, style, alpha in (
            ("Target", "#7254ad", "#db4797", "--", 0.48),
            ("Measured", "#007f9e", "#e46c18", "-", 1.0),
        ):
            lines = []
            for index in range(len(self.segment_ends) + 1):
                is_nose = index == len(self.segment_ends)
                line, = self.model.plot([], [], [], color=nose if is_nose else body, ls=style,
                                        alpha=alpha, lw=2.6 if name == "Target" else (2 if is_nose else 1.7),
                                        label=name if index == 0 else None)
                lines.append(line)
            self.models.append(lines)
        self.model.legend(loc="upper left")

        self.axes = []
        self.trends = {}
        for index, (title, fields) in enumerate((
            ("Pitch", (("cmdP", "Target", "#7254ad", "--"), ("pitch", "Measured", "#007f9e", "-"))),
            ("Roll", (("roll", "Measured", "#007f9e", "-"),)),
            ("Yaw (command)", (("cmdY", "Command", "#7254ad", "--"),)),
        )):
            axis = figure.add_subplot(grid[index, 1], sharex=self.axes[0] if self.axes else None)
            axis.set(title=title, ylabel="deg", xlim=(-HISTORY_SECONDS, 0))
            axis.grid(alpha=0.25)
            for field, label, color, style in fields:
                self.trends[field], = axis.plot([], [], color=color, ls=style, label=label)
            if index == 0:
                axis.legend(loc="upper left", ncols=2, fontsize="small")
            if index < 2:
                axis.tick_params(labelbottom=False)
            axis.set_ylim(((-45, 35), (-5, 5), (-45, 45))[index])
            self.axes.append(axis)
        self.axes[-1].set_xlabel("Relative time (s)")
        captions = ("目標 P", "實測 P", "誤差", "Roll", "Yaw 命令", "取樣率", "掉包數")
        self.metrics = []
        for index, caption in enumerate(captions):
            x = (index + 0.5) / len(captions)
            figure.text(x, 0.073, caption, ha="center", **font)
            self.metrics.append(figure.text(x, 0.035, "—", ha="center", fontweight="bold", **font))
        self.first_draw = self.last_draw = None
        self.frame_count = 0
        self.pending_draw = False
        self.blit = blit and figure.canvas.supports_blit
        self.background = None
        self.artists = (self.subtitle, *self.metrics, *self.trends.values(),
                        *(line for model in self.models for line in model))
        for artist in self.artists:
            artist.set_animated(self.blit)
        figure.canvas.mpl_connect("draw_event", self._on_canvas_draw)
        figure.canvas.mpl_connect("key_press_event", self._on_camera_key)

    def _update_camera_caption(self):
        current = (self.model.elev, self.model.azim, self.model.roll)
        if current == self.camera_pose:
            return
        self.camera_pose = current
        self.background = None
        name = next((label for label, elev, azim in CAMERAS.values()
                     if current == (elev, azim, 0)), "自訂")
        shortcuts = "　".join(f"{key} {label}" for key, (label, _, _) in CAMERAS.items())
        self.camera_caption.set_text(f"目前視角：{name}　｜　{shortcuts}")

    def _on_camera_key(self, event):
        if event.key in CAMERAS:
            _, elevation, azimuth = CAMERAS[event.key]
            self.model.view_init(elev=elevation, azim=azimuth, roll=0)
            self._update_camera_caption()
            self.background = None
            self.figure.canvas.draw_idle()

    def _on_canvas_draw(self, event):
        if event.canvas.is_saving():
            return
        if self.blit:
            # 視窗改變大小或旋轉 3D 視角時重新擷取背景，保留 Matplotlib 的滑鼠操作。
            self.background = event.canvas.copy_from_bbox(self.figure.bbox)
            self._paint_artists()
        self._record_draw()

    def _paint_artists(self):
        for artist in self.artists:
            self.figure.draw_artist(artist)

    def render(self):
        canvas = self.figure.canvas
        if self.background is None:
            canvas.draw()
        else:
            canvas.restore_region(self.background)
            self._paint_artists()
            canvas.blit(self.figure.bbox)
            self._record_draw()

    def _record_draw(self):
        if self.pending_draw:
            stamp = time.monotonic()
            if self.first_draw is None:
                self.first_draw = stamp
            self.last_draw = stamp
            self.frame_count += 1
            self.pending_draw = False

    @property
    def frame_rate(self):
        if self.frame_count < 2 or self.last_draw == self.first_draw:
            return 0.0
        return (self.frame_count - 1) / (self.last_draw - self.first_draw)

    def update(self, samples, subtitle, *, rate, dropped):
        self.subtitle.set_text(subtitle)
        self._update_camera_caption()
        if samples:
            latest = samples[-1]
            angles = ((0, latest.cmdP, latest.cmdY), (latest.roll, latest.pitch, latest.cmdY))
            # 更新既有線段，保留使用者用滑鼠選的視角。
            for lines, pose in zip(self.models, angles):
                points = attitude_to_xyz(self.model_points, *pose)
                for line, segment in zip(lines, np.split(points, self.segment_ends)):
                    line.set_data_3d(*segment.T)
            # 只縮減畫面資料，保留完整樣本給 CSV、接收品質與測試判定。
            trend_samples = samples
            if len(samples) > MAX_TREND_POINTS:
                indices = np.linspace(0, len(samples) - 1, MAX_TREND_POINTS, dtype=int)
                trend_samples = [samples[index] for index in indices]
            times = [sample.pc_time - latest.pc_time for sample in trend_samples]
            for field, line in self.trends.items():
                line.set_data(times, [getattr(sample, field) for sample in trend_samples])
            for axis, fields in zip(self.axes, (("cmdP", "pitch"), ("roll",), ("cmdY",))):
                lo, hi = axis.get_ylim()
                readings = [value for field in fields for value in self.trends[field].get_ydata()]
                low, high = min(readings), max(readings)
                if low < lo or high > hi:
                    axis.set_ylim(min(lo, low - 2), max(hi, high + 2))
                    self.background = None
            error = latest.pitch - latest.cmdP
            values = (f"{latest.cmdP:.2f}°", f"{latest.pitch:.2f}°", f"{error:+.2f}°",
                      f"{latest.roll:.2f}°", f"{latest.cmdY:.2f}°", f"{rate:.2f} Hz", str(dropped))
            for text, value in zip(self.metrics, values):
                text.set_text(value)
            self.metrics[2].set_color("firebrick" if abs(error) > 3 else "black")
        self.pending_draw = True
