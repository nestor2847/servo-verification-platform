"""桌上型雙軸雲台的飛行姿態劇本、鍵盤控制及追蹤分析。"""
from bisect import bisect_right
from collections import defaultdict
from dataclasses import dataclass
import json
import math
import queue

import numpy as np

TRACK_HZ = 25
PITCH_LIMITS = (-40, 30)
YAW_LIMITS = (-40, 40)
CONTROL_KEYS = ("w", "s", "a", "d", "h", "r", " ", "escape")
KEY_HELP = "W 前進／放開回正｜S 煞車｜A/D 左右轉｜H 懸停｜R 重設｜Space 停止｜Esc 結束"


def ease(start, end, fraction):
    weight = (1 - math.cos(math.pi * min(1.0, max(0.0, fraction)))) / 2
    return start + (end - start) * weight


@dataclass(frozen=True)
class Keyframe:
    t: float
    pitch: float
    yaw: float
    label: str


class Scenario:
    def __init__(self, name, frames):
        self.name = name
        self.frames = frames
        self.times = [frame.t for frame in frames]
        self.duration = self.times[-1]

    def at(self, elapsed):
        index = max(0, bisect_right(self.times, elapsed) - 1)
        start = self.frames[index]
        if index == len(self.frames) - 1:
            return start.pitch, start.yaw, start.label
        end = self.frames[index + 1]
        fraction = (elapsed - start.t) / (end.t - start.t)
        return ease(start.pitch, end.pitch, fraction), ease(start.yaw, end.yaw, fraction), start.label


def load_scenario(path):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or not isinstance(data.get("name"), str) or not data["name"].strip():
        raise ValueError("劇本需有名稱")
    entries = data.get("keyframes")
    if not isinstance(entries, list) or len(entries) < 2:
        raise ValueError("劇本至少需要兩個關鍵影格")
    frames = []
    for index, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise ValueError(f"關鍵影格 {index + 1} 不是物件")
        values = [entry.get(field) for field in ("t", "pitch", "yaw")]
        label = entry.get("label")
        if not all(type(x) in (int, float) and math.isfinite(x) for x in values):
            raise ValueError(f"關鍵影格 {index + 1} 需要有限的時間與角度")
        if not isinstance(label, str) or not label.strip():
            raise ValueError(f"關鍵影格 {index + 1} 缺少動作名稱")
        t, pitch, yaw = values
        if (not frames and t != 0) or (frames and t <= frames[-1].t):
            raise ValueError("劇本時間須從 0 開始並嚴格遞增")
        if not (PITCH_LIMITS[0] <= pitch <= PITCH_LIMITS[1] and YAW_LIMITS[0] <= yaw <= YAW_LIMITS[1]):
            raise ValueError(f"關鍵影格 {index + 1} 超出韌體角度範圍")
        frames.append(Keyframe(t, pitch, yaw, label.strip()))
    return Scenario(data["name"].strip(), frames)


class TrackSchedule:
    """用固定時槽排程；遇到延誤跳過過期時槽，避免補送一串命令。"""

    def __init__(self, start):
        self.start = start
        self.slot = 0

    @property
    def deadline(self):
        return self.start + self.slot / TRACK_HZ

    def due(self, now):
        if now + 1e-9 < self.deadline:
            return False
        self.slot = max(self.slot + 1, int((now - self.start) * TRACK_HZ + 1e-8) + 1)
        return True


class Motion:
    def __init__(self):
        self.start = 0
        self.points = ((0, 0),)

    @property
    def target(self):
        return self.points[-1][1]

    def at(self, now):
        elapsed = now - self.start
        for (t0, p0), (t1, p1) in zip(self.points, self.points[1:]):
            if elapsed < t1:
                return ease(p0, p1, (elapsed - t0) / (t1 - t0))
        return self.target

    def set(self, now, points):
        self.points = ((0, self.at(now)), *points)
        self.start = now


class KeyboardFlight:
    def __init__(self):
        self.pitch = Motion()
        self.yaw = Motion()
        self.label = "懸停"
        self.active = True
        self.forward = False
        self.pressed = set()
        self.brake_end = None

    def key(self, key, pressed, now):
        if not pressed:
            self.pressed.discard(key)
            if key == "w" and self.forward:
                self.forward = False
                self.pitch.set(now, ((1, 0),))
                self.label = "放開 W，回正"
            return None
        if key in self.pressed or key not in CONTROL_KEYS:
            return None
        self.pressed.add(key)
        if key == "escape":
            return "exit"
        if key == " ":
            self.active = self.forward = False
            self.brake_end = None
            self.pitch, self.yaw = Motion(), Motion()
            self.label = "已停止／HOME"
            return "home"
        self.active = True
        if key in ("w", "s", "h", "r"):
            self.forward = key == "w"
            self.brake_end = now + 2.5 if key == "s" else None
            actions = {
                "w": ("前進", ((1, -15),)),
                "s": ("煞車／後退", ((1, 12), (1.5, 12), (2.5, 0))),
                "h": ("懸停回正", ((1, 0),)),
                "r": ("雙軸重設", ((1, 0),)),
            }
            self.label, points = actions[key]
            self.pitch.set(now, points)
            if key == "r":
                self.yaw.set(now, ((1, 0),))
        if key in ("a", "d"):
            target = self.yaw.target + (-15 if key == "a" else 15)
            self.yaw.set(now, ((1, min(YAW_LIMITS[1], max(YAW_LIMITS[0], target))),))
            self.label = "左轉" if key == "a" else "右轉"
        return None

    def at(self, now):
        if self.brake_end is not None and now >= self.brake_end:
            self.brake_end = None
            if self.label == "煞車／後退":
                self.label = "懸停"
        return self.pitch.at(now), self.yaw.at(now), self.label


def run_motion(session, scenario, keys):
    keyboard = KeyboardFlight()
    start = session.now()
    schedule = TrackSchedule(start)
    key_events = []
    while True:
        for _ in range(64):
            try:
                key, pressed = keys.get_nowait()
            except queue.Empty:
                break
            if scenario:
                if pressed and key in ("escape", " "):
                    return start, session.now(), key_events, False
                continue
            when = session.now()
            if pressed and key in CONTROL_KEYS and key not in keyboard.pressed:
                key_events.append((when - start, key))
            action = keyboard.key(key, pressed, when)
            if action == "exit":
                return start, session.now(), key_events, True
            if action == "home":
                session.require("HOME")
        now = session.now()
        elapsed = now - start
        if schedule.due(now):
            pitch, yaw, label = scenario.at(elapsed) if scenario else keyboard.at(now)
            session.progress = f"{scenario.name if scenario else '鍵盤控制'}｜{label}"
            if scenario or keyboard.active:
                session.send_track(pitch, yaw)
            if scenario and elapsed >= scenario.duration:
                # 保留末端命令到下一個時槽，讓接收端取得最後一筆姿態。
                for value in session.until(schedule.deadline):
                    check_flight_response(value)
                return start, session.now(), key_events, True
        check_flight_response(session.receive(min(0.04, max(0, schedule.deadline - session.now()))))


def check_flight_response(value):
    if isinstance(value, str) and value.startswith(("ERR", "WARN TRACK TIMEOUT")):
        raise RuntimeError(f"TRACK 中止：{value}")


def error_stats(errors):
    if not len(errors):
        return None
    return (float(np.sqrt(np.mean(np.square(errors)))), float(np.max(np.abs(errors))), float(np.mean(errors)))


def estimate_delay(time_s, target, measured):
    # 先重採樣成等距時間，再比較變化率，避免定點偏差或長時間懸停主導互相關。
    if len(time_s) < 10 or time_s[-1] - time_s[0] < 0.3:
        return None
    dt = 0.01
    grid = np.arange(time_s[0], time_s[-1], dt)
    a = np.diff(np.interp(grid, time_s, target))
    b = np.diff(np.interp(grid, time_s, measured))
    if np.linalg.norm(a) < 1e-6 or np.linalg.norm(b) < 1e-6:
        return None
    max_lag = min(100, len(a) // 4)
    correlations = []
    for lag in range(max_lag + 1):
        x, y = (a[:-lag], b[lag:]) if lag else (a, b)
        x, y = x - x.mean(), y - y.mean()
        norm = np.linalg.norm(x) * np.linalg.norm(y)
        correlations.append(float(x @ y / norm) if norm else -1)
    best = int(np.argmax(correlations))
    return best * 10 if correlations[best] >= 0.2 else None


def mark_key_presses(axis, key_events):
    # 離散事件只標按鍵時刻，不用分段底色遮住曲線。
    times, keys = zip(*key_events)
    transform = axis.get_xaxis_transform()
    axis.plot(times, [0.94] * len(times), "v", markersize=4, color="0.3",
              transform=transform, label="Key press")
    for stamp, key in zip(times, keys):
        label = {" ": "Space", "escape": "Esc"}.get(key, key.upper())
        axis.text(stamp, 0.88, label, transform=transform, ha="center", va="top", fontsize=7)


def report_flight(session, scenario, measurement, status):
    import matplotlib.pyplot as plt

    start, end, key_events, completed = measurement
    samples = [s for s in session.samples if start <= s.pc_time <= end]
    if not samples:
        raise RuntimeError("飛行期間沒有收到有效姿態資料")
    pc_time = np.array([s.pc_time - start for s in samples])
    device_time = np.array([((s.time_ms - samples[0].time_ms) & 0xFFFFFFFF) / 1000 for s in samples])
    target = np.array([s.cmdP for s in samples])
    measured = np.array([s.pitch for s in samples])
    errors = measured - target
    rmse, max_error, mean = error_stats(errors)
    delay = None
    if np.all(np.diff(device_time) > 0) and not session.quality.discontinuities:
        delay = estimate_delay(device_time, target, measured)
    delay_text = f"{delay} ms" if delay is not None else "無法可靠估計"
    # 只有劇本按規格時間分段。互動模式另外記錄鍵盤事件。
    segments = ([(frame.t, frame.label) for frame in scenario.frames[:-1]] if scenario else [])
    boundaries = [t for t, _ in segments]
    by_label = defaultdict(list)
    for stamp, error in zip(pc_time, errors):
        index = bisect_right(boundaries, stamp) - 1
        if index >= 0:
            by_label[segments[index][1]].append(error)
    label = scenario.name if scenario else "鍵盤控制"
    safe_label = label.replace("|", "／").replace("\n", " ")
    backlash = next((field.removeprefix("BACKLASH=") + "°" for field in status.split()
                     if field.startswith("BACKLASH=")), "韌體未回報")
    report = [f"# V8 飛行追蹤｜{session.label}", "",
              f"- 開始時 TRACK Pitch 補償設定：{backlash}", "",
              "動態追蹤，未使用單向趨近，誤差包含機構間隙、遲滯與動態延遲，與 autotest 定點精度不可直接比較。",
              "", f"- 模式：{safe_label}", f"- 開始時間：{session.start.isoformat()}",
              f"- 執行狀態：{'完成' if completed else '提前結束'}",
              f"- 韌體 STATUS：`{status.replace(chr(96), chr(39))}`",
              f"- Pitch RMSE {rmse:.3f}°、最大絕對誤差 {max_error:.3f}°、平均誤差 {mean:+.3f}°",
              f"- Pitch 延遲估計（互相關）：{delay_text}",
              "- Yaw 為命令值（MPU6050 無磁力計），不列入誤差計算。",
              f"- 資料品質：{session.quality.summary()}"]
    if session.label != "實測":
        report.insert(4, "此為模擬結果。FakeDevice 未建模硬體遲滯。")
    if scenario:
        report.extend(["", "| 動作 | 樣本 | Pitch RMSE (°) |", "| --- | ---: | ---: |"])
        for action, values in by_label.items():
            safe_action = action.replace("|", "／").replace("\n", " ")
            report.append(f"| {safe_action} | {len(values)} | {error_stats(values)[0]:.3f} |")
    (session.output / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")

    fig, (pitch_axis, yaw_axis) = plt.subplots(2, 1, sharex=True, figsize=(12, 6))
    try:
        pitch_axis.plot(pc_time, target, "--", label="Target Pitch")
        pitch_axis.plot(pc_time, measured, label="Measured Pitch")
        yaw_axis.plot(pc_time, [s.cmdY for s in samples], label="Yaw command only")
        if key_events:
            mark_key_presses(pitch_axis, key_events)
        for index, (begin, _) in enumerate(segments):
            finish = segments[index + 1][0] if index + 1 < len(segments) else end - start
            for axis in (pitch_axis, yaw_axis):
                axis.axvspan(begin, finish, color=f"C{index % 10}", alpha=0.10)
            # 段落名稱放在圖下方的圖例，保留曲線空間。
            pitch_axis.text((begin + finish) / 2, 0.98, str(index + 1),
                            transform=pitch_axis.get_xaxis_transform(), ha="center", va="top", fontsize=8)
        if segments:
            from matplotlib.font_manager import fontManager

            fonts = {font.name for font in fontManager.ttflist}
            font = next((name for name in ("Microsoft JhengHei", "Noto Sans CJK TC", "PingFang TC")
                         if name in fonts), None)
            captions = [f"{i + 1} {name}" if font else f"{i + 1} Segment {i + 1}"
                        for i, (_, name) in enumerate(segments)]
            for row in range(0, len(captions), 5):
                fig.text(0.5, 0.035 * (1 + (len(captions) - 1 - row) // 5), "   |   ".join(captions[row:row + 5]),
                         ha="center", fontsize=8, fontfamily=font)
        for axis in (pitch_axis, yaw_axis):
            axis.set_ylabel("deg")
            axis.legend(loc="lower right")
        yaw_axis.set_xlabel("Flight time (s)")
        fig.suptitle("V8 | FLIGHT " + ("HARDWARE" if session.label == "實測" else "SIMULATION"))
        fig.tight_layout(rect=(0, min(0.35, 0.035 * math.ceil(len(segments) / 5) + 0.025), 1, 1))
        fig.savefig(session.output / "plot.png")
    finally:
        plt.close(fig)
    print(f"Flight｜{session.label}｜Pitch RMSE {rmse:.3f}°｜最大 {max_error:.3f}°｜延遲 {delay_text}")
    print(f"報告：{session.output / 'report.md'}")
    return completed
