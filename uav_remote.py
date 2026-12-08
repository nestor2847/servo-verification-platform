"""手持遙控的桌上雲台監看與紀錄。控制留在 ESP32 主板。"""
import argparse
from bisect import bisect_right
from concurrent.futures import ThreadPoolExecutor
import csv
from dataclasses import astuple, dataclass
import math
from pathlib import Path
import signal
import threading

import numpy as np

import uav_hw_v8 as v8
from uav_flight_v8 import estimate_delay, error_stats

REMOTE_FIELDS = ("pc_time", "seq", "time_ms", "src", "hand_pitch", "hand_roll",
                 "button", "active", "link", "rssi", "rx_loss", "rx_overwrite", "button_raw", "sensor_ok")


@dataclass(frozen=True)
class RemoteSample:
    pc_time: float
    seq: int
    time_ms: int
    src: str
    hand_pitch: float
    hand_roll: float
    button: int
    active: int
    link: int
    rssi: int
    rx_loss: int
    rx_overwrite: int | None = None
    button_raw: int | None = None
    sensor_ok: int | None = None


def parse_remote(line, stamp):
    fields = line.strip().split(",")
    if len(fields) not in (11, 12, 14) or fields[0] != "$R":
        raise ValueError("invalid remote row")
    seq, device_time = map(int, fields[1:3])
    source = fields[3]
    pitch, roll = map(float, fields[4:6])
    button, active, link, rssi, lost = map(int, fields[6:11])
    overwritten = int(fields[11]) if len(fields) >= 12 else None
    button_raw, sensor_ok = map(int, fields[12:]) if len(fields) == 14 else (-1, None)
    if (source not in ("E", "W") or not all(math.isfinite(v) for v in (pitch, roll))
            or not all(v in (0, 1) for v in (button, active, link))
            or not all(0 <= v <= v8.COUNTER_MASK for v in (seq, device_time, lost))
            or (overwritten is not None and not 0 <= overwritten <= v8.COUNTER_MASK)
            or button_raw not in (-1, 0, 1) or sensor_ok not in (None, 0, 1)
            or not -128 <= rssi <= 127):
        raise ValueError("invalid remote value")
    return RemoteSample(stamp, seq, device_time, source, pitch, roll, button, active, link, rssi, lost,
                        overwritten, None if button_raw == -1 else button_raw, sensor_ok)


class RemoteSession(v8.Session):
    def __init__(self, device, output, *, label, source, interrupt=None):
        super().__init__(device, output, label, interrupt=interrupt)
        self.source = source
        self.remote_samples = []
        self.remote_file = (output / "remote.csv").open("x", newline="", encoding="utf-8")
        self.remote_csv = csv.writer(self.remote_file)
        self.remote_csv.writerow(REMOTE_FIELDS)
        self.link = None
        self.disconnects = 0
        self.seq_resets = 0
        self.remote_bad = 0
        self.status_snapshot = None
        self.sensor_counters = {}

    def record(self, item):
        timestamp, line = item
        stamp = timestamp - self.origin
        if line.startswith(("$R,", "$R\r", "$R\n")) or line == "$R":
            self.quality.total_lines += 1
            try:
                data = parse_remote(line, stamp)
            except ValueError:
                self.remote_bad += 1
                return None
            self.remote_samples.append(data)
            self.remote_csv.writerow(astuple(data))
            self.record_link(bool(data.link), stamp)
            return data
        value = super().record(item)
        if isinstance(value, str):
            if value.startswith("OK STATUS "):
                fields = dict(part.split("=", 1) for part in value.split() if "=" in part)
                if fields.get("REMOTE") == "ON":
                    try:
                        overwritten = int(fields["RX_OVERWRITE"]) if "RX_OVERWRITE" in fields else None
                        self.status_snapshot = (int(fields["RX"]), int(fields["RX_LOSS"]), overwritten,
                                                fields["TEST"] == "1")
                        self.sensor_counters = {key: int(fields[key])
                                                for key in ("DYN_HOLD", "INVALID_RANGE", "INVALID_I2C")
                                                if key in fields}
                    except (KeyError, ValueError):
                        pass
            elif value == "WARN REMOTE SEQ RESET":
                self.seq_resets += 1
            elif value in ("WARN REMOTE LINK", "WARN REMOTE IMU"):
                self.record_link(False, stamp)
        return value

    def record_link(self, linked, stamp):
        if linked == self.link:
            return
        self.disconnects += int(self.link is True and not linked)
        recovering = self.link is False and linked
        self.link = linked
        self.events.writerow((stamp, "link", ("LINK RECOVERED" if recovering else "LINK OK") if linked else "LINK LOST"))
        self.events_file.flush()

    def remote_info(self):
        if self.status_snapshot is not None:
            return self.status_snapshot
        if self.remote_samples:
            last = self.remote_samples[-1]
            return None, last.rx_loss, last.rx_overwrite, False
        return None, None, None, False

    def banner(self):
        label = "ESP-NOW" if self.source == "ESPNOW" else "Wire1"
        state = "OK" if self.link else "LOST"
        rx, lost, overwritten, test = self.remote_info()
        rate = f"{lost/(rx+lost):.2%}" if overwritten is not None and rx is not None and rx + lost and self.source == "ESPNOW" else "—"
        if not self.remote_samples:
            return f"{label}｜LINK {state}｜等待遙控資料"
        last = self.remote_samples[-1]
        rssi = f"{last.rssi} dBm" if self.source == "ESPNOW" and self.link else "—"
        pressed = last.button if last.button_raw is None else last.button_raw
        button = "控制中" if last.active and self.link else "按住／等待" if pressed else "放開"
        return (f"{label}｜LINK {state}｜RSSI {rssi}｜漏包 {rate}｜手 P {last.hand_pitch:+.1f}° "
                f"R {last.hand_roll:+.1f}°｜{button}｜{'TEST（手部模擬）' if test else 'IMU'}")

    def close_remote(self):
        # 先停遙控源，再沿用 V8 的停串流、HOME 與關埠。
        self.interrupt = None
        self.cancelled.clear()
        try:
            for text in ("STATUS", "REMOTE OFF"):
                try:
                    self.require(text)
                except (OSError, RuntimeError, TimeoutError) as exc:
                    print(f"{text} 未確認：{exc}")
        finally:
            try:
                self.close()
            finally:
                self.remote_file.close()


def run_monitor(session):
    from matplotlib import pyplot as plt
    from uav_liveview_v8 import HISTORY_SECONDS, UPDATE_MS, LiveView

    figure = plt.figure(figsize=(13, 7.5))
    canvas = figure.canvas
    title = "REMOTE | HARDWARE（實測）" if session.label == "實測" else "REMOTE | SIMULATION（模擬）"
    view = LiveView(figure, title, blit=True, key_help="Esc 結束並回 HOME")

    def read():
        deadline = session.now() + 1
        while not v8.interrupted(session.interrupt) and not session.cancelled.is_set():
            if session.now() >= deadline:
                try:
                    session.send_command("STATUS", timeout=0.5)
                except TimeoutError:
                    pass
                deadline = session.now() + 1
            else:
                session.receive(0.05)

    def escape(event):
        if event.key == "escape":
            stop_view()

    def stop_view():
        timer.stop()
        quit_tk = getattr(getattr(canvas.manager, "window", None), "quit", None)
        if callable(quit_tk):
            quit_tk()
        else:
            plt.close(figure)

    with ThreadPoolExecutor(max_workers=1) as executor:
        task = executor.submit(read)

        def redraw():
            if v8.interrupted(session.interrupt) or task.done():
                stop_view()
                return
            end = len(session.samples)
            if end:
                limit = session.samples[end - 1].pc_time - HISTORY_SECONDS
                start = end - 1
                while start > 0 and session.samples[start - 1].pc_time >= limit:
                    start -= 1
                samples = session.samples[start:end]
            else:
                samples = []
            interval = session.quality.mean_ms
            view.update(samples, session.banner(), rate=1000 / interval if interval else 0, dropped=session.quality.dropped)
            view.render()

        timer = canvas.new_timer(interval=UPDATE_MS)
        timer.add_callback(redraw)
        canvas.mpl_connect("key_press_event", escape)
        canvas.mpl_connect("close_event", lambda _: timer.stop())
        timer.start()
        try:
            plt.show()
        except Exception as exc:
            if not v8.tk_interrupt_error(exc, session.interrupt):
                raise
        finally:
            timer.stop()
            session.cancelled.set()
            try:
                plt.close(figure)
            except Exception as exc:
                if not v8.tk_interrupt_error(exc, session.interrupt):
                    raise
        try:
            task.result()
        except KeyboardInterrupt:
            pass


def control_interruptions(frames):
    counts = dict.fromkeys(("放開按鈕", "感測器無效", "斷線", "無法判定"), 0)
    for previous, current in zip(frames, frames[1:]):
        if previous.active and not current.active:
            # 同一筆同時出現多種狀態時，以連線、感測器、按鈕依序分類。
            if not current.link:
                reason = "斷線"
            elif current.sensor_ok == 0:
                reason = "感測器無效"
            elif current.sensor_ok == 1 and current.button_raw == 0:
                reason = "放開按鈕"
            else:
                reason = "無法判定"
            counts[reason] += 1
    return counts


def write_report(session):
    from matplotlib import pyplot as plt

    frames = session.remote_samples
    stamps = [row.pc_time for row in frames]
    # $R 為 20 Hz；只用連線且實際作用中的時段估算誤差。
    active_seconds = sum(max(0, min(0.20, end.pc_time - start.pc_time))
                         for start, end in zip(frames, frames[1:]) if start.active and start.link)
    groups, group = [], []
    for sample in session.samples:
        index = bisect_right(stamps, sample.pc_time) - 1
        if index >= 0 and frames[index].active and frames[index].link and sample.pc_time - stamps[index] <= 0.20:
            group.append(sample)
        elif group:
            groups.append(group)
            group = []
    if group:
        groups.append(group)
    errors = [s.pitch - s.cmdP for block in groups for s in block]
    stats = error_stats(errors)
    delay = None
    if groups:
        span = max(groups, key=len)
        device_times = np.array([((s.time_ms - span[0].time_ms) & v8.COUNTER_MASK) / 1000 for s in span])
        if np.all(np.diff(device_times) > 0):
            delay = estimate_delay(device_times, [s.cmdP for s in span], [s.pitch for s in span])
    rx, lost, overwritten, test = session.remote_info()
    loss_count = "無適用資料"
    percent = "無適用資料"
    if session.source == "ESPNOW" and lost is not None:
        loss_count = (str(lost) if overwritten is not None else
                      f"無法拆分（舊版混合計數 {lost}）")
        if overwritten is not None and rx is not None and rx + lost:
            percent = f"{lost/(rx+lost):.2%}（RX={rx}）"
    overwrite_count = str(overwritten) if overwritten is not None else "未回報"
    interruptions = control_interruptions(frames)
    interruption_counts = "、".join(f"{reason} {count}" for reason, count in interruptions.items())
    sensor_counts = "、".join(f"{key}={value}" for key, value in session.sensor_counters.items()) or "未回報"
    lines = [f"# 手持遙控 V1｜{session.label}", "", f"- 開始：{session.start.isoformat()}",
             f"- 來源：{session.source}，最後回報模式：{'TEST（手部角度模擬）' if test else 'IMU／未回報 TEST'}",
             f"- 控制時長（20 Hz 狀態估計）：{active_seconds:.2f} s",
             f"- Pitch RMSE：{f'{stats[0]:.3f}°' if stats else '無有效控制樣本'}",
             f"- Pitch 延遲（最長連續控制區間之互相關）：{str(delay) + ' ms' if delay is not None else '無法可靠估計'}",
             f"- RX_LOSS：{loss_count}（接收端未收到的序號數，來自 ESP-NOW callback 的序號缺口）",
             f"- RX_OVERWRITE：{overwrite_count}（已收到、但主迴圈取出前被新資料覆蓋的筆數）",
             f"- 無線漏包率：{percent}", f"- 斷線次數：{session.disconnects}",
             f"- 序號基準重設次數：{session.seq_resets}",
             f"- 控制中斷次數：{sum(interruptions.values())}（{interruption_counts}）",
             "- 中斷分類採 20 Hz 的 active 由 1 轉 0。多種狀態同時出現時，優先順序為斷線、感測器無效、放開按鈕。",
             f"- 感測器累計診斷（裝置 STATUS）：{sensor_counts}",
             f"- 遙控格式錯誤：{session.remote_bad}", f"- 遙測品質：{session.quality.summary()}",
             "- Yaw 使用命令值，未納入追蹤誤差。"]
    (session.output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, (pitch_axis, link_axis) = plt.subplots(2, 1, sharex=True, figsize=(10, 5))
    try:
        times = [s.pc_time for s in session.samples]
        pitch_axis.plot(times, [s.cmdP for s in session.samples], "--", label="Target Pitch")
        pitch_axis.plot(times, [s.pitch for s in session.samples], label="Measured Pitch")
        link_axis.step(stamps, [s.active for s in frames], where="post", label="Control active")
        link_axis.step(stamps, [s.link for s in frames], where="post", label="Link OK")
        for axis in (pitch_axis, link_axis):
            axis.legend()
        pitch_axis.set_ylabel("Angle (deg)")
        link_axis.set_xlabel("PC elapsed time (s)")
        fig.suptitle("REMOTE | " + ("HARDWARE" if session.label == "實測" else "SIMULATION"))
        fig.tight_layout()
        fig.savefig(session.output / "plot.png")
    finally:
        plt.close(fig)


def run(args, device_factory=v8.SerialDevice, *, label="實測", interrupt=None):
    output = v8.run_directory(args.out, "remote")
    device = device_factory(args.port, args.baud)
    try:
        session = RemoteSession(device, output, label=label, source="WIRED" if args.wired else "ESPNOW",
                                interrupt=interrupt)
    except BaseException:
        device.close()
        raise
    try:
        session.wait_ready(recalibrate=True)
        session.require("STREAM ON")
        session.require("REMOTE ON " + session.source)
        run_monitor(session)
    finally:
        session.close_remote()
        print(session.quality.summary())
    write_report(session)
    print(f"報告：{output / 'report.md'}")


def main(argv=None):
    parser = argparse.ArgumentParser(description="ESP32 桌上型雲台的手持遙控監看")
    parser.add_argument("--port", required=True)
    parser.add_argument("--wired", action="store_true")
    parser.add_argument("--baud", type=int, default=v8.BAUD)
    parser.add_argument("--out", type=Path, default=Path("logs"))
    args = parser.parse_args(argv)
    if args.baud <= 0:
        parser.error("--baud 必須為正整數")
    interrupt = threading.Event()
    old = signal.signal(signal.SIGINT, lambda *_: interrupt.set())
    try:
        run(args, interrupt=interrupt)
        if interrupt.is_set():
            raise KeyboardInterrupt
        return 0
    except KeyboardInterrupt:
        print("已中止")
        return 130
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"遙控監看失敗：{exc}")
        return 2
    finally:
        signal.signal(signal.SIGINT, old)


if __name__ == "__main__":
    raise SystemExit(main())
