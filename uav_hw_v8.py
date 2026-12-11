"""Python V8：桌上型雲台的 UART 監看、回放及自動驗證。"""
import argparse
import csv
import math
import queue
import signal
import statistics
import threading
import time
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

BAUD = 921600
YAW_GYRO_SIGN = 1
GYRO_COUNTS_PER_DPS = 32.8
COUNTER_MASK = 0xFFFFFFFF
HALF_COUNTER = 1 << 31
FIELDS = ("seq", "time_ms", "cmdP", "cmdY", "ax", "ay", "az", "gx", "gy", "gz", "roll", "pitch")
RAW_FIELDS = ("pc_time", *FIELDS)
RESULT_FIELDS = ("mode", "target", "repeat", "measured", "error", "settle_time_s", "settled")


@dataclass(frozen=True)
class Sample:
    pc_time: float
    seq: int
    time_ms: int
    cmdP: float
    cmdY: float
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    roll: float
    pitch: float


def parse_line(line, pc_time=0.0):
    """解析資料或控制回應。無效資料列拋出 ValueError，其他診斷文字略過。"""
    line = line.strip()
    if line.startswith(("OK ", "ERR ", "WARN ")) or line in ("OK", "ERR"):
        return line
    if line.startswith("$R,") or line == "$R":
        return None
    parts = line.split(",")
    if parts[0] != "$D":
        if line.startswith("$D"):
            raise ValueError("invalid data prefix")
        return None
    if len(parts) != 13:
        raise ValueError("invalid data field count")
    seq, millis = map(int, parts[1:3])
    values = tuple(map(float, parts[3:]))
    if not (0 <= seq <= COUNTER_MASK and 0 <= millis <= COUNTER_MASK) or not all(map(math.isfinite, values)):
        raise ValueError("invalid data value")
    return Sample(pc_time, seq, millis, *values)


class Quality:
    def __init__(self):
        self.total_lines = self.bad_lines = self.received = self.dropped = 0
        self.discontinuities = 0
        self.previous = None
        self.intervals = self.elapsed_ms = self.max_ms = 0

    def add(self, sample):
        self.received += 1
        if self.previous is not None:
            jump = (sample.seq - self.previous.seq) & COUNTER_MASK
            elapsed = (sample.time_ms - self.previous.time_ms) & COUNTER_MASK
            if 0 < jump < HALF_COUNTER and 0 < elapsed < HALF_COUNTER:
                self.dropped += jump - 1
                self.intervals += 1
                self.elapsed_ms += elapsed
                self.max_ms = max(self.max_ms, elapsed)
            else:
                # 重啟或倒序與正常 32 位元回捲分開處理，不累加巨量掉包。
                self.discontinuities += 1
        self.previous = sample

    @property
    def drop_rate(self):
        expected = self.received + self.dropped
        return self.dropped / expected if expected else 0.0

    @property
    def mean_ms(self):
        return self.elapsed_ms / self.intervals if self.intervals else 0.0

    def summary(self):
        hz = 1000 / self.mean_ms if self.mean_ms else 0.0
        return (f"總行數 {self.total_lines}｜有效資料 {self.received}｜掉包 {self.dropped} "
                f"({self.drop_rate:.3%})｜bad_lines {self.bad_lines}｜取樣率 {hz:.2f} Hz "
                f"（平均間隔 {self.mean_ms:.2f} ms，最大 {self.max_ms} ms）"
                f"｜序列中斷 {self.discontinuities}")


class SerialDevice:
    def __init__(self, port, baud):
        import serial

        # 先設定控制線，再開埠，避免 pyserial 以預設高狀態開啟。
        self.serial = serial.Serial(port=None, baudrate=baud, timeout=0.1, write_timeout=0.5)
        self.serial.dtr = self.serial.rts = False
        self.serial.port = port
        self.serial.open()
        self.inbox = queue.Queue()
        self.stopping = threading.Event()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    now = staticmethod(time.monotonic)

    def _read(self):
        # readline 的逾時可能拆開一行，保留片段直到收到 LF。
        pending = bytearray()
        discard = False
        try:
            while not self.stopping.is_set():
                chunk = self.serial.readline(1024)
                if not chunk:
                    continue
                if not discard:
                    pending.extend(chunk)
                    discard = len(pending) > 1024
                if chunk.endswith(b"\n"):
                    line = "$D,overlong" if discard else pending.decode("ascii", errors="replace")
                    self.inbox.put((self.now(), line))
                    pending.clear()
                    discard = False
        except (OSError, ValueError) as exc:
            if not self.stopping.is_set():
                self.inbox.put(exc)

    def read(self, timeout):
        try:
            item = self.inbox.get(timeout=max(0, timeout))
        except queue.Empty:
            return None
        if isinstance(item, Exception):
            raise item
        return item

    def write(self, text):
        self.serial.write((text + "\n").encode("ascii"))

    def close(self):
        self.stopping.set()
        try:
            self.serial.dtr = False
        finally:
            try:
                self.serial.rts = False
            finally:
                try:
                    self.serial.close()
                finally:
                    self.reader.join()


class Session:
    def __init__(self, device, output, label, *, interrupt=None):
        self.device = device
        self.output = output
        self.label = label
        self.samples = []
        self.quality = Quality()
        self.cancelled = threading.Event()
        self.interrupt = interrupt
        self.progress = ""
        self.zero_completions = 0
        self.start = datetime.now().astimezone()
        self.origin = device.now()
        self.raw_file = (output / "raw.csv").open("x", encoding="utf-8", newline="")
        self.events_file = (output / "events.csv").open("x", encoding="utf-8", newline="")
        self.raw = csv.writer(self.raw_file)
        self.events = csv.writer(self.events_file)
        self.raw.writerow(RAW_FIELDS)
        self.events.writerow(("pc_time", "event", "text"))

    def now(self):
        return self.device.now() - self.origin

    def receive(self, timeout):
        if self.cancelled.is_set() or interrupted(self.interrupt):
            raise KeyboardInterrupt
        item = self.device.read(timeout)
        return self.record(item) if item is not None else None

    def record(self, item):
        timestamp, line = item
        stamp = timestamp - self.origin
        self.quality.total_lines += 1
        try:
            value = parse_line(line, stamp)
        except ValueError:
            self.quality.bad_lines += 1
            return None
        if isinstance(value, Sample):
            self.samples.append(value)
            self.raw.writerow((value.pc_time, *(getattr(value, key) for key in FIELDS)))
            self.quality.add(value)
        elif isinstance(value, str):
            if value == "OK ZERO":
                self.zero_completions += 1
            self.events.writerow((stamp, "response", value))
            self.events_file.flush()
        return value

    def until(self, deadline):
        while self.now() < deadline:
            yield self.receive(min(0.10, deadline - self.now()))

    def wait_ready(self, *, recalibrate=False, home_first=False):
        deadline = self.now() + 10
        status = "尚無 STATUS 回應"
        homed = False
        while self.now() < deadline:
            try:
                status = self.send_command("STATUS", timeout=min(0.5, deadline - self.now()))
            except TimeoutError:
                continue
            if status.startswith("OK STATUS"):
                fields = status.split()
                if recalibrate and ("ZERO=YES" in fields or "ZERO=NO" in fields):
                    if home_first:
                        # 上次展示可能停在 RAW P -45，先回 HOME 再走原有歸零路徑。
                        self.require("HOME")
                        for _ in self.until(self.now() + 2):
                            pass
                    # 以固定方向回 HOME，減少齒隙造成的零點差異。
                    self.require("ANGLE P 30")
                    for _ in self.until(self.now() + 1.5):
                        pass
                    self.require("HOME")
                    for _ in self.until(self.now() + 2):
                        pass
                    before = self.zero_completions
                    self.require("ZERO")
                    return self.finish_zero(before, self.now() + 10)
                if "ZERO=YES" in fields:
                    return status
                if "ZERO=NO" in fields:
                    if not homed:
                        self.require("HOME")
                        homed = True
                    before = self.zero_completions
                    response = self.send_command("ZERO")
                    if response == "OK ZERO START":
                        return self.finish_zero(before, deadline)
                    if response not in ("ERR ZERO not at HOME", "ERR ZERO busy"):
                        raise RuntimeError(f"ESP32 零點校正失敗：{response}")
            # 開機可能已在自動校正；等待完成後再查詢，不重複發 ZERO。
            for _ in self.until(min(deadline, self.now() + 0.15)):
                pass
        raise TimeoutError(f"ESP32 未在期限內完成零點校正：{status}")

    def finish_zero(self, previous_count, deadline):
        # START 只是受理。收到本次 OK ZERO 後才查詢校正結果。
        while self.zero_completions == previous_count and self.now() < deadline:
            self.receive(min(0.1, deadline - self.now()))
        if self.zero_completions == previous_count:
            raise TimeoutError("ESP32 未在期限內回覆 OK ZERO")
        status = self.require("STATUS")
        if "ZERO=YES" not in status.split():
            raise RuntimeError(f"ESP32 零點校正未就緒：{status}")
        return status

    def send_command(self, text, timeout=2.0):
        text = " ".join(text.upper().split())
        if not text:
            raise ValueError("指令不可為空")
        verb = text.split()[0]
        # 先消化已抵達的資料與控制行，避免用前一個指令的回應配對。
        backlog_deadline = self.now() + 0.05
        for _ in range(256):
            if self.now() >= backlog_deadline:
                break
            if self.receive(0) is None:
                break
        sent = self.last_sent = self.now()
        self.events.writerow((sent, "command", text))
        self.events_file.flush()
        self.device.write(text)
        for value in self.until(sent + timeout):
            if not isinstance(value, str):
                continue
            if value.startswith("ERR ") or value == "ERR":
                return value
            expected = "OK " + verb
            if value == expected or value.startswith(expected + " "):
                # ZERO 完成通知是非同步事件；只接受指令的 START 回應。
                if verb != "ZERO" or value == "OK ZERO START":
                    return value
        raise TimeoutError(f"等待指令回應逾時：{text}")

    def send_track(self, pitch, yaw):
        # TRACK 成功沒有 ACK；接收與檢查錯誤由飛行迴圈處理。
        self.send_unacknowledged(f"TRACK {pitch:.3f} {yaw:.3f}")

    def send_unacknowledged(self, text):
        self.events.writerow((self.now(), "command", text))
        self.device.write(text)

    def require(self, text):
        response = self.send_command(text)
        if response.startswith("ERR"):
            raise RuntimeError(f"{text}：{response}")
        return response

    def close(self):
        self.cancelled.clear()
        aborting = interrupted(self.interrupt)
        self.interrupt = None  # 清理指令仍需接收 ACK，不再中斷序列埠清理。
        try:
            for text in ("STREAM OFF", "HOME"):
                try:
                    self.require(text)
                except (OSError, TimeoutError, RuntimeError, ValueError) as exc:
                    if not aborting:
                        print(f"清理指令 {text} 未確認：{exc}")
            # 留一個讀取逾時讓尾端資料進入佇列；關埠並結束讀取執行緒後再清空。
            for _ in self.until(self.now() + 0.15):
                pass
        except (OSError, ValueError) as exc:
            if not aborting:
                print(f"序列埠清理時讀取失敗：{exc}")
        finally:
            try:
                self.device.close()
            finally:
                try:
                    while (item := self.device.read(0)) is not None:
                        self.record(item)
                finally:
                    self.raw_file.close()
                    self.events_file.close()


def run_directory(root, mode):
    root.mkdir(parents=True, exist_ok=True)
    stem = f"{mode}_{datetime.now():%Y%m%d_%H%M%S}"
    for suffix in range(10000):
        path = root / (stem if not suffix else f"{stem}_{suffix:02}")
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise RuntimeError("無法建立執行資料夾")


class Stability:
    def __init__(self):
        self.window = deque()
        self.good_since = None

    def add(self, when, pitch):
        # 保留半秒邊界前一筆，並在資料中斷時重新開始累計。
        if self.window and when - self.window[-1][0] > 0.10:
            self.window.clear()
            self.good_since = None
        self.window.append((when, pitch))
        while len(self.window) > 1 and self.window[1][0] <= when - 0.5:
            self.window.popleft()
        values = [value for _, value in self.window]
        span = max(values) - min(values)
        good = when - self.window[0][0] >= 0.5 - 1e-9 and span < 0.5
        if not good:
            self.good_since = None
            return False
        if self.good_since is None:
            self.good_since = when
        return when - self.good_since >= 1.0 - 1e-9


def collect_pitch(session, target, repeat, mode):
    raw = mode == "uncalibrated"
    session.require("RAW P 60" if raw else "ANGLE P 30")
    for _ in session.until(session.now() + 1.5):
        pass

    command = f"RAW P {round(90 - target)}" if raw else f"ANGLE P {target:g}"
    index = len(session.samples)
    session.require(command)
    sent = session.last_sent
    deadline = sent + 3.0
    stability = Stability()
    first_ms = None
    settled_at = None

    # ACK 等候期間也會記錄資料；用索引保留送出指令後的樣本。
    pending = deque(session.samples[index:])
    while pending or session.now() < deadline:
        value = pending.popleft() if pending else session.receive(min(0.1, deadline - session.now()))
        if isinstance(value, Sample) and sent <= value.pc_time <= deadline:
            if first_ms is None:
                first_ms = value.time_ms
            elapsed = ((value.time_ms - first_ms) & COUNTER_MASK) / 1000
            if stability.add(elapsed, value.pitch):
                settled_at = value.pc_time
                break

    row = dict(mode=mode, target=target, repeat=repeat, measured=None, error=None,
               settle_time_s=None, settled=settled_at is not None)
    if settled_at is None:
        return row
    row["settle_time_s"] = settled_at - sent
    end = settled_at + 1.0
    for _ in session.until(end):
        pass
    values = [s.pitch for s in session.samples[index:] if settled_at < s.pc_time <= end]
    if values:
        measured = statistics.fmean(values)
        row.update(measured=measured, error=measured - target)
    return row


def angle_statistics(rows):
    groups = {}
    for row in rows:
        groups.setdefault((row["mode"], row["target"]), []).append(row)
    result = []
    for (mode, target), group in groups.items():
        valid = [row for row in group if row["measured"] is not None]
        errors = [row["error"] for row in valid]
        result.append(dict(mode=mode, target=target, count=len(valid), expected=len(group),
                           mean_error=statistics.fmean(errors) if errors else None,
                           std=statistics.stdev(row["measured"] for row in valid) if len(valid) > 1 else None,
                           max_error=max(map(abs, errors), default=None),
                           mean_settle=statistics.fmean(row["settle_time_s"] for row in valid) if valid else None))
    return result


def failures_for(stats, quality, max_error, max_std, max_drop):
    failures = []
    if not stats:
        failures.append("沒有測試結果")
    for row in stats:
        # 比較模式的未校正基線是對照組；穩定及完整性要求仍適用。
        name = f"{row['mode']} {row['target']:g}°"
        if row["count"] != row["expected"]:
            failures.append(f"{name}：未穩定或缺少量測")
        if row["mode"] == "calibrated" and row["mean_error"] is not None:
            if abs(row["mean_error"]) > max_error:
                failures.append(f"{name}：平均誤差超過 {max_error:g}°")
            if row["std"] is not None and row["std"] > max_std:
                failures.append(f"{name}：標準差超過 {max_std:g}°")
    if quality.drop_rate > max_drop:
        failures.append(f"掉包率超過 {max_drop:.3%}")
    if quality.discontinuities:
        failures.append("序號或裝置時間發生中斷")
    return failures


def write_results(output, fields, rows):
    with (output / "results.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def fmt(value):
    return "—" if value is None else f"{value:.3f}"


def report_header(session, title, status, failures):
    verdict = "FAIL" if failures else "PASS"
    return [f"# V8 {title}｜{session.label}", "", f"- 測試時間：{session.start.isoformat()}",
            f"- 韌體 STATUS：`{status.replace(chr(96), chr(39))}`",
            f"- 判定：**{verdict}**", f"- 資料品質：{session.quality.summary()}", ""]


def finish_report(session, lines, failures):
    if failures:
        lines.extend(["", "## 未通過項目", "", *[f"- {reason}" for reason in failures]])
    (session.output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(("FAIL" if failures else "PASS") + f"｜{session.label}｜報告：{session.output / 'report.md'}")
    for reason in failures:
        print(f"  {reason}")


def plot_test(samples, output, label, compare_rows=None, *, yaw=False):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2 if compare_rows is not None else 1, 1, squeeze=False, figsize=(10, 6))
    try:
        axis = axes[0, 0]
        times = [s.pc_time for s in samples]
        if yaw:
            rate = axis.twinx()
            axis.plot(times, [s.cmdY for s in samples], label="Target Yaw")
            rate.plot(times, [YAW_GYRO_SIGN * s.gz / GYRO_COUNTS_PER_DPS for s in samples],
                      label="Yaw gyro rate", color="tab:orange")
            rate.set_ylabel("Rate (deg/s)")
            rate.legend(loc="upper right")
        else:
            axis.plot(times, [s.cmdP for s in samples], label="Target Pitch")
            axis.plot(times, [s.pitch for s in samples], label="Measured Pitch")
        axis.set(xlabel="PC elapsed time (s)", ylabel="Angle (deg)")
        axis.legend(loc="upper left")
        if compare_rows is not None:
            axis = axes[1, 0]
            for mode in ("uncalibrated", "calibrated"):
                rows = [r for r in compare_rows if r["mode"] == mode and r["measured"] is not None]
                axis.scatter([r["target"] for r in rows], [r["measured"] for r in rows], label=mode)
            targets = sorted({r["target"] for r in compare_rows})
            axis.plot(targets, targets, "--", label="Ideal")
            axis.set(xlabel="Target (deg)", ylabel="Measured (deg)")
            axis.legend()
        fig.suptitle("V8 | " + ("SIMULATION" if label == "模擬" else "HARDWARE"))
        fig.tight_layout()
        fig.savefig(output / "plot.png")
    finally:
        plt.close(fig)


def autotest(session, args):
    rows = []
    modes = ("uncalibrated", "calibrated") if args.compare else ("calibrated",)
    for mode in modes:
        for target in args.targets:
            for repeat in range(1, args.repeats + 1):
                session.progress = f"autotest：{mode} 第 {repeat}/{args.repeats} 次 目標 {target:g}°"
                rows.append(collect_pitch(session, target, repeat, mode))
    return rows


def report_autotest(session, args, status, rows):
    stats = angle_statistics(rows)
    failures = failures_for(stats, session.quality, args.max_mean_error, args.max_std, args.max_drop_rate / 100)
    write_results(session.output, RESULT_FIELDS, rows)
    lines = report_header(session, "Pitch 自動測試", status, failures)
    calibration = dict(part.split("=", 1) for part in status.split() if "=" in part)
    pitch0 = calibration.get("pitch0", "—")
    bias = calibration.get("gyroBias", "—")
    lines.extend([f"- 本次零點校正：pitch0 = {pitch0}°，陀螺儀偏移 = {bias} counts（X／Y／Z）。", ""])
    lines.extend([f"- 門檻：平均誤差絕對值 ≤ {args.max_mean_error:g}°、樣本標準差 ≤ {args.max_std:g}°、"
                  f"每次 3 秒內穩定、掉包率 ≤ {args.max_drop_rate:g}%。",
                  "- 樣本標準差使用 ddof=1；有效量測少於兩筆時顯示 —，不套用該項門檻。", "",
                  "| 模式 | 目標 (°) | 有效／預期 | 平均誤差 (°) | 樣本標準差 (°) | 最大絕對誤差 (°) | 平均穩定時間 (s) |",
                  "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"])
    for row in stats:
        lines.append(f"| {row['mode']} | {row['target']:g} | {row['count']}/{row['expected']} | "
                     f"{fmt(row['mean_error'])} | {fmt(row['std'])} | {fmt(row['max_error'])} | {fmt(row['mean_settle'])} |")
    if args.compare:
        by_key = {(r["mode"], r["target"]): r for r in stats}
        lines.extend(["", "## 校正前後比較", "",
                      "| 目標 (°) | 未校正平均誤差 (°) | 已校正平均誤差 (°) |",
                      "| --- | ---: | ---: |"])
        for target in args.targets:
            before = by_key["uncalibrated", target]["mean_error"]
            after = by_key["calibrated", target]["mean_error"]
            lines.append(f"| {target:g} | {fmt(before)} | {fmt(after)} |")
        maxima = [max((r["max_error"] for r in stats if r["mode"] == mode and r["max_error"] is not None),
                      default=None) for mode in ("uncalibrated", "calibrated")]
        improvement = maxima[0] - maxima[1] if None not in maxima else None
        lines.extend(["", f"最大絕對誤差由 {fmt(maxima[0])}° 到 {fmt(maxima[1])}°，減少 {fmt(improvement)}°。",
                      "PASS／FAIL 的誤差與標準差門檻套用於已校正組，兩組都必須穩定且資料完整。"])
    plot_test(session.samples, session.output, session.label, rows if args.compare else None)
    finish_report(session, lines, failures)
    print(f"{len(rows)} 次測試，{sum(r['measured'] is not None for r in rows)} 次取得穩定量測。")
    return not failures


def yawtest(session):
    rows = []
    failures = []
    for command, sign in (("ANGLE Y 20", 1), ("HOME", -1), ("ANGLE Y -20", -1), ("HOME", 1)):
        index = len(session.samples)
        session.require(command)
        sent = session.last_sent
        for _ in session.until(sent + 2):
            pass
        samples = [s for s in session.samples[index:] if sent <= s.pc_time <= sent + 2]
        rates = [YAW_GYRO_SIGN * s.gz / GYRO_COUNTS_PER_DPS for s in samples]
        hit = next((i for i, rate in enumerate(rates) if abs(rate) > 20), None)
        direction_ok = hit is not None and rates[hit] * sign > 0
        reaction = samples[hit].pc_time - sent if hit is not None else None
        integral = 0.0
        for index in range(1, len(samples)):
            dt = (samples[index].time_ms - samples[index - 1].time_ms) & COUNTER_MASK
            if 0 < dt < HALF_COUNTER:
                integral += (rates[index] + rates[index - 1]) * 0.5 * dt / 1000
        rows.append(dict(command=command, moved=hit is not None, direction_ok=direction_ok,
                         reaction_time_s=reaction, integrated_deg=integral if len(samples) > 1 else None))
        if not direction_ok:
            failures.append(f"{command}：未偵測到轉動或方向不符（預期符號 {sign:+d}）")
    return rows, failures


def report_yawtest(session, args, status, measurement):
    rows, failures = measurement
    if session.quality.drop_rate > args.max_drop_rate / 100 or session.quality.discontinuities:
        failures.append("串流掉包率超標或序列中斷")
    write_results(session.output, tuple(rows[0]), rows)
    lines = report_header(session, "Yaw 功能測試", status, failures)
    lines.extend(["| 指令 | 有轉 | 方向符合 | 反應時間 (s) | 積分角度 (°) |",
                  "| --- | --- | --- | ---: | ---: |"])
    for row in rows:
        lines.append(f"| {row['command']} | {row['moved']} | {row['direction_ok']} | "
                     f"{fmt(row['reaction_time_s'])} | {fmt(row['integrated_deg'])} |")
    lines.extend(["", "角度來自陀螺儀積分，僅供參考，會漂移。"])
    plot_test(session.samples, session.output, session.label, yaw=True)
    finish_report(session, lines, failures)
    return not failures

def display(samples, *, live=False, replay=False, tick=None, hardware=False, progress=None,
            quality=None, speed=1.0, flight_keys=None, key_help="", interrupt=None):
    import matplotlib.pyplot as plt
    from uav_liveview_v8 import HISTORY_SECONDS, UPDATE_MS, LiveView, ReplayTimeline

    if replay:
        title = "V8 | REPLAY（回放）"
        timeline = ReplayTimeline(samples, speed)
        quality = Quality()
    else:
        title = "V8 | HARDWARE（實測）" if hardware else "V8 | SIMULATION（模擬）"
        timeline = None
        quality = quality if quality is not None else Quality()
    if flight_keys is not None:
        title = "V8 | FLIGHT（實測）" if hardware else "V8 | FLIGHT（模擬）"
    figure = plt.figure(figsize=(13, 7.5))
    canvas = figure.canvas
    view = LiveView(figure, title, blit=True, key_help=key_help)
    if flight_keys is not None:
        # 飛行按鍵由本模式接管，避免 S、H、R 同時觸發工具列快捷鍵。
        canvas.mpl_disconnect(canvas.manager.key_press_handler_id)

        def post_key(event, pressed):
            if event.key:
                key = event.key.lower()
                flight_keys.put((" " if key == "space" else key, pressed))

        canvas.mpl_connect("key_press_event", lambda event: post_key(event, True))
        canvas.mpl_connect("key_release_event", lambda event: post_key(event, False))
    consumed = 0
    errors = []

    def redraw():
        nonlocal consumed
        # Tk 匯出圖片或銷毀視窗時可能暫時換掉畫布，此時略過重繪。
        if figure.canvas is not canvas or canvas.is_saving():
            return
        if interrupted(interrupt):
            timer.stop()
            quit_loop = getattr(getattr(canvas.manager, "window", None), "quit", None)
            if callable(quit_loop):
                quit_loop()  # Tk 先離開 mainloop，回到 Python 再銷毀畫布。
            else:
                plt.close(figure)
            return
        frame_started = time.monotonic()
        if tick:
            try:
                if tick() is False:
                    plt.close(figure)
                    return
            except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                errors.append(exc)
                plt.close(figure)
                return
        end = len(samples)
        subtitle = progress() if progress is not None else "monitor"
        if timeline is not None:
            end = timeline.visible_count()
            subtitle = f"replay ×{speed:g}" + (" | End" if end == len(samples) else "")
            # 快速回放可以略過中間的繪圖，但資料品質仍按順序納入每一筆。
            for index in range(consumed, end):
                quality.add(samples[index])
            consumed = end
        if end:
            limit = samples[end - 1].pc_time - HISTORY_SECONDS
            start = bisect_left(samples, limit, hi=end, key=lambda s: s.pc_time)
            visible = samples[start:end]
        else:
            visible = []
        mean_ms = quality.mean_ms
        view.update(visible, subtitle, rate=1000 / mean_ms if mean_ms else 0.0, dropped=quality.dropped)
        view.render()
        draw_ms = (time.monotonic() - frame_started) * 1000
        timer.interval = max(1, round(UPDATE_MS - draw_ms))

    timer = canvas.new_timer(interval=UPDATE_MS)
    timer.add_callback(redraw)
    canvas.mpl_connect("close_event", lambda _event: timer.stop())
    timer.start()
    try:
        plt.show()
        if errors:
            raise errors[0]
    except Exception as exc:
        if not tk_interrupt_error(exc, interrupt):
            raise
    finally:
        timer.stop()
        try:
            plt.close(figure)
        except Exception as exc:
            if not tk_interrupt_error(exc, interrupt):
                raise
        if not interrupted(interrupt):
            print(f"畫面更新率 {view.frame_rate:.2f} Hz（{view.frame_count} 幀）")
    if interrupted(interrupt):
        raise KeyboardInterrupt


def live_autotest(session, args):
    from concurrent.futures import ThreadPoolExecutor

    # GUI 在主執行緒只讀取最新進度與樣本。測試執行緒獨佔 Session，
    # 以裝置時戳與單調時鐘判定穩定，不依賴重繪或視窗是否有回應。
    with ThreadPoolExecutor(max_workers=1) as worker:
        measurement = worker.submit(autotest, session, args)
        try:
            display(session.samples, live=True, hardware=session.label == "實測",
                    tick=lambda: not measurement.done(), progress=lambda: session.progress,
                    quality=session.quality, interrupt=session.interrupt)
        finally:
            if not measurement.done():
                session.cancelled.set()
        return measurement.result()



def flight(session, scenario):
    from concurrent.futures import ThreadPoolExecutor
    from uav_flight_v8 import KEY_HELP, run_motion

    keys = queue.Queue()
    with ThreadPoolExecutor(max_workers=1) as worker:
        measurement = worker.submit(run_motion, session, scenario, keys)
        try:
            display(session.samples, live=True, hardware=session.label == "實測",
                    tick=lambda: not measurement.done(), progress=lambda: session.progress,
                    quality=session.quality, flight_keys=keys,
                    key_help="Space／Esc 結束並回 HOME" if scenario else KEY_HELP,
                    interrupt=session.interrupt)
        finally:
            if not measurement.done():
                # 關閉視窗走正常清理路徑，停止 TRACK 並送 HOME。
                keys.put(("escape", True))
        return measurement.result()



def monitor_command(session, text):
    text = " ".join(text.upper().split())
    if not text:
        return None
    if text.split(maxsplit=1)[0] == "TRACK":
        session.send_unacknowledged(text)
        return None
    try:
        return session.send_command(text)
    except TimeoutError as exc:
        return f"警告：{exc}"

def monitor(session):
    commands = queue.Queue()
    results = queue.Queue()

    def read_commands():
        while True:
            try:
                text = input()
            except (EOFError, OSError):
                break
            if text.strip():
                commands.put(text)

    # 工作執行緒持有 Session 的讀取權；主執行緒只重畫，等待 ACK 時 GUI 仍可回應。
    halt = threading.Event()

    def dispatch():
        try:
            while not halt.is_set():
                try:
                    text = commands.get_nowait()
                except queue.Empty:
                    response = session.receive(0.05)
                    if isinstance(response, str) and response.startswith(("ERR", "WARN")):
                        results.put(response)
                else:
                    response = monitor_command(session, text)
                    if response is not None:
                        results.put(response)
        except KeyboardInterrupt:
            return
        except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
            results.put(exc)

    def gui_service():
        try:
            response = results.get_nowait()
        except queue.Empty:
            return
        if isinstance(response, Exception):
            raise response
        print(response)

    print("可在終端機輸入指令。關閉圖表或按 Ctrl+C 結束。")
    threading.Thread(target=read_commands, daemon=True).start()
    worker = threading.Thread(target=dispatch, daemon=True)
    worker.start()
    try:
        display(session.samples, live=True, tick=gui_service, hardware=session.label == "實測",
                quality=session.quality, interrupt=session.interrupt)
    finally:
        halt.set()
        worker.join()
    return True


def replay(path, output_root, speed=1.0, *, interrupt=None):
    quality = Quality()
    samples = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(RAW_FIELDS):
            raise ValueError("raw.csv 標題與 V8 欄位不符")
        for row in reader:
            if interrupted(interrupt):
                print(quality.summary())
                raise KeyboardInterrupt
            quality.total_lines += 1
            try:
                stamp = float(row["pc_time"])
                if None in row or not math.isfinite(stamp) or (samples and stamp < samples[-1].pc_time):
                    raise ValueError("invalid timestamp or row")
                sample = parse_line("$D," + ",".join(row[key] for key in FIELDS), stamp)
            except (TypeError, ValueError):
                quality.bad_lines += 1
                continue
            samples.append(sample)
            quality.add(sample)
    print(quality.summary())
    if not samples:
        raise ValueError("CSV 沒有可回放的有效資料")
    output = run_directory(output_root, "replay")
    with (output / "raw.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(RAW_FIELDS)
        writer.writerows((s.pc_time, *(getattr(s, field) for field in FIELDS)) for s in samples)
    with (output / "events.csv").open("x", encoding="utf-8", newline="") as stream:
        csv.writer(stream).writerow(("pc_time", "event", "text"))
    display(samples, replay=True, speed=speed, interrupt=interrupt)
    return True


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="V8 雲台實測監看及自動驗證")
    sub = parser.add_subparsers(dest="mode", required=True)
    for name in ("monitor", "autotest", "yawtest", "replay", "flight"):
        command = sub.add_parser(name)
        command.add_argument("--baud", type=int, default=BAUD)
        command.add_argument("--out", type=Path, default=Path("logs"))
        if name == "replay":
            command.add_argument("csv", type=Path)
            command.add_argument("--speed", type=float, default=1.0)
        else:
            command.add_argument("--port", required=True)
        if name == "flight":
            controls = command.add_mutually_exclusive_group(required=True)
            controls.add_argument("--scenario", type=Path)
            controls.add_argument("--interactive", action="store_true")
        if name in ("autotest", "yawtest"):
            command.add_argument("--max-drop-rate", type=float, default=0.1, help="百分比，預設 0.1")
        if name == "autotest":
            command.add_argument("--targets", type=float, nargs="+", default=[-20, -10, 0, 10, 20])
            command.add_argument("--repeats", type=int, default=3)
            command.add_argument("--compare", action="store_true")
            command.add_argument("--live", action="store_true", help="測試時顯示即時 Pitch 曲線")
            command.add_argument("--no-pet-pose", action="store_true", help="測試結束後略過寵物展示")
            command.add_argument("--max-mean-error", type=float, default=3.0)
            command.add_argument("--max-std", type=float, default=1.0)
    args = parser.parse_args(argv)
    if args.mode == "replay" and not (math.isfinite(args.speed) and args.speed > 0):
        parser.error("--speed 必須為有限正數")
    if args.baud <= 0:
        parser.error("--baud 必須為正整數")
    if args.mode in ("autotest", "yawtest") and not 0 <= args.max_drop_rate <= 100:
        parser.error("--max-drop-rate 必須在 0～100%")
    if args.mode == "autotest":
        if args.repeats < 1 or not all(-40 <= x <= 30 for x in args.targets):
            parser.error("重複次數至少 1，Pitch 目標必須在 −40～+30°")
        if len(set(args.targets)) != len(args.targets):
            parser.error("--targets 不可包含重複角度")
        if not all(math.isfinite(x) and x >= 0 for x in (args.max_mean_error, args.max_std)):
            parser.error("誤差與標準差門檻必須為有限非負值")
    return args


def show_pet_result(args, device_factory, passed):
    # 使用獨立序列連線，展示的動作與回應不會寫入已完成的量測檔。
    mood = "HAPPY" if passed else "SAD"
    try:
        device = device_factory(args.port, args.baud)
        try:
            for command, expected in (("RAW P -45", "OK RAW P "), (f"PET {mood}", f"OK PET {mood}")):
                device.write(command)
                deadline = device.now() + 2.0
                response = ""
                while (remaining := deadline - device.now()) > 0:
                    item = device.read(remaining)
                    if item is None:
                        break
                    line = item[1].strip()
                    if line.startswith(expected) or line.startswith("ERR"):
                        response = line
                        break
                if response == "ERR UNKNOWN":
                    print(f"提示：韌體不支援寵物展示指令 {command}。")
                elif response.startswith("ERR"):
                    print(f"提示：寵物展示 {command} 未執行（{response}）。")
                elif not response:
                    print(f"提示：寵物展示 {command} 未回覆。")
        finally:
            device.close()
    except (OSError, ValueError, TimeoutError) as exc:
        print(f"提示：無法完成寵物展示（{exc}）。")


def run(args, device_factory=SerialDevice, *, label="實測", interrupt=None):
    if args.mode == "replay":
        return replay(args.csv, args.out, args.speed, interrupt=interrupt)
    scenario = None
    if args.mode == "flight" and args.scenario is not None:
        from uav_flight_v8 import load_scenario

        scenario = load_scenario(args.scenario)
    output = run_directory(args.out, args.mode)
    if label == "實測":
        print("連線中，正在確認 ESP32 的零點校正狀態，請勿觸碰雲台")
    device = device_factory(args.port, args.baud)
    try:
        session = Session(device, output, label, interrupt=interrupt)
    except BaseException:
        device.close()
        raise
    try:
        status = session.wait_ready(recalibrate=args.mode in ("autotest", "flight"),
                                    home_first=args.mode == "autotest")
        if args.mode == "monitor":
            print("如雲台曾被移動，請在 HOME 後輸入 ZERO")
        if args.mode == "yawtest":
            # 上一輪可能停在 RAW P -45 展示姿勢，MPU6050 隨 Pitch 抬頭。
            # 先回 HOME，避免陀螺儀 Z 軸與 Yaw 轉軸不對齊，造成量測偏小或方向誤判。
            session.require("HOME")
            for _ in session.until(session.now() + 2):
                pass
        session.require("STREAM ON")
        if args.mode == "monitor":
            return monitor(session)
        if args.mode == "autotest":
            measurement = live_autotest(session, args) if args.live else autotest(session, args)
        elif args.mode == "flight":
            measurement = flight(session, scenario)
        else:
            measurement = yawtest(session)
    finally:
        try:
            session.close()
        except (OSError, ValueError):
            if not interrupted(interrupt):
                raise
        finally:
            print(session.quality.summary())

    if interrupted(interrupt):
        raise KeyboardInterrupt

    # CSV 和序列埠都已關閉，報告與終端機讀取同一份最終統計。
    if args.mode == "autotest":
        passed = report_autotest(session, args, status, measurement)
        if not args.no_pet_pose and not interrupted(interrupt):
            show_pet_result(args, device_factory, passed)
        return passed
    if args.mode == "flight":
        from uav_flight_v8 import report_flight

        return report_flight(session, scenario, measurement, status)
    return report_yawtest(session, args, status, measurement)


def interrupted(event):
    return event is not None and event.is_set()


def tk_interrupt_error(exc, event):
    return interrupted(event) and type(exc).__module__ == "_tkinter" and type(exc).__name__ == "TclError"


def main(argv=None):
    interrupt = threading.Event()
    old_handler = signal.signal(signal.SIGINT, lambda *_: interrupt.set())
    try:
        # 不讓 SIGINT 直接打斷 Tk 繪圖；工作迴圈和 GUI 定時器在安全點結束。
        success = run(parse_args(argv), interrupt=interrupt)
        if interrupted(interrupt):
            raise KeyboardInterrupt
        return 0 if success else 1
    except KeyboardInterrupt:
        print("已中止")
        return 130
    except (OSError, ValueError, TimeoutError, RuntimeError) as exc:
        print(f"V8 失敗：{exc}")
        return 2
    finally:
        signal.signal(signal.SIGINT, old_handler)


if __name__ == "__main__":
    raise SystemExit(main())
