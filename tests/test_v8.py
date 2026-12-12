"""V8 的離線合約與完整模擬流程。"""
import csv
import math
import threading
import time
from pathlib import Path

import matplotlib
import pytest

import uav_hw_v8 as v8

matplotlib.use("Agg")


class FakeDevice:
    """以虛擬時鐘模擬 UART，讓測試不必在真實時間等待伺服。"""

    def __init__(self, port="FAKE", baud=v8.BAUD, *, zero_message=True, calibrated=True):
        self.clock = 0.0
        self.pending = [(0.15, "OK ZERO")] if zero_message else []
        self.next_sample = 0.01
        self.seq = 0
        self.cmd_p = self.cmd_y = self.actual_p = self.actual_y = 0.0
        self.stream = self.closed = False
        self.commands = []
        self.calibrated = calibrated
        self.zero_at = None
        self.last_track = None
        self.backlash = 8.0

    def now(self):
        return self.clock

    def write(self, text):
        self.commands.append(text)
        words = text.split()
        if words[0] == "TRACK":
            if len(words) != 3:
                self.pending.append((self.clock, "ERR UNKNOWN"))
                return
            try:
                pitch, yaw = map(float, words[1:])
            except ValueError:
                pitch = yaw = math.nan
            if not (-40 <= pitch <= 30 and -40 <= yaw <= 40):
                self.pending.append((self.clock, "ERR RANGE"))
                return
            self.cmd_p, self.cmd_y = pitch, yaw
            self.last_track = self.clock
            return  # TRACK 成功不產生 ACK
        if words[0] in ("HOME", "RAW", "ANGLE"):
            self.last_track = None
        response = "OK " + text
        if text == "STATUS":
            if self.zero_at is not None and self.clock >= self.zero_at:
                self.calibrated = True
            zero = "YES" if self.calibrated else "BUSY" if self.zero_at is not None else "NO"
            calibration = "pitch0=-2.50 gyroBias=1.25,2.50,-3.00" if self.zero_at else "pitch0=0.00 gyroBias=0,0,0"
            response = (f"OK STATUS P=0 Y=0 IMU=OK WHO_AM_I=0x70 ZERO={zero} {calibration} "
                        f"BACKLASH={self.backlash:.3f}")
        elif words[0] == "BACKLASH":
            try:
                [setting] = words[1:]
                value = float(setting)
                if not 0 <= value <= 15:
                    raise ValueError
            except ValueError:
                response = "ERR RANGE"
            else:
                self.backlash = value
                response = f"OK BACKLASH {value:.3f}"
        elif text == "ZERO":
            response = "OK ZERO START"
            self.zero_at = self.clock + 3.0
            self.pending.append((self.zero_at, "OK ZERO"))
        elif text == "STREAM ON":
            self.stream = True
            self.next_sample = self.clock + 0.01
        elif text == "STREAM OFF":
            self.stream = False
        elif text == "HOME":
            self.cmd_p = self.cmd_y = 0.0
        elif words[:2] == ["ANGLE", "P"]:
            self.cmd_p = float(words[2])
        elif words[:2] == ["ANGLE", "Y"]:
            self.cmd_y = float(words[2])
        elif words[:2] == ["RAW", "P"]:
            self.cmd_p = (90 - float(words[2])) * 0.52
        else:
            response = "ERR UNKNOWN"
        self.pending.append((self.clock + 0.015, response))
        self.pending.sort()

    def read(self, timeout):
        deadline = self.clock + timeout
        reply = self.pending[0] if self.pending else None
        warn_at = self.last_track + 0.501 if self.last_track is not None else math.inf
        if warn_at <= min(deadline, reply[0] if reply else math.inf,
                          self.next_sample if self.stream else math.inf):
            self.clock = warn_at
            self.last_track = None
            return self.clock, "WARN TRACK TIMEOUT"
        if reply and reply[0] <= deadline and (not self.stream or reply[0] <= self.next_sample):
            self.clock = reply[0]
            return self.pending.pop(0)
        if self.stream and self.next_sample <= deadline:
            self.clock = self.next_sample
            self.next_sample += 0.01
            gain = 1 - math.exp(-0.01 / 0.08)
            self.actual_p += (self.cmd_p - self.actual_p) * gain
            delta_y = (self.cmd_y - self.actual_y) * gain
            self.actual_y += delta_y
            gz = delta_y * 100 * v8.GYRO_COUNTS_PER_DPS
            line = (f"$D,{self.seq},{round(self.clock * 1000)},{self.cmd_p},{self.cmd_y},"
                    f"0,0,-16384,0,0,{gz:.3f},0,{self.actual_p:.3f}")
            self.seq += 1
            return self.clock, line
        self.clock = deadline
        return None

    def close(self):
        self.closed = True


def sample(sequence, millis):
    return v8.parse_line(f"$D,{sequence},{millis},10,0,1,2,3,4,5,6,0,9.5", 1.25)


def test_parse_data_and_responses():
    row = sample(42, 150)
    assert (row.seq, row.time_ms, row.pitch, row.pc_time) == (42, 150, 9.5, 1.25)
    assert v8.parse_line("OK ZERO\r\n") == "OK ZERO"
    assert v8.parse_line("ERR RANGE") == "ERR RANGE"
    assert v8.parse_line("boot diagnostics") is None


@pytest.mark.parametrize("line", [
    "$D,1,2", "$D,1,2,3,4,5,6,7,8,9,10,11,12,13",
    "$D,1,2,x,4,5,6,7,8,9,10,11,12", "$D,1,2,nan,4,5,6,7,8,9,10,11,12",
    "$D,-1,2,3,4,5,6,7,8,9,10,11,12",
])
def test_parse_rejects_bad_data(line):
    with pytest.raises(ValueError):
        v8.parse_line(line)


@pytest.mark.parametrize(("sequences", "dropped"), [
    ([0, 1, 2], 0), ([3, 7, 8], 3), ([2, 5, 10], 6), ([0xFFFFFFFF, 0, 1], 0),
])
def test_drop_rate(sequences, dropped):
    quality = v8.Quality()
    for index, seq in enumerate(sequences):
        quality.add(sample(seq, (0xFFFFFFF8 + 10 * index) & v8.COUNTER_MASK))
    assert quality.dropped == dropped
    assert quality.drop_rate == pytest.approx(dropped / (len(sequences) + dropped))
    assert quality.mean_ms == quality.max_ms == 10


@pytest.mark.parametrize(("spread", "settles"), [(0.49, True), (0.5, False), (1.0, False)])
def test_stability_strict_boundaries(spread, settles):
    stability = v8.Stability()
    hits = [i / 100 for i in range(301) if stability.add(i / 100, spread * (i % 2))]
    assert bool(hits) == settles
    if settles:
        assert hits[0] == pytest.approx(1.5)


def test_stability_requires_fresh_data_after_gap():
    stability = v8.Stability()
    for i in range(140):
        assert not stability.add(i / 100, 0)
    assert not stability.add(2.0, 0)


def test_statistics_and_pass_thresholds():
    rows = [dict(mode="calibrated", target=10, measured=p, error=p - 10, settle_time_s=2)
            for p in (12, 14)]
    [stats] = v8.angle_statistics(rows)
    assert (stats["mean_error"], stats["max_error"], stats["mean_settle"]) == (3, 4, 2)
    assert stats["std"] == pytest.approx(math.sqrt(2))
    assert v8.angle_statistics(rows[:1])[0]["std"] is None
    quality = v8.Quality()
    quality.received, quality.dropped = 999, 1
    assert not v8.failures_for([stats], quality, 3, math.sqrt(2), 0.001)
    quality.dropped = 2
    assert len(v8.failures_for([stats], quality, 2.9, 0.9, 0.001)) == 3
    rows[1]["measured"] = None
    assert "未穩定" in v8.failures_for(v8.angle_statistics(rows), v8.Quality(), 3, 1, 0.001)[0]


def test_status_fallback_and_bad_line(tmp_path):
    device = FakeDevice(zero_message=False)
    device.pending.append((0.002, "$D,wrong"))
    session = v8.Session(device, tmp_path, "模擬")
    try:
        session.wait_ready()
        assert session.quality.bad_lines == 1
        assert device.commands == ["STATUS"]
        assert session.send_command("UNKNOWN") == "ERR UNKNOWN"
    finally:
        session.close()
    assert device.commands[-2:] == ["STREAM OFF", "HOME"] and device.closed


def run_fake_autotest(output, *, compare=False):
    device = FakeDevice()
    argv = ["autotest", "--port", "FAKE", "--no-pet-pose", "--out", str(output)]
    if compare:
        argv.append("--compare")
    ok = v8.run(v8.parse_args(argv), lambda port, baud: device, label="模擬")
    return ok, device


def test_fake_autotest(tmp_path):
    ok, device = run_fake_autotest(tmp_path, compare=True)
    assert ok and device.closed
    assert device.commands.count("ANGLE P 30") == 16 and device.commands.count("RAW P 60") == 15
    assert device.commands[-2:] == ["STREAM OFF", "HOME"]
    [out] = tmp_path.iterdir()
    assert {path.name for path in out.iterdir()} == {"raw.csv", "events.csv", "results.csv", "report.md", "plot.png"}
    with (out / "results.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 30 and all(row["settled"] == "True" for row in rows)
    report = (out / "report.md").read_text(encoding="utf-8")
    assert "模擬" in report and "**PASS**" in report and "校正前後比較" in report


@pytest.mark.parametrize(("pitch_bias", "expected", "mood", "supported"), [
    (0, True, "HAPPY", True),
    (4, False, "SAD", True),
    (0, True, "HAPPY", False),
])
def test_pet_pose_is_sent_after_autotest_reports(tmp_path, capsys, pitch_bias, expected, mood, supported):
    class MeasurementDevice(FakeDevice):
        def read(self, timeout):
            item = super().read(timeout)
            if item is not None and item[1].startswith("$D,"):
                stamp, line = item
                fields, pitch = line.rsplit(",", 1)
                return stamp, f"{fields},{float(pitch) + pitch_bias:.3f}"
            return item

    measurement = MeasurementDevice(zero_message=False)
    measurement.cmd_p = measurement.actual_p = (90 + 45) * 0.52
    snapshots = {}

    class PoseDevice(FakeDevice):
        def write(self, text):
            if text.startswith("PET ") and supported:
                self.commands.append(text)
                self.pending.append((self.clock, f"OK {text}"))
            else:
                super().write(text)

    pose = PoseDevice(zero_message=False)

    def factory(_port, _baud):
        if not measurement.closed:
            return measurement
        [out] = tmp_path.iterdir()
        for name in ("raw.csv", "results.csv", "report.md"):
            snapshots[out / name] = (out / name).read_bytes()
        return pose

    args = v8.parse_args(["autotest", "--port", "FAKE", "--targets", "10", "--repeats", "1",
                         "--out", str(tmp_path)])
    assert v8.run(args, factory, label="模擬") is expected
    assert measurement.commands[:3] == ["STATUS", "HOME", "ANGLE P 30"]
    assert measurement.commands[-2:] == ["STREAM OFF", "HOME"]
    assert pose.commands == ["RAW P -45", f"PET {mood}"] and pose.closed
    assert all(path.read_bytes() == content for path, content in snapshots.items())
    assert ("韌體不支援寵物展示指令" in capsys.readouterr().out) is not supported


def test_fake_yawtest(tmp_path):
    class PosedDevice(FakeDevice):
        def __init__(self):
            super().__init__(zero_message=False, calibrated=True)
            self.cmd_p = self.actual_p = (90 + 45) * 0.52
            self.sent_at = []

        def write(self, text):
            self.sent_at.append(self.now())
            super().write(text)

    device = PosedDevice()
    args = v8.parse_args(["yawtest", "--port", "FAKE", "--out", str(tmp_path)])
    assert v8.run(args, lambda port, baud: device, label="模擬")
    assert device.commands[:4] == ["STATUS", "HOME", "STREAM ON", "ANGLE Y 20"]
    assert device.sent_at[2] >= device.sent_at[1] + 2
    assert "ZERO" not in device.commands
    [out] = tmp_path.iterdir()
    with (out / "raw.csv").open(encoding="utf-8", newline="") as stream:
        samples = list(csv.DictReader(stream))
    assert samples and all(float(sample["cmdP"]) == 0 for sample in samples)
    with (out / "results.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 4 and all(row["direction_ok"] == "True" for row in rows)
    assert device.closed


def test_replay_bad_row(tmp_path, monkeypatch):
    path = tmp_path / "input.csv"
    path.write_text(",".join(v8.RAW_FIELDS) + "\n0,1,10,0,0,0,0,0,0,0,0,0,0\nbroken\n", encoding="utf-8")
    frames = []
    monkeypatch.setattr(v8, "display", lambda samples, **kwargs: frames.extend(samples))
    assert v8.replay(path, tmp_path / "out")
    assert len(frames) == 1 and frames[0].seq == 1


def test_wait_ready_homes_and_waits_for_zero_completion(tmp_path):
    class MovingDevice(FakeDevice):
        def write(self, text):
            if text == "ZERO" and self.clock < 0.1:
                self.commands.append(text)
                self.pending.append((self.clock + 0.015, "ERR ZERO not at HOME"))
            else:
                super().write(text)

    device = MovingDevice(zero_message=False, calibrated=False)
    session = v8.Session(device, tmp_path, "模擬")
    try:
        status = session.wait_ready()
        assert "ZERO=YES" in status
        assert device.commands[:3] == ["STATUS", "HOME", "ZERO"]
        assert device.commands.count("HOME") == 1 and device.commands.count("ZERO") == 2
        assert session.zero_completions == 1 and device.now() >= device.zero_at
    finally:
        session.close()


def test_wait_ready_timeout_when_device_never_calibrates(tmp_path):
    class BusyDevice(FakeDevice):
        def write(self, text):
            super().write(text)
            if text == "STATUS":
                when, response = self.pending[-1]
                self.pending[-1] = when, response.replace("ZERO=YES", "ZERO=BUSY")

    device = BusyDevice(zero_message=False)
    session = v8.Session(device, tmp_path, "模擬")
    try:
        with pytest.raises(TimeoutError, match="ZERO=BUSY"):
            session.wait_ready()
        assert set(device.commands) == {"STATUS"}
    finally:
        session.close()


def test_serial_sets_control_lines_before_open_and_close(monkeypatch):
    import serial

    records = []

    class Port:
        def __init__(self, **kwargs):
            assert kwargs["port"] is None and kwargs["baudrate"] == v8.BAUD
            self.dtr = self.rts = None

        def __setattr__(self, name, value):
            if name in {"dtr", "rts"}:
                records.append((name, value))
            super().__setattr__(name, value)

        def open(self):
            records.append(("open", self.port))

        def readline(self, limit):
            time.sleep(0.001)
            return b""

        def close(self):
            records.append(("close", self.port))

    monkeypatch.setattr(serial, "Serial", Port)
    port = v8.SerialDevice("COM5", v8.BAUD)
    port.close()
    assert records[-6:] == [
        ("dtr", False), ("rts", False), ("open", "COM5"),
        ("dtr", False), ("rts", False), ("close", "COM5"),
    ]


def test_reports_and_console_include_data_queued_at_close(tmp_path, capsys):
    class LateDevice(FakeDevice):
        def close(self):
            millis = round(self.clock * 1000)
            self.pending.extend([
                (self.clock, "$D,bad"),
                (self.clock, f"$D,{self.seq},{millis},0,0,0,0,0,0,0,0,0,0"),
            ])
            super().close()

    device = LateDevice(zero_message=False)
    args = v8.parse_args(["autotest", "--port", "FAKE", "--targets", "10",
                         "--repeats", "2", "--out", str(tmp_path)])
    assert v8.run(args, lambda port, baud: device, label="模擬")
    [out] = tmp_path.iterdir()
    with (out / "raw.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    report = (out / "report.md").read_text(encoding="utf-8")
    summary = next(line.removeprefix("- 資料品質：") for line in report.splitlines()
                   if line.startswith("- 資料品質："))
    assert f"有效資料 {len(rows)}" in summary
    assert summary in capsys.readouterr().out
    assert "bad_lines 1" in summary and int(rows[-1]["seq"]) == device.seq
    assert "樣本標準差 (°)" in report


def test_live_compare_does_not_use_gui_to_collect(tmp_path, monkeypatch):
    device = FakeDevice(zero_message=False)
    args = v8.parse_args(["autotest", "--compare", "--live", "--port", "FAKE",
                         "--targets", "10", "--repeats", "2", "--out", str(tmp_path)])
    reached = threading.Event()
    release = threading.Event()
    progress_seen = []
    original_collect = v8.collect_pitch

    def collect(session, target, repeat, mode):
        progress_seen.append(session.progress)
        if not reached.is_set():
            reached.set()
            assert release.wait(2)
        assert threading.current_thread() is not threading.main_thread()
        return original_collect(session, target, repeat, mode)

    def show(samples, *, tick, progress, **kwargs):
        assert threading.current_thread() is threading.main_thread()
        assert reached.wait(2)
        assert progress() == "autotest：uncalibrated 第 1/2 次 目標 10°"
        release.set()
        deadline = time.monotonic() + 3
        while tick() and time.monotonic() < deadline:
            time.sleep(0.002)
        assert tick() is False

    monkeypatch.setattr(v8, "collect_pitch", collect)
    monkeypatch.setattr(v8, "display", show)
    assert v8.run(args, lambda port, baud: device, label="模擬")
    assert progress_seen == [f"autotest：{mode} 第 {repeat}/2 次 目標 10°"
                             for mode in ("uncalibrated", "calibrated") for repeat in (1, 2)]
    assert device.closed


def test_closing_live_window_still_cleans_up(tmp_path, monkeypatch):
    device = FakeDevice(zero_message=False)
    args = v8.parse_args(["autotest", "--live", "--port", "FAKE", "--out", str(tmp_path)])
    reached = threading.Event()

    def collect(session, *args):
        reached.set()
        assert session.cancelled.wait(2)
        session.receive(0)

    def close_window(*args, **kwargs):
        assert reached.wait(2)

    monkeypatch.setattr(v8, "collect_pitch", collect)
    monkeypatch.setattr(v8, "display", close_window)
    with pytest.raises(KeyboardInterrupt):
        v8.run(args, lambda port, baud: device, label="模擬")
    assert device.closed and device.commands[-2:] == ["STREAM OFF", "HOME"]


@pytest.mark.parametrize("compare", [False, True])
def test_pitch_run_uses_fresh_calibration_before_stream(tmp_path, compare):
    class TimedDevice(FakeDevice):
        def __init__(self):
            super().__init__(zero_message=False)
            self.sent_at = []

        def write(self, text):
            self.sent_at.append((text, self.now()))
            super().write(text)

    device = TimedDevice()
    argv = ["autotest", "--port", "FAKE", "--targets", "10", "--repeats", "1", "--out", str(tmp_path)]
    if compare:
        argv.append("--compare")
    assert v8.run(v8.parse_args(argv), lambda _port, _baud: device, label="模擬")

    assert device.commands[:7] == ["STATUS", "HOME", "ANGLE P 30", "HOME", "ZERO", "STATUS", "STREAM ON"]
    assert device.commands.count("ZERO") == 1
    assert device.sent_at[2][1] >= device.sent_at[1][1] + 2
    assert device.sent_at[3][1] >= device.sent_at[2][1] + 1.5
    assert device.sent_at[4][1] >= device.sent_at[3][1] + 2
    assert device.sent_at[6][1] >= device.zero_at
    [report] = tmp_path.glob("*/report.md")
    body = report.read_text(encoding="utf-8")
    assert "本次零點校正：pitch0 = -2.50°，陀螺儀偏移 = 1.25,2.50,-3.00 counts" in body


def test_monitor_prints_zero_reminder_without_forcing_calibration(tmp_path, monkeypatch, capsys):
    device = FakeDevice(zero_message=False)
    monkeypatch.setattr(v8, "monitor", lambda _session: True)
    args = v8.parse_args(["monitor", "--port", "FAKE", "--out", str(tmp_path)])
    assert v8.run(args, lambda _port, _baud: device, label="模擬")
    assert "如雲台曾被移動，請在 HOME 後輸入 ZERO" in capsys.readouterr().out
    assert device.commands == ["STATUS", "STREAM ON", "STREAM OFF", "HOME"]
