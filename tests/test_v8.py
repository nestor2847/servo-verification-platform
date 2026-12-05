"""V8 的離線合約與完整模擬流程。"""
import csv
import math
from pathlib import Path

import matplotlib
import pytest

import uav_hw_v8 as v8

matplotlib.use("Agg")


class FakeDevice:
    """以虛擬時鐘模擬 UART，讓測試不必在真實時間等待伺服。"""

    def __init__(self, port="FAKE", baud=v8.BAUD, *, zero_message=True):
        self.clock = 0.0
        self.pending = [(0.15, "OK ZERO")] if zero_message else []
        self.next_sample = 0.01
        self.seq = 0
        self.cmd_p = self.cmd_y = self.actual_p = self.actual_y = 0.0
        self.stream = self.closed = False
        self.commands = []

    def now(self):
        return self.clock

    def write(self, text):
        self.commands.append(text)
        words = text.split()
        response = "OK " + text
        if text == "STATUS":
            response = "OK STATUS P=0 Y=0 IMU=OK WHO_AM_I=0x70 ZERO=YES pitch0=0.00 gyroBias=0,0,0"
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

    def read(self, timeout):
        deadline = self.clock + timeout
        reply = self.pending[0] if self.pending else None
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
    assert (stats["mean_error"], stats["std"], stats["max_error"], stats["mean_settle"]) == (3, 1, 4, 2)
    quality = v8.Quality()
    quality.received, quality.dropped = 999, 1
    assert not v8.failures_for([stats], quality, 3, 1, 0.001)
    quality.dropped = 2
    assert len(v8.failures_for([stats], quality, 2.9, 0.9, 0.001)) == 3
    rows[1]["measured"] = None
    assert "未穩定" in v8.failures_for(v8.angle_statistics(rows), v8.Quality(), 3, 1, 0.001)[0]


def test_status_fallback_and_bad_line(tmp_path):
    device = FakeDevice(zero_message=False)
    device.pending.append((0.02, "$D,wrong"))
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
    argv = ["autotest", "--port", "FAKE", "--out", str(output)]
    if compare:
        argv.append("--compare")
    ok = v8.run(v8.parse_args(argv), lambda port, baud: device, label="模擬")
    return ok, device


def test_fake_autotest(tmp_path):
    ok, device = run_fake_autotest(tmp_path, compare=True)
    assert ok and device.closed
    assert device.commands.count("ANGLE P 30") == device.commands.count("RAW P 60") == 15
    assert device.commands[-2:] == ["STREAM OFF", "HOME"]
    [out] = tmp_path.iterdir()
    assert {path.name for path in out.iterdir()} == {"raw.csv", "events.csv", "results.csv", "report.md", "plot.png"}
    with (out / "results.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 30 and all(row["settled"] == "True" for row in rows)
    report = (out / "report.md").read_text(encoding="utf-8")
    assert "模擬" in report and "**PASS**" in report and "校正前後比較" in report


def test_fake_yawtest(tmp_path):
    device = FakeDevice()
    args = v8.parse_args(["yawtest", "--port", "FAKE", "--out", str(tmp_path)])
    assert v8.run(args, lambda port, baud: device, label="模擬")
    [out] = tmp_path.iterdir()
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
