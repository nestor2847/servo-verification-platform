"""TRACK 飛行模式的離線測試與 FakeDevice 劇本驗證。"""
import csv
import json
from pathlib import Path
import queue

import matplotlib
import numpy as np
import pytest

from test_v8 import FakeDevice
import uav_hw_v8 as v8
from uav_flight_v8 import (KeyboardFlight, TrackSchedule, estimate_delay, error_stats,
                           ease, load_scenario, run_motion)

matplotlib.use("Agg")

BASIC = Path(__file__).resolve().parents[1] / "scenarios" / "basic_flight.json"


def test_basic_scenario_and_cosine():
    scenario = load_scenario(BASIC)
    assert scenario.duration == 24
    assert scenario.at(3)[2] == "開始前進"
    assert scenario.at(4.5)[:2] == (-15, 0)
    assert scenario.at(9.5)[:2] == (-10, 30)
    assert scenario.at(24)[:2] == (0, 0)
    assert ease(0, 20, 0.25) == pytest.approx(2.928932)
    assert ease(0, 20, 1.5) == 20
    assert scenario.at(3.375)[0] == pytest.approx(ease(0, -15, 0.25))


@pytest.mark.parametrize(("field", "value"), [("t", 0), ("t", -1), ("pitch", -41),
                                              ("yaw", 41), ("pitch", True), ("yaw", float("nan")),
                                              ("label", "")])
def test_reject_bad_scenario(tmp_path, field, value):
    path = tmp_path / "scenario.json"
    frame = dict(t=0, pitch=0, yaw=0, label="開始")
    path.write_text(json.dumps(dict(name="Test", keyframes=[frame, {**frame, "t": 1, field: value}])),
                    encoding="utf-8")
    with pytest.raises(ValueError):
        load_scenario(path)


def test_invalid_scenario_does_not_open_port(tmp_path):
    path = tmp_path / "invalid.json"
    path.write_text("{}", encoding="utf-8")
    args = v8.parse_args(["flight", "--port", "FAKE", "--scenario", str(path), "--out", str(tmp_path)])
    with pytest.raises(ValueError, match="名稱"):
        v8.run(args, lambda *_: pytest.fail("serial must remain closed"))


def test_track_schedule_has_no_bursts_after_delay():
    controller = TrackSchedule(10)
    assert controller.due(10)
    assert controller.deadline == pytest.approx(10.04)
    assert not controller.due(10.039)
    assert controller.due(10.04)
    assert controller.due(10.151)
    assert controller.deadline == pytest.approx(10.16)
    assert not controller.due(10.151)


def test_keyboard_actions_and_emergency_stop():
    keys = KeyboardFlight()
    keys.key("w", True, 0)
    assert keys.at(0.5)[0] == pytest.approx(-7.5)
    keys.key("w", True, 0.6)
    assert keys.at(1)[0] == -15
    keys.key("w", False, 1.1)
    assert keys.at(2.1)[0] == 0
    keys.key("s", True, 2.2)
    assert keys.at(3.3)[0] == 12
    assert keys.at(4.8)[0] == 0
    for i in range(3):
        keys.key("d", True, 5 + i)
        keys.key("d", False, 5.1 + i)
    assert keys.at(8)[1] == 40
    keys.key("a", True, 8)
    assert keys.at(9)[1] == 25
    keys.key("h", True, 9)
    assert keys.at(10)[:2] == (0, 25)
    keys.key("r", True, 10)
    assert keys.at(11)[:2] == (0, 0)
    assert keys.key(" ", True, 11) == "home"
    assert not keys.active
    assert keys.key("escape", True, 12) == "exit"


def test_estimates_known_lag_and_metrics():
    t = np.arange(0, 10, 0.01)
    def signal(x):
        return 3 * np.sin(2 * x) + np.sin(4.5 * x)
    assert estimate_delay(t, signal(t), signal(t - 0.18) + 3) == 180
    assert estimate_delay(t, np.zeros(t.size), signal(t)) is None
    assert error_stats([-2, 0, 1]) == pytest.approx((np.sqrt(5/3), 2, -1/3))


def test_track_preserves_subdegree_commands(tmp_path):
    fake = FakeDevice(zero_message=False)
    session = v8.Session(fake, tmp_path, "模擬")
    try:
        session.send_track(0.030, -0.030)
        assert fake.commands == ["TRACK 0.030 -0.030"]
        assert (fake.cmd_p, fake.cmd_y) == (0.03, -0.03)
        assert fake.read(0) is None
    finally:
        session.close()


def test_fake_track_timeout_warns_once_and_holds():
    fake = FakeDevice(zero_message=False)
    fake.write("TRACK 12 -15")
    assert fake.read(0.5) is None
    assert fake.read(0.1)[1] == "WARN TRACK TIMEOUT"
    assert fake.read(1) is None
    assert (fake.cmd_p, fake.cmd_y) == (12, -15)
    fake.write("TRACK -41 3")
    assert fake.read(0.1)[1] == "ERR RANGE"
    assert (fake.cmd_p, fake.cmd_y) == (12, -15)
    fake.write("TRACK 0 0")
    fake.write("HOME")
    assert fake.read(0.1)[1] == "OK HOME"
    assert fake.read(1) is None


def test_default_scenario_runs_end_to_end(tmp_path, monkeypatch):
    monkeypatch.setattr(v8, "flight", lambda session, scenario: run_motion(session, scenario, queue.Queue()))
    fake = FakeDevice(zero_message=False)
    args = v8.parse_args(["flight", "--port", "FAKE", "--scenario", str(BASIC), "--out", str(tmp_path)])
    assert v8.run(args, lambda *_: fake, label="模擬")
    assert fake.closed and fake.commands[-2:] == ["STREAM OFF", "HOME"]
    assert fake.commands[:6] == ["STATUS", "ANGLE P 30", "HOME", "ZERO", "STATUS", "STREAM ON"]
    [out] = tmp_path.iterdir()
    assert {p.name for p in out.iterdir()} == {"raw.csv", "events.csv", "report.md", "plot.png"}
    with (out / "events.csv").open(encoding="utf-8", newline="") as stream:
        events = list(csv.DictReader(stream))
    tracks = [float(row["pc_time"]) for row in events if row["text"].startswith("TRACK ")]
    assert len(tracks) == 601
    assert np.diff(tracks) == pytest.approx(np.full(600, 0.04))
    with (out / "raw.csv").open(encoding="utf-8", newline="") as stream:
        samples = list(csv.DictReader(stream))
    assert max(float(row["cmdY"]) for row in samples) == 30
    report = (out / "report.md").read_text(encoding="utf-8")
    assert all(text in report for text in ("模擬", "完成", "Pitch RMSE", "掉包 0", "邊前進邊右轉", "Yaw 為命令值"))
    assert "開始時 TRACK Pitch 補償設定：8.000°" in report


def test_monitor_track_is_fire_and_forget_and_timeout_is_nonfatal(tmp_path):
    class SilentStatus(FakeDevice):
        def write(self, text):
            if text == "STATUS":
                self.commands.append(text)
                return
            super().write(text)

    fake = SilentStatus(zero_message=False)
    session = v8.Session(fake, tmp_path, "模擬")
    try:
        assert v8.monitor_command(session, "track 2.5 -3") is None
        assert fake.now() == 0 and fake.commands == ["TRACK 2.5 -3"]
        assert v8.monitor_command(session, "STATUS").startswith("警告：")
        assert v8.monitor_command(session, "BACKLASH 7.5") == "OK BACKLASH 7.500"
        assert v8.monitor_command(session, "BACKLASH 16") == "ERR RANGE"
        assert fake.backlash == 7.5
    finally:
        session.close()


def test_interactive_key_presses_use_discrete_plot_marks():
    from matplotlib.figure import Figure
    from uav_flight_v8 import mark_key_presses

    axis = Figure().subplots()
    mark_key_presses(axis, [(0.25, "w"), (1, " "), (2, "escape")])
    assert not axis.patches
    assert axis.lines[0].get_marker() == "v"
    assert list(axis.lines[0].get_xdata()) == [0.25, 1, 2]
    assert [text.get_text() for text in axis.texts] == ["W", "Space", "Esc"]


@pytest.mark.parametrize(("mode", "extra"), [
    ("monitor", []), ("autotest", []), ("yawtest", []), ("flight", ["--interactive"]),
])
def test_ctrl_c_still_sends_cleanup_and_prints_summary(tmp_path, monkeypatch, capsys, mode, extra):
    import signal

    original_run = v8.run

    class InterruptedDevice(FakeDevice):
        def write(self, text):
            super().write(text)
            if text == "STREAM ON":
                signal.raise_signal(signal.SIGINT)

    device = InterruptedDevice(zero_message=False)
    monkeypatch.setattr(v8, "run", lambda args, *, interrupt:
                        original_run(args, lambda *_: device, label="模擬", interrupt=interrupt))
    original_handler = signal.getsignal(signal.SIGINT)
    assert v8.main([mode, "--port", "FAKE", "--out", str(tmp_path), *extra]) == 130
    assert device.commands[-2:] == ["STREAM OFF", "HOME"] and device.closed
    assert signal.getsignal(signal.SIGINT) == original_handler
    captured = capsys.readouterr()
    assert captured.out.endswith("已中止\n") and "總行數" in captured.out
    assert captured.err == ""


def test_interrupt_during_tk_teardown_hides_only_related_error(monkeypatch, capsys):
    import threading
    from matplotlib import pyplot as plt

    tkinter = pytest.importorskip("tkinter")
    interrupt = threading.Event()

    def fail_during_close():
        interrupt.set()
        raise tkinter.TclError('image "pyimage3" does not exist')

    monkeypatch.setattr(plt, "show", fail_during_close)
    with pytest.raises(KeyboardInterrupt):
        v8.display([], live=True, interrupt=interrupt)
    assert "pyimage" not in capsys.readouterr().err

    def fail_normally():
        raise tkinter.TclError("unrelated Tk error")

    monkeypatch.setattr(plt, "show", fail_normally)
    with pytest.raises(tkinter.TclError, match="unrelated"):
        v8.display([], live=True)


def test_replay_ctrl_c_prints_summary_without_opening_serial(tmp_path, monkeypatch, capsys):
    import signal

    path = tmp_path / "raw.csv"
    path.write_text(",".join(v8.RAW_FIELDS) + "\n0,1,10,0,0,0,0,0,0,0,0,0,0\n", encoding="utf-8")
    def stop(*args, **kwargs):
        signal.raise_signal(signal.SIGINT)
        assert kwargs["interrupt"].is_set()
        raise KeyboardInterrupt

    monkeypatch.setattr(v8, "display", stop)
    assert v8.main(["replay", str(path), "--out", str(tmp_path / "out")]) == 130
    result = capsys.readouterr()
    assert "有效資料 1" in result.out and result.out.endswith("已中止\n")
    assert result.err == ""
