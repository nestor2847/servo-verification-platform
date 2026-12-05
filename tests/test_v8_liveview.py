"""共用即時畫面的座標、繪圖與回放時間測試。"""
import matplotlib
import numpy as np
import pytest
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from uav_hw_v8 import Sample, parse_args
from uav_liveview_v8 import LiveView, ReplayTimeline, attitude_to_xyz


matplotlib.use("Agg")


def sample(stamp, *, target=10, pitch=15, yaw=20):
    return Sample(stamp, 0, round(stamp * 1000), target, yaw, 0, 0, -16384, 0, 0, 0, 2, pitch)


def test_pitch_roll_and_yaw_axes():
    assert attitude_to_xyz((1, 0, 0), 0, 15, 0) == pytest.approx(
        (np.cos(np.deg2rad(15)), 0, np.sin(np.deg2rad(15))))
    assert attitude_to_xyz((1, 0, 0), 0, 0, 20) == pytest.approx(
        (np.cos(np.deg2rad(20)), -np.sin(np.deg2rad(20)), 0))
    assert attitude_to_xyz((0, 1, 0), 15, 0, 0)[2] > 0


def test_liveview_updates_overlays_and_preserves_camera():
    import warnings

    figure = Figure()
    canvas = FigureCanvasAgg(figure)
    view = LiveView(figure, "V8 | SIMULATION")
    view.model.view_init(elev=44, azim=12)
    ids = [id(line) for lines in view.models for line in lines]
    view.update([sample(1), sample(2)], "autotest", rate=100, dropped=3)
    assert view.subtitle.get_text() == "autotest"
    assert view.metrics[2].get_color() == "firebrick"
    assert view.metrics[-2].get_text() == "100.00 Hz"
    assert view.metrics[-1].get_text() == "3"
    target_nose, measured_nose = (lines[-1].get_data_3d() for lines in view.models)
    assert target_nose[1][1] < 0 and measured_nose[1][1] < 0
    assert measured_nose[2][1] > target_nose[2][1] > 0
    assert view.trends["pitch"].get_xdata() == [-1, 0]
    view.update([sample(3, target=12, pitch=15)], "monitor", rate=99, dropped=0)
    assert view.metrics[2].get_color() == "black"
    assert (view.model.elev, view.model.azim) == (44, 12)
    assert ids == [id(line) for lines in view.models for line in lines]
    # 環境缺中文字型時仍測試完整繪圖，只略過缺字警告。
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Glyph .* missing from font")
        canvas.draw()
    assert view.frame_count == 1


@pytest.mark.parametrize("speed,factor", [(0.5, 2), (1.0, 1), (2.0, 0.5)])
def test_replay_preserves_uneven_time_spacing(speed, factor):
    now = [100.0]
    timeline = ReplayTimeline([sample(7), sample(7.25), sample(9), sample(10)], speed,
                              clock=lambda: now[0])
    for elapsed, expected in ((0, 1), (0.125, 1), (0.25, 2), (1, 2), (2, 3), (3, 4), (9, 4)):
        now[0] = 100 + elapsed * factor
        assert timeline.visible_count() == expected


@pytest.mark.parametrize("speed", ["0", "-1", "nan", "inf"])
def test_replay_rejects_invalid_speed(speed):
    with pytest.raises(SystemExit):
        parse_args(["replay", "raw.csv", "--speed", speed])


def test_blit_recaches_rotated_camera():
    import warnings

    figure = Figure()
    canvas = FigureCanvasAgg(figure)
    view = LiveView(figure, "V8 | SIMULATION", blit=True)
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Glyph .* missing from font")
        view.update([sample(1)], "monitor", rate=100, dropped=0)
        view.render()
        initial_background = view.background
        view.model.view_init(elev=28, azim=42)
        canvas.draw()
        assert view.background is not initial_background
        view.update([sample(2)], "monitor", rate=100, dropped=0)
        view.render()
    assert view.frame_count == 2
    assert (view.model.elev, view.model.azim) == (28, 42)


def test_camera_shortcuts_and_caption():
    from matplotlib.backend_bases import KeyEvent

    figure = Figure()
    canvas = FigureCanvasAgg(figure)
    view = LiveView(figure, "V8 | SIMULATION")
    canvas.draw_idle = lambda: None
    assert "目前視角：斜上方" in view.camera_caption.get_text()
    for key, name, pose in (("2", "側面", (0, -90)), ("3", "正上方", (90, -90)),
                            ("1", "斜上方", (25, -140))):
        canvas.callbacks.process("key_press_event", KeyEvent("key_press_event", canvas, key))
        assert (view.model.elev, view.model.azim) == pose
        caption = view.camera_caption.get_text()
        assert f"目前視角：{name}" in caption
        assert "1 斜上方" in caption and "2 側面" in caption and "3 正上方" in caption
    view.model.view_init(elev=50, azim=12)
    view.update([], "monitor", rate=100, dropped=0)
    assert "目前視角：自訂" in view.camera_caption.get_text()


def test_liveview_thins_only_trends_and_keeps_endpoints():
    figure = Figure()
    FigureCanvasAgg(figure)
    view = LiveView(figure, "V8 | SIMULATION")
    samples = [sample(i / 100, pitch=i / 100) for i in range(1001)]
    view.update(samples, "monitor", rate=100, dropped=4)
    times = view.trends["pitch"].get_xdata()
    assert len(times) == 300 and times[0] == -10 and times[-1] == 0
    assert len(samples) == 1001 and view.metrics[1].get_text() == "10.00°"
    assert view.metrics[-2].get_text() == "100.00 Hz"
    assert view.metrics[-1].get_text() == "4"
