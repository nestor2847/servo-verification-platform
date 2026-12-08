"""手持遙控序列資料與離線整合測試。"""
import csv
import matplotlib
import pytest
import uav_hw_v8 as v8
import uav_remote as remote
from test_v8 import FakeDevice

matplotlib.use("Agg")
ROW = "$R,10,500,E,12.34,-2.50,1,1,1,-64,2,3"
ROW_SENSOR = ROW + ",1,1"


@pytest.mark.parametrize("line", [ROW, ROW_SENSOR, "$R", "$R,bad,values"])
def test_v8_ignores_remote_lines(line):
    assert v8.parse_line(line) is None


def test_remote_row():
    data = remote.parse_remote(ROW, 0.25)
    assert (data.seq, data.hand_pitch, data.hand_roll, data.rssi, data.rx_loss) == (10, 12.34, -2.5, -64, 2)
    assert data.active == data.link == 1 and data.rx_overwrite == 3
    assert remote.parse_remote(ROW.rsplit(",", 1)[0], 0.25).rx_overwrite is None
    assert data.button_raw is None and data.sensor_ok is None
    separate = remote.parse_remote(ROW.replace(",1,1,1,", ",0,0,1,") + ",1,0", 0.25)
    assert separate.button == 0 and separate.button_raw == 1 and separate.sensor_ok == 0
    assert remote.parse_remote(ROW + ",-1,0", 0).button_raw is None


@pytest.mark.parametrize("line", [
    ROW.rsplit(",", 2)[0], ROW + ",extra", ROW.replace(",E,", ",X,"),
    ROW.replace("12.34", "nan"), ROW.replace(",1,1,1,", ",2,1,1,"),
    ROW.replace("-64", "-600"), ROW[:-1] + "-2", ROW + ",2,0", ROW + ",1,2",
])
def test_reject_invalid_remote_rows(line):
    with pytest.raises(ValueError):
        remote.parse_remote(line, 0)


def test_control_interruptions_distinguish_independent_causes():
    active = remote.parse_remote(ROW_SENSOR, 0)
    release = remote.parse_remote(ROW.replace(",1,1,1,", ",0,0,1,") + ",0,1", 0)
    invalid = remote.parse_remote(ROW.replace(",1,1,1,", ",0,0,1,") + ",1,0", 0)
    disconnected = remote.parse_remote(ROW.replace(",1,1,1,", ",0,0,0,") + ",0,0", 0)
    legacy = remote.parse_remote(ROW.replace(",1,1,1,", ",0,0,1,"), 0)
    assert remote.control_interruptions([active, release, active, invalid, invalid, active, disconnected,
                                         active, legacy]) == {
        "放開按鈕": 1, "感測器無效": 1, "斷線": 1, "無法判定": 1,
    }


class RemoteFake(FakeDevice):
    def __init__(self, legacy=False):
        super().__init__(zero_message=False)
        self.legacy = legacy
        self.source = None

    def write(self, text):
        if text.startswith("REMOTE ON "):
            self.commands.append(text)
            self.source = text.split()[-1]
            now = self.clock
            self.pending.append((now + 0.01, "OK " + text))
            tag = "E" if self.source == "ESPNOW" else "W"
            lost = 2 if tag == "E" else 0
            overwrite = "" if self.legacy else ",3"
            if tag == "E" and not self.legacy:
                for offset in (0.06, 0.30):
                    self.pending.append((now + offset, "WARN REMOTE SEQ RESET"))
            # 預錄序列包含斷線、復連時仍按住、放開及重按。
            states = [(0, 0, 0, 0), (4, 0, 0, 1), (4, 1, 1, 1), (9, 1, 1, 1),
                      (0, 0, 0, 0), (9, 1, 0, 1), (7, 0, 0, 1), (7, 1, 1, 1)]
            for i, (pitch, button, active, link) in enumerate(states):
                offset = (i + 1) * 0.05
                sensor_status = "" if self.legacy else f",{button},{link}"
                self.pending.append((now + offset,
                                     f"$R,{i},{round((now + offset) * 1000)},{tag},{pitch},0,"
                                     f"{button},{active},{link},-60,{lost}{overwrite}{sensor_status}"))
            self.pending.sort()
        elif text == "STATUS" and self.source:
            super().write(text)
            when, reply = self.pending[-1]
            lost = 2 if self.source == "ESPNOW" else 0
            overwrite = "" if self.legacy else " RX_OVERWRITE=3 DYN_HOLD=8 INVALID_RANGE=2 INVALID_I2C=1"
            self.pending[-1] = when, reply + f" REMOTE=ON RX=98 RX_LOSS={lost}{overwrite} TEST=1"
        elif text == "REMOTE OFF":
            self.commands.append(text)
            self.source = None
            self.pending.append((self.clock + 0.01, "OK REMOTE OFF"))
            self.pending.sort()
        else:
            super().write(text)


@pytest.mark.parametrize(("wired", "legacy"), [(False, False), (True, False), (False, True)])
def test_remote_fake_reports_disconnect_and_preserves_v8(tmp_path, monkeypatch, wired, legacy):
    def watch(session):
        for _ in session.until(session.now() + 0.5):
            pass

    monkeypatch.setattr(remote, "run_monitor", watch)
    fake = RemoteFake(legacy=legacy)
    args = type("Args", (), dict(port="FAKE", baud=v8.BAUD, wired=wired, out=tmp_path))
    remote.run(args, lambda *_: fake, label="模擬")
    assert fake.commands[:6] == ["STATUS", "ANGLE P 30", "HOME", "ZERO", "STATUS", "STREAM ON"]
    assert ("REMOTE ON WIRED" if wired else "REMOTE ON ESPNOW") in fake.commands
    assert fake.commands[-3:] == ["REMOTE OFF", "STREAM OFF", "HOME"] and fake.closed
    [folder] = tmp_path.glob("remote_*")
    assert {p.name for p in folder.iterdir()} == {"raw.csv", "remote.csv", "events.csv", "plot.png", "report.md"}
    with (folder / "remote.csv").open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 8 and rows[5]["button"] == "1" and rows[5]["active"] == "0"
    assert rows[7]["active"] == "1"
    events = (folder / "events.csv").read_text(encoding="utf-8")
    assert "LINK LOST" in events and "LINK RECOVERED" in events
    report = (folder / "report.md").read_text(encoding="utf-8")
    assert "斷線次數：1" in report and "bad_lines 0" in report
    assert "控制中斷次數：1（放開按鈕 0、感測器無效 0、斷線 1、無法判定 0）" in report
    if not legacy:
        assert rows[5]["button_raw"] == "1" and rows[5]["sensor_ok"] == "1"
        assert "DYN_HOLD=8、INVALID_RANGE=2、INVALID_I2C=1" in report
    if legacy:
        assert rows[-1]["rx_overwrite"] == ""
        assert "RX_LOSS：無法拆分（舊版混合計數 2）" in report and "RX_OVERWRITE：未回報" in report
    else:
        assert rows[-1]["rx_overwrite"] == "3" and "RX_OVERWRITE：3" in report
        if not wired:
            assert "RX_LOSS：2" in report and "2.00%" in report
            assert events.count("REMOTE SEQ RESET") == 2 and "序號基準重設次數：2" in report
        else:
            assert "RX_LOSS：無適用資料" in report and "REMOTE SEQ RESET" not in events
