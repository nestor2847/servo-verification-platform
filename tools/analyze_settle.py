"""分析 V8 autotest 的 raw.csv：比較「加速度計角度」與「濾波後角度」的穩定時間。

用途：判斷穩定時間是由機構晃動，還是由互補濾波器的收斂造成。

用法：
    python tools/analyze_settle.py logs/autotest_20261206_150714

會讀取資料夾內的 raw.csv，以及 report.md 裡的 pitch0。
"""
import argparse
import csv
import re
from pathlib import Path

import numpy as np

SAMPLE_HZ = 100
GYRO_COUNTS_PER_DPS = 32.8   # 陀螺儀 ±1000°/s
GYRO_PITCH_SIGN = -1         # 與韌體 config.h 一致


def read_pitch0(report_path: Path) -> float:
    """從 report.md 的 STATUS 行讀出 pitch0。"""
    text = report_path.read_text(encoding="utf-8")
    match = re.search(r"pitch0=(-?\d+(?:\.\d+)?)", text)
    if not match:
        raise ValueError(f"在 {report_path} 找不到 pitch0")
    return float(match.group(1))


def settle_time(signal, start, end, window=50, hold=100, tol=0.5):
    """與 V8 相同的判定：最近 window 筆的變化 < tol，且持續 hold 筆。

    回傳「開始符合條件」的時間（秒，從指令改變算起）；
    V8 報告的穩定時間是確認完成的時間，約再加 hold / SAMPLE_HZ 秒。
    """
    ok = 0
    for j in range(start + window, end):
        w = signal[j - window:j]
        if w.max() - w.min() < tol:
            ok += 1
            if ok >= hold:
                return (j - hold - start) / SAMPLE_HZ
        else:
            ok = 0
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("folder", type=Path, help="autotest 紀錄資料夾")
    args = parser.parse_args()

    pitch0 = read_pitch0(args.folder / "report.md")
    with open(args.folder / "raw.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    cmd = np.array([float(r["cmdP"]) for r in rows])
    ax = np.array([float(r["ax"]) for r in rows])
    az = np.array([float(r["az"]) for r in rows])
    gy = np.array([float(r["gy"]) for r in rows])
    pitch_filtered = np.array([float(r["pitch"]) for r in rows])

    # 只用加速度計算的角度（與韌體相同公式，抬頭為正），再做 5 點移動平均去雜訊
    pitch_accel = -np.degrees(np.arctan2(ax, -az)) - pitch0
    pitch_accel_smooth = np.convolve(pitch_accel, np.ones(5) / 5, mode="same")
    pitch_rate = GYRO_PITCH_SIGN * gy / GYRO_COUNTS_PER_DPS

    changes = [i for i in range(1, len(cmd)) if cmd[i] != cmd[i - 1]]
    print(f"pitch0 = {pitch0:.2f}°")
    print("目標變化          伺服轉完(s)  加速度計穩定(s)  濾波穩定(s)  最終值差(濾波−加速度計)")
    motion, accel, filt = [], [], []
    for n, i in enumerate(changes):
        end = changes[n + 1] if n + 1 < len(changes) else len(cmd)
        moving = np.where(np.abs(pitch_rate[i:end]) > 20)[0]
        t_motion = moving[-1] / SAMPLE_HZ if len(moving) else 0.0
        t_accel = settle_time(pitch_accel_smooth, i, end)
        t_filt = settle_time(pitch_filtered, i, end)
        diff = pitch_filtered[end - 50:end].mean() - pitch_accel[end - 50:end].mean()
        print(f"{cmd[i - 1]:7.1f} → {cmd[i]:6.1f}   {t_motion:8.2f}   {str(t_accel):>12}   {str(t_filt):>10}   {diff:+.2f}")
        # 只統計往目標移動的步驟（預備位置那段會因單向趨近而無法判定）
        if t_accel is not None and t_filt is not None:
            motion.append(t_motion)
            accel.append(t_accel)
            filt.append(t_filt)

    if filt:
        print()
        print(f"平均：伺服轉完 {np.mean(motion):.2f} s｜加速度計穩定 {np.mean(accel):.2f} s｜濾波穩定 {np.mean(filt):.2f} s")
        print("（穩定時間為「開始符合條件」的時間；V8 報告的數字約再加 1 秒確認期。）")


if __name__ == "__main__":
    main()
