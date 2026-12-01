"""驗證 V7 的六軸模型、互補濾波和 headless 輸出。"""

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import matplotlib
matplotlib.use("Agg")
import numpy as np

import uav_attitude_v7 as v7


class SensorSimulationTest(unittest.TestCase):
    def test_ideal_sensors_recover_gravity_tilt_and_body_rates(self):
        simulation = v7.SensorSimulation(42, imperfections=False)
        accel, gyro, angles, _, _ = simulation.sample(0)
        np.testing.assert_allclose(accel, [0, 0, 1])
        np.testing.assert_allclose(gyro, [16, 7.5, 13.5])
        np.testing.assert_allclose(angles, 0)
        for frame in range(1, 301):
            elapsed = frame * v7.UPDATE_MS / 1000
            accel, gyro, angles, _, rmse = simulation.sample(elapsed)
            self.assertAlmostEqual(np.linalg.norm(accel), 1)
            np.testing.assert_allclose(angles[1], angles[0], atol=1e-12)
            np.testing.assert_allclose(
                v7.tilt_rates(angles[0], gyro),
                (v7.AMPLITUDES * v7.FREQUENCIES * np.cos(elapsed * v7.FREQUENCIES))[:2],
                atol=1e-12,
            )
        self.assertTrue(np.all(rmse[-1] < 0.15))
        np.testing.assert_array_equal(simulation.gyro_drift, 0)

    def test_gravity_provides_no_yaw_reference(self):
        level = v7.rotation_matrix(12, -8, 0)[2]
        heading_changed = v7.rotation_matrix(12, -8, 120)[2]
        np.testing.assert_array_equal(level, heading_changed)

    def test_seed_drift_and_filtered_rmse(self):
        first = v7.SensorSimulation(42)
        second = v7.SensorSimulation(42)
        errors = []
        for frame in range(2000):
            elapsed = frame * v7.UPDATE_MS / 1000
            observed = first.sample(elapsed)
            for left, right in zip(observed, second.sample(elapsed)):
                np.testing.assert_array_equal(left, right)
            _, _, angles, error, rmse = observed
            np.testing.assert_array_equal(error, angles[1:] - angles[0])
            errors.append(error)
        self.assertGreater(np.linalg.norm(first.gyro_drift), 0)
        np.testing.assert_allclose(rmse, np.sqrt(np.mean(np.square(errors), axis=0)))
        self.assertTrue(np.all(rmse[-1] < rmse[:-1]))

    def test_headless_csv_and_figure_cleanup(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            existing_figures = v7.plt.get_fignums()
            files = []
            original_open = Path.open

            def track_open(path, mode="r", *args, **kwargs):
                file = original_open(path, mode, *args, **kwargs)
                if mode == "x":
                    files.append(file)
                return file

            with (
                patch.object(v7, "__file__", str(root / "uav_attitude_v7.py")),
                patch.object(sys, "argv", ["v7", "--headless-frames", "5", "--seed", "42"]),
                patch.object(Path, "open", track_open),
            ):
                v7.main()

            self.assertEqual(v7.plt.get_fignums(), existing_figures)
            self.assertEqual(len(files), 1)
            self.assertTrue(files[0].closed)
            [log] = (root / "logs").glob("*.csv")
            self.assertRegex(log.name, r"^uav_v7_\d{8}_\d{6}_\d{6}\.csv$")
            with log.open(newline="", encoding="utf-8") as file:
                reader = csv.DictReader(file)
                rows = list(reader)
            self.assertEqual(len(reader.fieldnames), 27)
            self.assertIn("Gyro_Z_deg_s", reader.fieldnames)
            self.assertFalse(any("Yaw" in name for name in reader.fieldnames))
            self.assertEqual([row["Time_s"] for row in rows],
                             ["0.000000", "0.033000", "0.066000", "0.099000", "0.132000"])
            for axis in ("Roll", "Pitch"):
                for row in rows:
                    error = float(row[f"{axis}_Filtered_deg"]) - float(row[f"{axis}_Ideal_deg"])
                    self.assertAlmostEqual(error, float(row[f"{axis}_Filtered_Error_deg"]), places=5)
