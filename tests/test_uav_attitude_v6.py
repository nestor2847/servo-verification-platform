"""以 Agg 驗證 V6 的取樣、記錄及關窗流程。"""

import csv
import io
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import matplotlib
matplotlib.use("Agg")
from matplotlib.backend_bases import CloseEvent
import numpy as np

import uav_attitude_v6 as v6


class AttitudeSimulationTest(unittest.TestCase):
    def test_zero_noise_and_disabled(self):
        for sigma, enabled in ((0, True), (2, False)):
            simulation = v6.AttitudeSimulation(42, sigma, enabled)
            for elapsed in (0, 0.033, 0.066):
                ideal, estimate, error, rmse = simulation.sample(elapsed)
                np.testing.assert_array_equal(estimate, ideal)
                np.testing.assert_array_equal(error, np.zeros(3))
                np.testing.assert_array_equal(rmse, np.zeros(3))

    def test_noise_distribution_rmse_and_seed(self):
        first = v6.AttitudeSimulation(42, 2, True)
        second = v6.AttitudeSimulation(42, 2, True)
        errors = []
        for frame in range(3000):
            elapsed = frame * v6.UPDATE_MS / 1000
            ideal, estimate, error, rmse = first.sample(elapsed)
            np.testing.assert_array_equal((ideal, estimate, error, rmse), second.sample(elapsed))
            np.testing.assert_array_equal(error, estimate - ideal)
            errors.append(error)
        np.testing.assert_allclose(np.mean(errors, axis=0), 0, atol=0.15)
        np.testing.assert_allclose(np.std(errors, axis=0), 2, atol=0.15)
        np.testing.assert_allclose(rmse, np.sqrt(np.mean(np.square(errors), axis=0)))


class AttitudeDisplayTest(unittest.TestCase):
    def test_controls_update_model_and_comparison_lines(self):
        simulation = v6.AttitudeSimulation(42, 0, False)
        display = v6.AttitudeDisplay(simulation, csv.writer(io.StringIO()))
        self.addCleanup(v6.plt.close, display.fig)
        display.update(0, elapsed=0)
        np.testing.assert_array_equal(display.ideal_lines[0].get_ydata(), [0])
        np.testing.assert_array_equal(display.estimate_lines[0].get_ydata(), [0])

        display.noise_slider.set_val(2)
        display.noise_toggle.set_active(0)
        display.update(1, elapsed=0.033)
        self.assertTrue(simulation.enabled)
        self.assertEqual(simulation.sigma, 2)
        ideal = [line.get_ydata()[-1] for line in display.ideal_lines]
        estimate = [line.get_ydata()[-1] for line in display.estimate_lines]
        self.assertFalse(np.array_equal(ideal, estimate))
        np.testing.assert_allclose(
            np.array(display.front_line.get_data_3d())[:, -1],
            v6.rotation_matrix(*estimate) @ v6.NOSE,
        )
        self.assertIn("RMSE", display.errors.get_text())

        display.noise_toggle.set_active(0)
        display.update(2, elapsed=0.066)
        self.assertEqual(display.ideal_lines[0].get_ydata()[-1], display.estimate_lines[0].get_ydata()[-1])

    def test_headless_csv_and_simulated_window_close(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            opened = []
            animations = []
            original_open = Path.open
            original_animation = v6.FuncAnimation

            def track_open(path, mode="r", *args, **kwargs):
                file = original_open(path, mode, *args, **kwargs)
                if mode == "x":
                    opened.append(file)
                return file

            def create_animation(*args, **kwargs):
                animation = original_animation(*args, **kwargs)
                animations.append(animation)
                return animation

            def simulate_show(*, block):
                self.assertTrue(block)
                fig = v6.plt.gcf()
                fig.canvas.draw()
                self.assertTrue(animations[-1]._step())
                self.assertFalse(opened[-1].closed)
                fig.canvas.callbacks.process("close_event", CloseEvent("close_event", fig.canvas))

            with (
                patch.object(v6, "__file__", str(root / "uav_attitude_v6.py")),
                patch.object(Path, "open", track_open),
                patch.object(v6, "FuncAnimation", create_animation),
                patch.object(v6.plt, "show", side_effect=simulate_show),
            ):
                for args in (["--headless-frames", "3"], ["--headless-frames", "3"], []):
                    with patch.object(sys, "argv", ["v6", "--seed", "42", *args]):
                        v6.main()
                    self.assertTrue(opened[-1].closed)

            logs = sorted((root / "logs").glob("*.csv"))
            self.assertEqual(len(logs), 3)
            for log in logs:
                self.assertRegex(log.name, r"^uav_log_\d{8}_\d{6}_\d{6}\.csv$")
            self.assertEqual(logs[0].read_bytes(), logs[1].read_bytes())
            with logs[0].open(newline="", encoding="utf-8") as file:
                header, *rows = csv.reader(file)
            self.assertEqual(header, [
                "Time_s", "Roll_deg", "Pitch_deg", "Yaw_deg",
                "Roll_Est_deg", "Pitch_Est_deg", "Yaw_Est_deg",
                "Roll_Error_deg", "Pitch_Error_deg", "Yaw_Error_deg",
                "Roll_RMSE_deg", "Pitch_RMSE_deg", "Yaw_RMSE_deg",
            ])
            self.assertEqual([row[0] for row in rows], ["0.000", "0.033", "0.066"])
            self.assertTrue(all(
                len(row) == len(header) and all(re.fullmatch(r"-?\d+\.\d{3}", value) for value in row)
                for row in rows
            ))
            values = np.array(rows, dtype=float)
            np.testing.assert_allclose(values[:, 4:7] - values[:, 1:4], values[:, 7:10], atol=0.0016)
            self.assertTrue(np.any(values[:, 7:10]))
            np.testing.assert_allclose(
                values[-1, 10:13], np.sqrt(np.mean(values[:, 7:10] ** 2, axis=0)), atol=0.001
            )
            with logs[-1].open(newline="", encoding="utf-8") as file:
                self.assertEqual(len(list(csv.reader(file))), 2)
