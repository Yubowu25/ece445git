"""Measured-data affine calibration regression tests; no third-party packages."""

import contextlib
import csv
import importlib.util
import io
import math
from pathlib import Path
import sys
import tempfile
import unittest


MODULE_PATH = Path(__file__).resolve().parents[1] / "thermal_cam" / "calibrate.py"
SPEC = importlib.util.spec_from_file_location("thermal_calibrate", MODULE_PATH)
calibrate = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = calibrate
SPEC.loader.exec_module(calibrate)


class CalibrateTests(unittest.TestCase):
    def setUp(self):
        self.mapping = calibrate.AffineMap(3.0, -0.5, 0.4, -2.6, 2.5, -4.0)
        self.locations = [(5, 4), (15, 4), (25, 4), (5, 18), (15, 18), (25, 18)]

    def samples(self, locations=None):
        return [calibrate.Sample(u, v, *self.mapping.predict(u, v))
                for u, v in (locations or self.locations)]

    def write_csv(self, directory, name, samples):
        path = Path(directory) / name
        with path.open("w", newline="", encoding="utf-8") as target:
            writer = csv.writer(target)
            writer.writerow(["u", "v", "x_mm", "y_mm"])
            for point in samples:
                writer.writerow([point.u, point.v, point.x_mm, point.y_mm])
        return path

    def test_known_map_fit(self):
        result = calibrate.fit_affine(self.samples())
        for actual, expected in zip(vars(result).values(), vars(self.mapping).values()):
            self.assertAlmostEqual(actual, expected, places=10)
        self.assertLess(calibrate.evaluate(result, self.samples()).max_error_mm, 1e-10)
        self.assertTrue(result.command().startswith("map 3 -0.5 0.4 -2.6 2.5 -4"))

    def test_noisy_fit_generalizes_to_held_out_locations(self):
        noise = [(0.2, -0.1), (-0.1, 0.2), (0.1, -0.2),
                 (-0.2, 0.1), (0.1, 0.1), (-0.1, -0.1)]
        points = [calibrate.Sample(p.u, p.v, p.x_mm + dx, p.y_mm + dy)
                  for p, (dx, dy) in zip(self.samples(), noise)]
        fitted = calibrate.fit_affine(points)
        training = calibrate.evaluate(fitted, points)
        held_out = calibrate.evaluate(fitted, self.samples([(8, 8), (20, 14), (16, 10)]))
        self.assertGreater(training.rmse_mm, 0)
        self.assertLess(training.rmse_mm, 0.3)
        self.assertLess(held_out.max_error_mm, 0.3)

    def test_at_least_six_samples_required(self):
        with self.assertRaisesRegex(ValueError, "at least 6"):
            calibrate.fit_affine(self.samples()[:5])

    def test_collinear_image_locations_rejected(self):
        with self.assertRaisesRegex(ValueError, "noncollinear"):
            calibrate.fit_affine(self.samples([(i + 2, i + 3) for i in range(6)]))

    def test_nonfinite_samples_rejected(self):
        for value in [math.nan, math.inf, -math.inf]:
            points = self.samples()
            points[0] = calibrate.Sample(value, 5, 0, 0)
            with self.assertRaisesRegex(ValueError, "nonfinite"):
                calibrate.fit_affine(points)
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(directory, "nan.csv", [calibrate.Sample(1, 2, math.nan, 4)])
            with self.assertRaisesRegex(ValueError, "nonfinite"):
                calibrate.read_samples(path)

    def test_missing_columns_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "missing.csv"
            path.write_text("u,v,x_mm\n1,2,3\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "missing columns: y_mm"):
                calibrate.read_samples(path)

    def test_bad_numeric_and_extra_values_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.csv"
            for row, message in [("1,2,oops,4", "numeric"),
                                 ("1,2,3,4,5", "extra unnamed")]:
                path.write_text("u,v,x_mm,y_mm\n" + row + "\n", encoding="utf-8")
                with self.assertRaisesRegex(ValueError, message):
                    calibrate.read_samples(path)

    def test_held_out_error_and_cli_budget_report(self):
        held_out = self.samples([(10, 10), (22, 14)])
        first = held_out[0]
        held_out[0] = calibrate.Sample(first.u, first.v, first.x_mm + 3, first.y_mm + 4)
        report = calibrate.evaluate(self.mapping, held_out)
        self.assertEqual(report.count, 2)
        self.assertAlmostEqual(report.max_error_mm, 5)
        self.assertAlmostEqual(report.rmse_mm, 5 / math.sqrt(2))
        with tempfile.TemporaryDirectory() as directory:
            training_path = self.write_csv(directory, "fit.csv", self.samples())
            check_path = self.write_csv(directory, "check.csv", held_out)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(calibrate.main(["--samples", str(training_path),
                                                 "--check", str(check_path)]), 0)
            text = output.getvalue()
            self.assertIn("yaw 0", text)
            self.assertIn("5.000 + 1.000 = 6.000 mm; within", text)
            self.assertIn("no calibration confirmation or arming occurred", text)

    def test_held_out_budget_exceeded_report(self):
        held_out = [calibrate.Sample(10, 10, 200, 200)]
        with tempfile.TemporaryDirectory() as directory:
            training_path = self.write_csv(directory, "fit.csv", self.samples())
            check_path = self.write_csv(directory, "check.csv", held_out)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                calibrate.main(["--samples", str(training_path), "--check", str(check_path)])
            self.assertIn("exceeds the 7 mm budget", output.getvalue())

    def test_same_file_cannot_be_presented_as_held_out(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write_csv(directory, "fit.csv", self.samples())
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                calibrate.main(["--samples", str(path), "--check", str(path)])
            self.assertEqual(error.exception.code, 2)

    def test_noninvertible_output_map_rejected(self):
        points = [calibrate.Sample(u, v, u - 15.5, 2 * (u - 15.5))
                  for u, v in self.locations]
        with self.assertRaisesRegex(ValueError, "determinant"):
            calibrate.fit_affine(points)


if __name__ == "__main__":
    unittest.main()
