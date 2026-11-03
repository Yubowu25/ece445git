#!/usr/bin/env python3
"""Fit the thermal centroid-to-working-tip affine map using measured CSV data.

CSV columns: u,v,x_mm,y_mm. Use RAW, unmirrored thermal centroid coordinates.
x_mm/y_mm must locate the actual working tip relative to the hood center,
expressed in link-2 axes. Keep iron orientation fixed during collection/use.
This is an offline fitting/reporting tool; it never connects to or arms hardware.
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


@dataclass(frozen=True)
class Sample:
    u: float
    v: float
    x_mm: float
    y_mm: float


@dataclass(frozen=True)
class AffineMap:
    a: float
    b: float
    c: float
    d: float
    offset_x: float
    offset_y: float

    def predict(self, u: float, v: float) -> tuple[float, float]:
        du, dv = u - 15.5, v - 11.5
        return (
            self.a * du + self.b * dv + self.offset_x,
            self.c * du + self.d * dv + self.offset_y,
        )

    def command(self) -> str:
        values = (self.a, self.b, self.c, self.d, self.offset_x, self.offset_y)
        return "map " + " ".join(format(value, ".9g") for value in values)


@dataclass(frozen=True)
class Residuals:
    count: int
    rmse_mm: float
    max_error_mm: float


def _validated(samples: Iterable[Sample], minimum: int = 1) -> list[Sample]:
    points = list(samples)
    if len(points) < minimum:
        raise ValueError(f"need at least {minimum} samples; found {len(points)}")
    for index, point in enumerate(points, 1):
        if not all(math.isfinite(value) for value in
                   (point.u, point.v, point.x_mm, point.y_mm)):
            raise ValueError(f"sample {index} contains a nonfinite number")
    return points


def read_samples(path: str | Path) -> list[Sample]:
    """Read strict numeric sample rows, allowing additional named CSV columns."""
    required = ("u", "v", "x_mm", "y_mm")
    points = []
    with Path(path).open("r", encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        names = reader.fieldnames or []
        missing = set(required) - set(names)
        if missing:
            raise ValueError("CSV is missing columns: " + ", ".join(sorted(missing)))
        if len(names) != len(set(names)) or any(not name for name in names):
            raise ValueError("CSV column names must be nonempty and unique")
        for row in reader:
            if None in row:
                raise ValueError(f"CSV line {reader.line_num} has extra unnamed values")
            try:
                values = [float(row[name]) for name in required]
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV line {reader.line_num} needs four numeric values") from error
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f"CSV line {reader.line_num} contains a nonfinite number")
            points.append(Sample(*values))
    return _validated(points)


def _solve(matrix: Sequence[Sequence[float]], rhs: Sequence[float]) -> list[float]:
    """Solve a 3x3 system with partial pivoting; reject degenerate geometry."""
    rows = [list(matrix[index]) + [rhs[index]] for index in range(3)]
    if not all(math.isfinite(value) for row in rows for value in row):
        raise ValueError("sample magnitudes overflow the affine fit")
    scale = max(abs(value) for row in matrix for value in row)
    if scale == 0:
        raise ValueError("singular fit: use noncollinear image locations")
    for column in range(3):
        pivot = max(range(column, 3), key=lambda index: abs(rows[index][column]))
        if abs(rows[pivot][column]) <= scale * 1e-10:
            raise ValueError("singular/ill-conditioned fit: use noncollinear image locations")
        rows[column], rows[pivot] = rows[pivot], rows[column]
        divisor = rows[column][column]
        rows[column] = [value / divisor for value in rows[column]]
        for index in range(3):
            if index == column:
                continue
            factor = rows[index][column]
            rows[index] = [value - factor * other
                           for value, other in zip(rows[index], rows[column])]
    answer = [row[3] for row in rows]
    if not all(math.isfinite(value) for value in answer):
        raise ValueError("affine fit produced nonfinite coefficients")
    return answer


def fit_affine(samples: Iterable[Sample]) -> AffineMap:
    """Least-squares fit of both axes through separate 3x3 normal equations."""
    points = _validated(samples, minimum=6)
    design = [(point.u - 15.5, point.v - 11.5, 1.0) for point in points]
    try:
        matrix = [[math.fsum(row[i] * row[j] for row in design)
                   for j in range(3)] for i in range(3)]
        x_rhs = [math.fsum(row[i] * point.x_mm for row, point in zip(design, points))
                 for i in range(3)]
        y_rhs = [math.fsum(row[i] * point.y_mm for row, point in zip(design, points))
                 for i in range(3)]
    except (OverflowError, ValueError) as error:
        raise ValueError("sample magnitudes overflow the affine fit") from error
    a, b, offset_x = _solve(matrix, x_rhs)
    c, d, offset_y = _solve(matrix, y_rhs)
    mapping = AffineMap(a, b, c, d, offset_x, offset_y)
    if abs(a * d - b * c) < 0.001:
        raise ValueError("fitted map is singular or below the firmware determinant limit")
    if any(abs(value) > 1000 for value in (a, b, c, d, offset_x, offset_y)):
        raise ValueError("fitted coefficients exceed the firmware map limit of 1000")
    return mapping


def evaluate(mapping: AffineMap, samples: Iterable[Sample]) -> Residuals:
    points = _validated(samples)
    errors = []
    for point in points:
        x_mm, y_mm = mapping.predict(point.u, point.v)
        error = math.hypot(x_mm - point.x_mm, y_mm - point.y_mm)
        if not math.isfinite(error):
            raise ValueError("sample magnitudes overflow residual evaluation")
        errors.append(error)
    # Scale first to avoid overflow when squaring large but finite residuals.
    maximum = max(errors)
    rmse = maximum * math.sqrt(math.fsum((value / maximum) ** 2 for value in errors) /
                              len(errors)) if maximum else 0.0
    return Residuals(len(points), rmse, maximum)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=Path, required=True,
                        help="fit CSV with u,v,x_mm,y_mm; at least six noncollinear samples")
    parser.add_argument("--check", type=Path,
                        help="separate held-out measurement CSV; never used for fitting")
    parser.add_argument("--placement-uncertainty-mm", type=float, default=1.0,
                        help="placement uncertainty added to held-out maximum error (default: 1 mm)")
    args = parser.parse_args(argv)
    uncertainty = args.placement_uncertainty_mm
    if not math.isfinite(uncertainty) or not 0 <= uncertainty <= 1:
        parser.error("placement uncertainty must be finite and between 0 and 1 mm")
    try:
        if args.check and args.samples.resolve() == args.check.resolve():
            raise ValueError("--check must be a separate held-out measurement file")
        samples = read_samples(args.samples)
        mapping = fit_affine(samples)
        training = evaluate(mapping, samples)
        check = evaluate(mapping, read_samples(args.check)) if args.check else None
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))

    print(mapping.command())
    print("yaw 0")
    print("Yaw 0 is appropriate when x_mm/y_mm were measured in link-2 axes.")
    print(f"Fit samples: {training.count}; training RMSE: {training.rmse_mm:.3f} mm; "
          f"maximum residual: {training.max_error_mm:.3f} mm")
    print("Training residuals measure fit quality; they do not establish independent accuracy.")
    if check:
        combined = check.max_error_mm + uncertainty
        comparison = "within" if combined <= 7 else "exceeds"
        print(f"Held-out samples: {check.count}; RMSE: {check.rmse_mm:.3f} mm; "
              f"maximum error: {check.max_error_mm:.3f} mm")
        print(f"Held-out max + placement uncertainty: {check.max_error_mm:.3f} + "
              f"{uncertainty:.3f} = {combined:.3f} mm; {comparison} the 7 mm budget.")
        print("This comparison covers only the supplied measurements; complete the documented "
              "height, temperature and timing verification separately.")
    else:
        print("No held-out measurements supplied. Use --check with separately collected data.")
    print("Offline report only: apply commands manually after reviewing measurements. "
          "Nothing was sent to the controller; no calibration confirmation or arming occurred.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
