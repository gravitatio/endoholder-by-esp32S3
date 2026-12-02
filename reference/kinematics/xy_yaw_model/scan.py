"""Reproducible standard-library conditioning and uniform-offset scan."""
import json
import math
import importlib.util
from pathlib import Path
import sys

_spec = importlib.util.spec_from_file_location("_xy_yaw_scan_model", Path(__file__).with_name("model.py"))
_module = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = _module
_spec.loader.exec_module(_module)
XYYawModel = _module.XYYawModel


def eigenvalues_symmetric3(matrix):
    """Jacobi rotations of a symmetric 3-by-3 matrix; no NumPy dependency."""
    a = [list(row) for row in matrix]
    for _ in range(32):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda pair: abs(a[pair[0]][pair[1]]))
        if abs(a[p][q]) < 1e-15:
            break
        theta = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
        c, s = math.cos(theta), math.sin(theta)
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq
        a[p][q] = a[q][p] = 0.0
        for k in range(3):
            if k not in (p, q):
                akp, akq = a[k][p], a[k][q]
                a[k][p] = a[p][k] = c * akp - s * akq
                a[k][q] = a[q][k] = s * akp + c * akq
    return sorted(a[i][i] for i in range(3))


def normalized_condition(jacobian):
    norm = [math.sqrt(sum(row[j] ** 2 for row in jacobian)) for j in range(3)]
    gram = [[sum(row[i] * row[j] for row in jacobian) / (norm[i] * norm[j])
             for j in range(3)] for i in range(3)]
    eigenvalues = eigenvalues_symmetric3(gram)
    return math.sqrt(eigenvalues[-1] / eigenvalues[0]), math.sqrt(eigenvalues[0])


def scan(subdivisions=60):
    model = XYYawModel()
    edge = 85 / math.sqrt(2)
    worst, minimum, where, count = 0, math.inf, None, 0
    for ix in range(-subdivisions, subdivisions + 1):
        extent = subdivisions - abs(ix)
        for iy in range(-extent, extent + 1):
            x, y = ix * edge / subdivisions, iy * edge / subdivisions
            condition, singular_min = normalized_condition(model.jacobian(x, y))
            count += 1
            if condition > worst:
                worst, where = condition, (x, y)
            minimum = min(minimum, singular_min)

    offsets = []
    for x, y in ((0, 0), (20, 10), (60, 0), (30, 30)):
        for offset in (-4, -2, 2, 4):
            observed = tuple(v + offset for v in model.inverse(x, y, 30))
            row = {"xy_mm": [x, y], "uniform_offset_mm": offset}
            try:
                # Wide tolerance for characterization only; the final column
                # separately shows the firmware's proposed 2 mm gate.
                result = model.forward(observed, seed=(x, y, 30), residual_tol_mm=10)
                residual = max(abs(o - f) for o, f in zip(observed, model.inverse(*result)))
                row.update(xy_bias_mm=math.hypot(result[0] - x, result[1] - y),
                           yaw_bias_deg=result[2] - 30, residual_max_mm=residual,
                           accepted_at_2mm=residual <= 2)
            except ValueError as error:
                row.update(accepted_at_2mm=False, error=str(error))
            offsets.append(row)
    return {"sample_count": count, "diamond_edge_mm": edge,
            "column_normalized_condition_max": worst,
            "condition_max_at_xy_mm": where,
            "column_normalized_singular_value_min": minimum,
            "uniform_offset_cases": offsets}


if __name__ == "__main__":
    print(json.dumps(scan(), indent=2))
