"""Original XY cable geometry plus continuous signed yaw winding.

Units are mm and degrees. Effective lengths may be negative; they represent
an encoder reference convention, not physical straight cable spans.
"""
import importlib.util
import math
from pathlib import Path
import sys


_spec = importlib.util.spec_from_file_location(
    "_xy_yaw_original_geometry",
    Path(__file__).resolve().parents[1] / "ideal_cable_model" / "model.py",
)
_original = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = _original
_spec.loader.exec_module(_original)
CableSphereModel = _original.CableSphereModel


class XYYawModel:
    signs = (-1.0, 1.0, -1.0, 1.0)

    def __init__(self, geometry=None, radius=7.0):
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError("Yaw radius must be positive and finite")
        self.geometry = geometry if geometry is not None else CableSphereModel()
        self.radius = radius

    def inverse(self, x, y, yaw_deg):
        if not math.isfinite(yaw_deg):
            raise ValueError("Yaw must be finite")
        displacement = self.radius * math.radians(yaw_deg)
        result = tuple(v + s * displacement for v, s in zip(self.geometry.inverse(x, y), self.signs))
        if not all(math.isfinite(v) for v in result):
            raise ValueError("Effective lengths must be finite")
        return result

    def jacobian(self, x, y, yaw_deg=0.0):
        """4-by-3 derivative with columns in mm/mm, mm/mm, mm/degree."""
        if not math.isfinite(yaw_deg):
            raise ValueError("Yaw must be finite")
        return tuple((row[0], row[1], s * self.radius * math.pi / 180)
                     for row, s in zip(self.geometry.jacobian(x, y), self.signs))

    def forward(self, observed, seed=(0.0, 0.0, 0.0), residual_tol_mm=1e-7):
        """Fit three DOF, rejecting nonconvergence or excessive cable residual.

        Yaw displacement is eliminated analytically; only XY needs iteration.
        A finite yaw seed is accepted for API symmetry but does not constrain
        the estimated unwrapped angle. There is no common-mode fit parameter.
        """
        observed, seed = tuple(observed), tuple(seed)
        if len(observed) != 4 or not all(math.isfinite(v) for v in observed):
            raise ValueError("Exactly four finite effective lengths are required")
        if len(seed) != 3 or not all(math.isfinite(v) for v in seed):
            raise ValueError("Seed must contain finite x, y, yaw")
        if not math.isfinite(residual_tol_mm) or residual_tol_mm <= 0:
            raise ValueError("Residual tolerance must be positive and finite")
        x, y = seed[:2]
        self.geometry.center(x, y)

        def evaluate(cx, cy):
            lengths = self.geometry.inverse(cx, cy)
            displacement = sum(s * (o - f) for s, o, f in zip(self.signs, observed, lengths)) / 4
            residual = tuple(f + s * displacement - o for f, s, o in zip(lengths, self.signs, observed))
            return sum(r * r for r in residual), residual, displacement

        cost, residual, displacement = evaluate(x, y)
        for _ in range(48):
            original = self.geometry.jacobian(x, y)
            yaw_jac = tuple(sum(s * row[j] for s, row in zip(self.signs, original)) / 4 for j in (0, 1))
            jac = tuple(tuple(row[j] - s * yaw_jac[j] for j in (0, 1))
                        for s, row in zip(self.signs, original))
            a = sum(row[0] ** 2 for row in jac)
            b = sum(row[0] * row[1] for row in jac)
            c = sum(row[1] ** 2 for row in jac)
            gx = sum(row[0] * r for row, r in zip(jac, residual))
            gy = sum(row[1] * r for row, r in zip(jac, residual))
            determinant = a * c - b * b
            if not (a > 1e-8 and c > 1e-8 and determinant > 1e-6 * a * c):
                raise ValueError("Ill-conditioned XY+yaw Jacobian")
            dx, dy = (b * gy - c * gx) / determinant, (b * gx - a * gy) / determinant
            step = math.hypot(dx, dy)
            if step <= 1e-9:
                result = (x, y, math.degrees(displacement / self.radius))
                if max(abs(o - f) for o, f in zip(observed, self.inverse(*result))) > residual_tol_mm:
                    raise ValueError("Excessive effective-length residual")
                return result
            scale = min(1.0, 20 / step)
            for _ in range(20):
                nx, ny = x + scale * dx, y + scale * dy
                try:
                    candidate = evaluate(nx, ny)
                except ValueError:
                    candidate = (math.inf, (), 0)
                if candidate[0] < cost:
                    x, y = nx, ny
                    cost, residual, displacement = candidate
                    break
                scale *= 0.5
            else:
                # At a nonzero-residual minimum, objective subtraction loses
                # the improvement of sub-nanometre coordinate steps.
                if step <= 1e-6:
                    result = (x, y, math.degrees(displacement / self.radius))
                    if max(abs(o - f) for o, f in zip(observed, self.inverse(*result))) <= residual_tol_mm:
                        return result
                raise ValueError("XY+yaw least squares did not converge")
        raise ValueError("XY+yaw least squares iteration limit")
