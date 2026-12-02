import importlib.util
import math
from pathlib import Path
import sys
import unittest


MODEL_PATH = Path(__file__).with_name("model.py")
spec = importlib.util.spec_from_file_location("xy_yaw_reference", MODEL_PATH)
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
XYYawModel = module.XYYawModel


class ModelTests(unittest.TestCase):
    def test_below_base_yaw_grid_and_logged_lengths(self):
        geometry=module.CableSphereModel(R=68.9,r=16,h=95.75,L=89)
        model=XYYawModel(geometry)
        for ir in range(7):
            for a in range(16):
                rho=geometry.rho_max*ir/6*0.999
                x,y=rho*math.cos(a*math.pi/8),rho*math.sin(a*math.pi/8)
                for yaw in (-540,-270,0,270,540):
                    pose=(x,y,yaw)
                    actual=model.forward(model.inverse(*pose))
                    self.assertLess(max(abs(u-v) for u,v in zip(actual,pose)),1e-6)
        reference=(2190,2105,2820,2072)
        positions=(2319,2230,2948,2202)
        k=4096/(2*math.pi*9)
        lengths=tuple(l-(p-r)/k for l,p,r in zip(geometry.inverse(0,0),positions,reference))
        pose=model.forward(lengths,residual_tol_mm=2)
        residual=max(abs(u-v) for u,v in zip(lengths,model.inverse(*pose)))
        self.assertLess(residual,2)
        self.assertLess(math.hypot(*pose[:2]),0.1)
        print('below-base logged estimate:',pose,'max residual mm:',residual)

    def test_positive_yaw_shortens_13_and_lengthens_24(self):
        model = XYYawModel()
        base = model.geometry.inverse(0, 0)
        expected = tuple(v + s * 7 * math.pi / 2 for v, s in zip(base, (-1, 1, -1, 1)))
        for actual, target in zip(model.inverse(0, 0, 90), expected):
            self.assertAlmostEqual(actual, target, places=12)

    def test_negative_effective_lengths_and_unwrapped_yaw(self):
        model = XYYawModel()
        self.assertLess(model.inverse(60, 0, 270)[0], 0)
        for pose in ((60, 0, 270), (20, -10, 540), (-30, 12, -1080)):
            actual = model.forward(model.inverse(*pose))
            self.assertIsNotNone(actual)
            for a, b in zip(actual, pose):
                self.assertAlmostEqual(a, b, places=7)
        before = model.inverse(10, 5, -270)
        after = model.inverse(10, 5, 270)
        for a, b, sign in zip(before, after, model.signs):
            self.assertAlmostEqual(b - a, sign * 7 * 3 * math.pi, places=12)

    def test_diamond_roundtrips(self):
        model = XYYawModel()
        edge = 85 / math.sqrt(2)
        for ix in range(-12, 13):
            extent = 12 - abs(ix)
            for iy in range(-extent, extent + 1):
                for angle in (-1080, -540, -270, -30, 0, 45, 270, 540, 1080):
                    pose = (ix * edge / 12, iy * edge / 12, angle)
                    for seed in ((0, 0, 0), (40, -20, 1000)):
                        actual = model.forward(model.inverse(*pose), seed=seed)
                        self.assertIsNotNone(actual)
                        for a, b in zip(actual, pose):
                            self.assertAlmostEqual(a, b, places=7)

    def test_quantized_counts(self):
        model = XYYawModel()
        counts_per_mm = 4096 / (2 * math.pi * 9)
        reference = model.geometry.inverse(20, 10)
        worst_xy = worst_yaw = 0
        for ix in range(-6, 7):
            for iy in range(-6, 7):
                if abs(ix) + abs(iy) > 6:
                    continue
                for angle in (-540, -270, -5, 0, 90, 270, 540):
                    pose = (ix * 10, iy * 10, angle)
                    observed = tuple(base + round((value - base) * counts_per_mm) / counts_per_mm
                                     for base, value in zip(reference, model.inverse(*pose)))
                    actual = model.forward(observed, residual_tol_mm=0.008)
                    self.assertIsNotNone(actual)
                    worst_xy = max(worst_xy, math.hypot(actual[0] - pose[0], actual[1] - pose[1]))
                    worst_yaw = max(worst_yaw, abs(actual[2] - angle))
        print(f"quantized worst XY={worst_xy:.9g} mm, yaw={worst_yaw:.9g} deg")
        self.assertLess(worst_xy, 0.02)
        self.assertLess(worst_yaw, 0.07)

    def test_rejects_invalid_and_common_mode_errors(self):
        model = XYYawModel()
        base = model.inverse(0, 0, 0)
        for observed in ((), (1, 2, 3), (1, 2, 3, 4, 5), (math.nan, 1, 2, 3),
                         (1, 2, math.inf, 4), tuple(v + 4 for v in base)):
            with self.assertRaises(ValueError):
                model.forward(observed, residual_tol_mm=2)
        for tolerance in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                model.forward(base, residual_tol_mm=tolerance)
        for seed in ((0, 0), (0, 0, math.nan), (100, 0, 0)):
            with self.assertRaises(ValueError):
                model.forward(base, seed=seed)
        for pose in ((math.nan, 0, 0), (0, math.inf, 0), (0, 0, math.nan), (100, 0, 0)):
            with self.assertRaises(ValueError):
                model.inverse(*pose)

    def test_jacobian_matches_finite_differences(self):
        model = XYYawModel()
        for pose in ((0, 0, 0), (20, 10, 90), (-50, 5, -540), (0, 60, 1080)):
            jac = model.jacobian(*pose)
            for j in range(3):
                plus, minus = list(pose), list(pose)
                plus[j] += 1e-3
                minus[j] -= 1e-3
                for row, a, b in zip(jac, model.inverse(*plus), model.inverse(*minus)):
                    self.assertAlmostEqual(row[j], (a - b) / 2e-3, places=8)

    def test_start_origin_is_an_offset_not_an_angle_wrap(self):
        model = XYYawModel()
        origin = 430.0
        for requested in (-270, 0, 270):
            recovered = model.forward(model.inverse(20, 10, origin + requested), seed=(20, 10, origin))
            self.assertAlmostEqual(recovered[2] - origin, requested, places=8)

    def test_finite_noise_reaches_least_squares_stationary_point(self):
        model = XYYawModel()
        for pose, offset in (((20, 10, 30), 4), ((60, 0, 30), -2)):
            observed = tuple(v + offset for v in model.inverse(*pose))
            recovered = model.forward(observed, seed=pose, residual_tol_mm=10)
            residual = tuple(f - o for f, o in zip(model.inverse(*recovered), observed))
            jac = model.jacobian(*recovered)
            for j in range(3):
                self.assertLess(abs(sum(row[j] * r for row, r in zip(jac, residual))), 5e-6)

    def test_normalized_conditioning_scan(self):
        spec = importlib.util.spec_from_file_location("xy_yaw_scan", Path(__file__).with_name("scan.py"))
        scanner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(scanner)
        report = scanner.scan()
        self.assertEqual(report["sample_count"], 7321)
        self.assertLess(report["column_normalized_condition_max"], 1.34)
        self.assertGreater(report["column_normalized_singular_value_min"], 0.85)
        self.assertTrue(all(not row["accepted_at_2mm"] for row in report["uniform_offset_cases"]
                            if abs(row["uniform_offset_mm"]) == 4))


if __name__ == "__main__":
    unittest.main()
