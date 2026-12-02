"""Independent geometry and consistency checks for the agreed ideal model."""
import importlib.util
import json
import math
from pathlib import Path
import random
import unittest

BASE = Path(__file__).resolve().parent


def vector_lengths(x, y, R=68.9, r=8.77, h=95.75, L=144.0):
    z = math.sqrt(L * L - x * x - y * y)
    theta = math.atan2(math.hypot(x, y), z)
    phi = math.atan2(y, x)
    axis = (-math.sin(phi), math.cos(phi), 0.0)
    center = (x, y, z)
    out = []
    for alpha in (0, math.pi / 2, math.pi, 3 * math.pi / 2):
        e = (math.cos(alpha), math.sin(alpha), 0.0)
        dot = sum(axis[j] * e[j] for j in range(3))
        cross = (0.0, 0.0, axis[0] * e[1] - axis[1] * e[0])
        rotated = tuple(e[j] * math.cos(theta) + cross[j] * math.sin(theta)
                        + axis[j] * dot * (1 - math.cos(theta)) for j in range(3))
        B = tuple(center[j] + r * rotated[j] for j in range(3))
        A = (R * math.cos(alpha), R * math.sin(alpha), h)
        out.append(math.dist(A, B))
    return tuple(out)


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('model'), 'model.py has not been implemented')
        from model import CableSphereModel
        self.model = CableSphereModel()

    def test_zero_pose(self):
        expected = math.hypot(68.9 - 8.77, 144 - 95.75)
        for length in self.model.inverse(0, 0):
            self.assertAlmostEqual(length, expected, places=11)

    def test_below_base_geometry_matches_independent_vectors(self):
        from model import CableSphereModel
        m=CableSphereModel(R=68.9,r=16,h=95.75,L=89)
        self.assertAlmostEqual(m.rho_max,51.9832431366,places=8)
        for ir in range(11):
            for a in range(24):
                rho=m.rho_max*ir/10*0.9999
                x,y=rho*math.cos(a*math.pi/12),rho*math.sin(a*math.pi/12)
                lengths=m.inverse(x,y)
                direct=vector_lengths(x,y,R=m.R,r=m.r,h=m.h,L=m.L)
                self.assertLess(max(abs(u-v) for u,v in zip(lengths,direct)),1e-9)
                self.assertLess(math.dist(m.forward(lengths),m.center(x,y)),1e-9)
                self.assertLess(m.L*math.cos(math.asin(rho/m.L))+m.r*rho/m.L,m.h)

    def test_below_plane_boundary_and_invalid_geometry(self):
        from model import CableSphereModel
        m=CableSphereModel(R=68.9,r=16,h=89.5,L=89)
        self.assertAlmostEqual(math.degrees(m.theta_max),1.9814522562,places=8)
        self.assertAlmostEqual(m.L*math.cos(m.theta_max)+m.r*math.sin(m.theta_max),m.h,places=10)
        with self.assertRaises(ValueError): m.inverse(m.rho_max+0.01,0)
        tangent=CableSphereModel(R=68.9,r=16,h=math.hypot(89,16),L=89)
        self.assertGreater(tangent.rho_max,40)
        for kwargs in ({'L':95.75},{'L':math.inf},{'h':math.nan}, {'R':60,'r':15,'h':400,'L':100}):
            with self.assertRaises(ValueError): CableSphereModel(**kwargs)

    def test_geometry_roundtrip_and_jacobian(self):
        rng = random.Random(20261113)
        worst_geometry = worst_roundtrip = worst_jacobian = 0.0
        for _ in range(1000):
            rho = self.model.rho_max * math.sqrt(rng.random()) * 0.999
            phi = rng.uniform(-math.pi, math.pi)
            x, y = rho * math.cos(phi), rho * math.sin(phi)
            actual = self.model.inverse(x, y)
            direct = vector_lengths(x, y)
            worst_geometry = max(worst_geometry, max(abs(a-b) for a,b in zip(actual,direct)))
            recovered = self.model.forward(actual)
            worst_roundtrip = max(worst_roundtrip, math.dist(recovered,self.model.center(x,y)))
            J = self.model.jacobian(x, y)
            eps = 1e-4
            for axis in range(2):
                p, m = [x,y], [x,y]
                p[axis] += eps
                m[axis] -= eps
                lp, lm = self.model.inverse(*p), self.model.inverse(*m)
                for i in range(4):
                    diff = abs((lp[i]-lm[i])/(2*eps)-J[i][axis])
                    worst_jacobian = max(worst_jacobian, diff)
            A, B = self.model.attachments(x,y)
            for i in range(4):
                self.assertAlmostEqual(math.dist(A[i],B[i]), actual[i], places=10)
        self.assertLess(worst_geometry, 1e-9)
        self.assertLess(worst_roundtrip, 1e-9)
        self.assertLess(worst_jacobian, 1e-7)
        RESULTS.update(random_samples=1000,max_geometry_error_mm=worst_geometry,
                       max_roundtrip_error_mm=worst_roundtrip,max_jacobian_error=worst_jacobian)

    def test_workspace_boundary_and_projection(self):
        m = self.model
        rho = m.rho_max
        z = m.center(rho,0)[2]
        self.assertAlmostEqual(rho + m.r*z/m.L, m.R, places=10)
        for theta in (0, m.theta_max/3, m.theta_max):
            for phi in (0, 0.3, 1.2, 2.7):
                x,y=m.L*math.sin(theta)*math.cos(phi),m.L*math.sin(theta)*math.sin(phi)
                C=m.center(x,y); Q=m.rotation(x,y)
                sampled=[]
                for j in range(1440):
                    alpha=2*math.pi*j/1440
                    bx=C[0]+m.r*(Q[0][0]*math.cos(alpha)+Q[0][1]*math.sin(alpha))
                    by=C[1]+m.r*(Q[1][0]*math.cos(alpha)+Q[1][1]*math.sin(alpha))
                    sampled.append(math.hypot(bx,by))
                exact=m.L*math.sin(theta)+m.r*math.cos(theta)
                self.assertLess(abs(max(sampled)-exact),3e-5)
        with self.assertRaises(ValueError): m.inverse(rho+0.01,0)
        RESULTS.update(theta_max_deg=math.degrees(m.theta_max),rho_max_mm=rho,z_min_mm=z)

    def test_invalid_or_incompatible_lengths(self):
        for lengths in ((0,1,2,3),(1,2,3),(float('nan'),1,2,3),(100,100,100,100)):
            with self.assertRaises(ValueError): self.model.forward(lengths)
        lengths=list(self.model.inverse(20,10)); lengths[0]+=0.01
        with self.assertRaises(ValueError): self.model.forward(lengths)

    def test_kinematic_rank_and_zero_load_tension_counterexample(self):
        m=self.model
        theta=m.theta_max
        x=y=m.L*math.sin(theta)/math.sqrt(2)
        lengths=m.inverse(x,y); J=m.jacobian(x,y)
        # The squared-length difference derivatives are exactly 4*k*I.
        for j in range(2):
            self.assertAlmostEqual(2*lengths[2]*J[2][j]-2*lengths[0]*J[0][j],4*m.k if j==0 else 0,places=9)
            self.assertAlmostEqual(2*lengths[3]*J[3][j]-2*lengths[1]*J[1][j],4*m.k if j==1 else 0,places=9)
        radial=[(row[0]+row[1])/math.sqrt(2) for row in J]
        self.assertTrue(all(value>0 for value in radial))
        RESULTS.update(diagonal_boundary_radial_length_derivatives=radial,
                       diagonal_zero_load_pretension_limit_deg=math.degrees(math.atan(math.sqrt(2)*m.k*m.L/(2*m.h*m.L+m.R*m.r))))


RESULTS = {}
if __name__ == '__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(ModelTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    if result.wasSuccessful():
        from model import CableSphereModel
        m=CableSphereModel()
        RESULTS.update(tests_run=result.testsRun,passed=True,
                       zero_lengths_mm=m.inverse(0,0),
                       example_center_mm=m.center(20,10),example_lengths_mm=m.inverse(20,10),
                       boundary_axis_lengths_mm=m.inverse(m.rho_max,0),
                       ring_lowest_height_mm=math.sqrt(m.L*m.L+m.r*m.r-m.R*m.R))
        (BASE/'验证结果.json').write_text(json.dumps(RESULTS,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    raise SystemExit(0 if result.wasSuccessful() else 1)
