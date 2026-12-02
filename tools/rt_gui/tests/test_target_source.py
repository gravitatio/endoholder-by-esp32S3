"""目标源：手动 / 往返 / 圆形。纯逻辑。"""
from __future__ import annotations

import math

from rt_gui.models import Pose, WorkspaceLimits
from rt_gui.target_source import (CircleSource, SweepSource, TargetRunner,
                                  SOURCES)


class TestManual:
    def test_runner_manual_passthrough(self):
        r = TargetRunner()
        w = WorkspaceLimits()
        assert r.set_source("manual", Pose(0, 0, 0), w, 0.0)
        r.set_pose(Pose(1.0, 2.0, 3.0))
        p = r.next(1000.0, 50.0, w)
        assert p is not None and (p.x, p.y, p.yaw) == (1.0, 2.0, 3.0)
        r.stop()
        assert r.next(1000.0, 50.0, w) is None


class TestSweep:
    def test_back_and_forth_bounded(self):
        w = WorkspaceLimits(run_radius_mm=10, run_yaw_limit_deg=30)
        src = SweepSource(speed_mm_s=2.0, max_range_mm=5.0)
        src.begin(Pose(0, 0, 0), w, 0.0)
        seen = []
        for i in range(60):
            p = src.next(i * 100.0, 100.0, w)
            assert p is not None
            assert w.contains(p.x, p.y, p.yaw)   # 所有点都在工作区内
            seen.append(p.x)
        assert max(seen) > 4.5                   # 到达远端
        assert min(seen) >= -0.01                # 不越过起点
        # 折返：后半段 x 回落
        assert seen[-1] < max(seen)

    def test_clamped_endpoint(self):
        w = WorkspaceLimits(run_radius_mm=3, run_yaw_limit_deg=30)
        src = SweepSource(speed_mm_s=2.0, max_range_mm=5.0)
        src.begin(Pose(0, 0, 0), w, 0.0)
        p = src.next(0.0, 10.0, w)
        assert abs(math.hypot(p.x, p.y)) <= 3.0 + 1e-6


class TestCircle:
    def test_radius_and_bounds(self):
        w = WorkspaceLimits(run_radius_mm=10, run_yaw_limit_deg=30)
        src = CircleSource(radius_frac=0.7, speed_mm_s=2.0)
        src.begin(Pose(10, 0, 0), w, 0.0)
        for i in range(40):
            p = src.next(i * 100.0, 100.0, w)
            r = math.hypot(p.x, p.y)
            assert abs(r - 7.0) < 1e-6
            assert w.contains(p.x, p.y, p.yaw)
            assert p.yaw == 0.0


class TestRegistry:
    def test_names(self):
        assert set(SOURCES) == {"manual", "sweep", "circle"}
