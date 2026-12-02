"""目标源：手动 / 低速往返 / 圆形目标流。纯逻辑，无 Qt。

所有生成点在发送前经 Session 校验（有限性 + 当前设备工作区）；
生成源只负责产出轨迹点，被拒点由 Session 计数并限速上报。
"""

from __future__ import annotations

import math
from typing import Optional

from .models import Pose, WorkspaceLimits


class TargetSource:
    name = ""

    def begin(self, origin: Pose, limits: WorkspaceLimits, now_ms: float) -> None:
        """以当前位置为起点初始化轨迹。"""

    def next(self, now_ms: float, dt_ms: float, limits: WorkspaceLimits) -> Optional[Pose]:
        raise NotImplementedError

    def set_pose(self, pose: Pose) -> None:
        """手动源：更新最新目标点（仅保留最新）。"""

    def stop(self) -> None:
        pass


class ManualSource(TargetSource):
    name = "manual"
    label = "手动"

    def __init__(self):
        self._pose: Optional[Pose] = None

    def begin(self, origin: Pose, limits: WorkspaceLimits, now_ms: float) -> None:
        if origin.valid:
            self._pose = origin

    def next(self, now_ms: float, dt_ms: float, limits: WorkspaceLimits) -> Optional[Pose]:
        return self._pose

    def set_pose(self, pose: Pose) -> None:
        self._pose = pose

    def stop(self) -> None:
        self._pose = None


class SweepSource(TargetSource):
    """低速往返：在 p0 与 p1 之间匀速往返，yaw 固定。"""

    name = "sweep"
    label = "低速往返"

    def __init__(self, speed_mm_s: float = 2.0, max_range_mm: float = 5.0):
        self.speed_mm_s = speed_mm_s
        self.max_range_mm = max_range_mm
        self._p0 = Pose(0, 0, 0)
        self._p1 = Pose(0, 0, 0)
        self._t = 0.0
        self._period = 1.0

    def begin(self, origin: Pose, limits: WorkspaceLimits, now_ms: float) -> None:
        self._p0 = origin
        # 往 +x 方向延伸 max_range，径向夹回工作区
        x1, y1 = limits.clamp_xy(origin.x + self.max_range_mm, origin.y)
        self._p1 = Pose(x=x1, y=y1, yaw=origin.yaw)
        dist = math.hypot(x1 - origin.x, y1 - origin.y)
        if dist <= 1e-6 or self.speed_mm_s <= 0:
            self._period = 1.0
        else:
            self._period = 2.0 * dist / self.speed_mm_s
        self._t = 0.0

    def next(self, now_ms: float, dt_ms: float, limits: WorkspaceLimits) -> Optional[Pose]:
        self._t += dt_ms / 1000.0
        if self._period <= 0:
            return self._p0
        ph = (self._t % self._period) / self._period
        if ph < 0.5:
            u = ph * 2.0            # p0 → p1
        else:
            u = 2.0 * (1.0 - ph)    # p1 → p0
        x = self._p0.x + (self._p1.x - self._p0.x) * u
        y = self._p0.y + (self._p1.y - self._p0.y) * u
        x, y = limits.clamp_xy(x, y)
        return Pose(x=x, y=y, yaw=self._p0.yaw)


class CircleSource(TargetSource):
    """圆形目标流：以工作区中心为圆心、半径随 run_radius 缩放，yaw 固定 0。"""

    name = "circle"
    label = "圆形目标流"

    def __init__(self, radius_frac: float = 0.7, speed_mm_s: float = 2.0):
        self.radius_frac = radius_frac
        self.speed_mm_s = speed_mm_s
        self._center = (0.0, 0.0)
        self._radius = 1.0
        self._angle = 0.0
        self._yaw = 0.0

    def begin(self, origin: Pose, limits: WorkspaceLimits, now_ms: float) -> None:
        r = limits.run_radius_mm * self.radius_frac
        if r <= 0:
            r = 4.0
        # 圆心取 (0,0)，起始角按当前点
        self._radius = r
        self._center = (0.0, 0.0)
        self._angle = math.atan2(origin.y - self._center[1], origin.x - self._center[0])
        self._yaw = 0.0

    def next(self, now_ms: float, dt_ms: float, limits: WorkspaceLimits) -> Optional[Pose]:
        omega = self.speed_mm_s / max(self._radius, 1e-6)
        self._angle += omega * dt_ms / 1000.0
        x = self._center[0] + self._radius * math.cos(self._angle)
        y = self._center[1] + self._radius * math.sin(self._angle)
        x, y = limits.clamp_xy(x, y)
        return Pose(x=x, y=y, yaw=self._yaw)


SOURCES = {"manual": ManualSource, "sweep": SweepSource, "circle": CircleSource}


class TargetRunner:
    """管理当前目标源的生命周期。"""

    def __init__(self):
        self._manual = ManualSource()
        self._source: Optional[TargetSource] = None
        self.active = False
        self.source_name = "manual"

    def set_manual(self, manual: ManualSource) -> None:
        self._manual = manual

    def set_pose(self, pose: Pose) -> None:
        self._manual.set_pose(pose)
        if self._source is self._manual:
            self._source.set_pose(pose)

    def set_source(self, name: str, origin: Pose, limits: WorkspaceLimits,
                   now_ms: float) -> bool:
        if name == "manual":
            src = self._manual
        else:
            cls = SOURCES.get(name)
            if cls is None:
                return False
            src = cls()
        src.begin(origin, limits, now_ms)
        self._source = src
        self.active = True
        self.source_name = name
        return True

    def next(self, now_ms: float, dt_ms: float, limits: WorkspaceLimits) -> Optional[Pose]:
        if not self.active or self._source is None:
            return None
        return self._source.next(now_ms, dt_ms, limits)

    def stop(self) -> None:
        self.active = False
        if self._source is not None and self._source is not self._manual:
            self._source.stop()
