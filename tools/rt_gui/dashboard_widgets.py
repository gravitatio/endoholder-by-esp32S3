"""Compact, read-only telemetry widgets for the main console."""
from __future__ import annotations

import math
from collections import deque

import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
from .models import now_ms

COLORS = ("#5aa0ff", "#36d399", "#ffbd69", "#c99aff")
HISTORY_S = 60.0
DISPLAY_STALE_MS = 500.0


def _load_thresholds(params):
    if params is None:
        return {"load_low": 50, "load_target": 60, "load_high": 70, "load_pause": 180}
    return {"load_low": params.get("tension_low", params.get("load_low", 20)),
            "load_target": params.get("load_target", 60),
            "load_high": params.get("tension_high", params.get("load_high", 180)),
            "load_pause": params.get("load_high", 180)}


class MotorTable(QtWidgets.QTableWidget):
    def __init__(self, parent=None):
        super().__init__(4, 5, parent)
        self._feedback_snapshot = None
        self.setHorizontalHeaderLabels(["电机", "目标位置", "实时位置", "Load", "反馈年龄"])
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.setFocusPolicy(QtCore.Qt.NoFocus)
        self.verticalHeader().hide()
        self.verticalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.horizontalHeader().setMinimumSectionSize(65)
        self.setMinimumHeight(190)
        self.setShowGrid(False)
        self.setAlternatingRowColors(True)
        self.setToolTip("位置单位：舵机计数；Load：原始负载幅值（0.1% PWM）。\n反馈年龄为设备采样年龄加主机等待时间的近似值；灰色表示过期。\n悬停各行可查看电压、温度和状态位。")
        for row in range(4):
            for col in range(5):
                item = QtWidgets.QTableWidgetItem(f"ID {row + 1}" if col == 0 else "—")
                item.setTextAlignment(QtCore.Qt.AlignCenter)
                self.setItem(row, col, item)

    def refresh(self, state) -> None:
        snap = state.snapshot
        previous = self._feedback_snapshot
        if (snap is None or not (state.connected or state.view_only)
                or (previous and (snap.boot != previous.boot or snap.host_time_ms < previous.host_time_ms))):
            self._feedback_snapshot = None
        if snap and snap.cable and (state.connected or state.view_only):
            self._feedback_snapshot = snap
        # Preserve the last complete CABLE for display while the next STATE is
        # awaiting its partner. Never attach it to the newer model snapshot.
        received = self._feedback_snapshot
        c = received.cable if received else None
        view_time = snap.host_time_ms if snap and state.view_only else now_ms()
        elapsed = max(0.0, view_time - received.host_time_ms) if received else 0.0
        live = (state.connected or state.view_only) and not state.stale and elapsed <= DISPLAY_STALE_MS
        limits = _load_thresholds(state.params)
        low, high = limits["load_low"], limits["load_high"]
        for row in range(4):
            fresh = bool(c and c.fresh(row) and live)
            values = [f"ID {row + 1}", "—", "—", "—", "—"]
            tip = "尚无反馈"
            if c:
                age = c.age_of(row)
                if age is not None:
                    age += int(elapsed)
                values[1:] = [str(c.goal[row]), str(c.p[row]), str(c.load[row]),
                              "—" if age is None else f"{age} ms"]
                if not fresh:
                    values[4] += " · 过期"
                tip = (f"ID {row + 1} · 电压 {c.voltage[row] / 10:.2f} V · "
                       f"温度 {c.temp[row]:.1f} °C · 状态 0x{c.status[row]:04X}")
            for col, value in enumerate(values):
                item = self.item(row, col)
                if item.text() != value:
                    item.setText(value)
                color = "#8a9098" if not fresh else COLORS[row] if col == 0 else "#e4edf5"
                if fresh and col == 3 and not low <= c.load[row] <= high:
                    color = "#ffbd69"
                brush = QtGui.QBrush(QtGui.QColor(color))
                if item.foreground() != brush:
                    item.setForeground(brush)
                item.setToolTip(tip)


class YawIndicator(QtWidgets.QWidget):
    """Signed yaw scale with a zero tick and an actual-pose marker."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = None
        self.limit = 30.0
        self.setMinimumHeight(30)

    def set_value(self, value, limit):
        if (value, limit) != (self.value, self.limit):
            self.value, self.limit = value, max(0.0, limit)
            self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        left, right, y = 16.0, self.width() - 16.0, 9.0
        middle = (left + right) / 2
        p.setPen(QtGui.QPen(QtGui.QColor("#4d5966"), 4))
        p.drawLine(QtCore.QPointF(left, y), QtCore.QPointF(right, y))
        p.setPen(QtGui.QPen(QtGui.QColor("#97a5b3"), 1))
        p.drawLine(QtCore.QPointF(middle, y - 5), QtCore.QPointF(middle, y + 5))
        if self.value is not None and math.isfinite(self.value):
            ratio = max(-1, min(1, self.value / max(self.limit, 0.01)))
            x = middle + ratio * (right - left) / 2
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor("#36d399"))
            p.drawEllipse(QtCore.QPointF(x, y), 5, 5)
        p.setPen(QtGui.QColor("#97a5b3"))
        p.drawText(QtCore.QRectF(0, 15, 70, 15), QtCore.Qt.AlignLeft, f"−{self.limit:g}°")
        p.drawText(QtCore.QRectF(middle - 20, 15, 40, 15), QtCore.Qt.AlignCenter, "0°")
        p.drawText(QtCore.QRectF(self.width() - 70, 15, 70, 15), QtCore.Qt.AlignRight, f"+{self.limit:g}°")


class _History:
    def __init__(self):
        self.t = deque(maxlen=2000)
        self.v = deque(maxlen=2000)

    def add(self, t, value):
        self.t.append(t)
        self.v.append(value)

    def arrays(self, now, origin):
        ts, vs, previous = [], [], None
        for t, value in zip(self.t, self.v):
            if t < now - HISTORY_S * 1000:
                continue
            if previous is not None and t - previous > 1500:
                ts.append((t - origin) / 1000)
                vs.append(float("nan"))
            ts.append((t - origin) / 1000)
            vs.append(value)
            previous = t
        return ts, vs


class LoadChart(pg.PlotWidget):
    def __init__(self, parent=None):
        super().__init__(parent=parent)
        self.setBackground("#101418")
        self.showGrid(x=True, y=True, alpha=0.15)
        self.setLabel("bottom", "时间", units="s")
        self.setLabel("left", "Load · 滤波幅值")
        self.addLegend(offset=(12, 8))
        self.setMinimumHeight(160)
        self.setMouseEnabled(x=False, y=False)
        self.setMenuEnabled(False)
        self.hideButtons()
        self.load_curves = [self.plot([], [], name=f"ID {i + 1}",
            pen=pg.mkPen(color, width=2), connect="finite") for i, color in enumerate(COLORS)]
        self.threshold_lines = {}
        label_positions = {"load_low": 0.25, "load_target": 0.5,
                           "load_high": 0.8, "load_pause": 0.75}
        for key, label, value in (("load_low", "收紧", 50), ("load_target", "目标", 60),
                                  ("load_high", "放松", 70), ("load_pause", "高载暂停", 180)):
            line = pg.InfiniteLine(value, angle=0, movable=False,
                pen=pg.mkPen("#657485", style=QtCore.Qt.DashLine),
                label=f"{label} {{value:.0f}}",
                labelOpts={"position": label_positions[key], "color": "#97a5b3"})
            self.addItem(line)
            self.threshold_lines[key] = line
        self._load_bufs = [_History() for _ in range(4)]
        self._last_key = None
        self._origin = None
        self.setXRange(0, HISTORY_S, padding=0)
        self.setYRange(-5, 207, padding=0.05)

    def refresh(self, state):
        limits = _load_thresholds(state.params)
        for key, value in limits.items():
            self.threshold_lines[key].setValue(value)
        self.threshold_lines["load_pause"].setVisible(
            state.params is None or state.params.get("tension_high") is not None)
        snap = state.snapshot
        if snap is None:
            self._last_key = self._origin = None
            self._load_bufs = [_History() for _ in range(4)]
            for curve in self.load_curves:
                curve.setData([], [])
            return
        if not snap.cable:
            return
        key = (snap.boot, snap.cable.sample_id, snap.host_time_ms)
        if key == self._last_key:
            return
        if self._last_key and (key[0] != self._last_key[0] or key[2] < self._last_key[2]):
            self._origin = None
            self._load_bufs = [_History() for _ in range(4)]
        self._last_key = key
        if self._origin is None:
            self._origin = snap.host_time_ms
        for i, curve in enumerate(self.load_curves):
            value = snap.cable.load_filtered[i] if snap.cable.fresh(i) else float("nan")
            self._load_bufs[i].add(snap.host_time_ms, value)
            curve.setData(*self._load_bufs[i].arrays(snap.host_time_ms, self._origin))
        right = max(HISTORY_S, (snap.host_time_ms - self._origin) / 1000)
        self.setXRange(right - HISTORY_S, right, padding=0)
        # Show small changes around 60 while still including any overload peaks.
        high = limits["load_pause"]
        peak = max((v for buf in self._load_bufs for t, v in zip(buf.t, buf.v)
                    if t >= snap.host_time_ms - HISTORY_S * 1000 and math.isfinite(v)), default=0)
        self.setYRange(-5, max(120, high * 1.15, peak * 1.1), padding=0)
