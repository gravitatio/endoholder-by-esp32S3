"""张紧监视面板：四路卡片 + Load/alpha/补偿曲线（阈值随设备参数同步）+ 标定结果表。"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets

from .models import AppState, Calibration, State, now_ms

HISTORY_S = 60.0
_CABLE_NAMES = ["线缆 1", "线缆 2", "线缆 3", "线缆 4"]


class _Buf:
    def __init__(self, cap: int = 2000):
        self.t: List[float] = []
        self.v: List[float] = []
        self.cap = cap

    def add(self, t: float, v: float) -> None:
        self.t.append(t)
        self.v.append(v)
        if len(self.t) > self.cap:
            self.t.pop(0)
            self.v.pop(0)

    def arrays(self, now: float, origin: float) -> Tuple[List[float], List[float]]:
        cutoff = now - HISTORY_S * 1000.0
        ts, vs = [], []
        prev = None
        for t, v in zip(self.t, self.v):
            if t < cutoff:
                continue
            if prev is not None and t - prev > 1500.0:
                ts.append(float("nan"))
                vs.append(float("nan"))
            ts.append((t - origin) / 1000.0)
            vs.append(v)
            prev = t
        return ts, vs


class CableCard(QtWidgets.QGroupBox):
    def __init__(self, idx: int, parent=None):
        super().__init__(f"{_CABLE_NAMES[idx]}（ID {idx + 1}）", parent)
        self.idx = idx
        grid = QtWidgets.QGridLayout(self)
        self.load_lbl = QtWidgets.QLabel("—")
        self.load_lbl.setObjectName("loadValue")
        self.load_bar = QtWidgets.QProgressBar()
        self.load_bar.setRange(0, 1000)
        self.load_bar.setFormat("%v")
        self.filtered_lbl = QtWidgets.QLabel("—")
        self.pos_lbl = QtWidgets.QLabel("—")
        self.speed_lbl = QtWidgets.QLabel("—")
        self.age_lbl = QtWidgets.QLabel("—")
        self.alpha_lbl = QtWidgets.QLabel("—")
        self.c_lbl = QtWidgets.QLabel("—")
        self.c0_lbl = QtWidgets.QLabel("—")
        self.learn_lbl = QtWidgets.QLabel("—")
        self.volt_lbl = QtWidgets.QLabel("—")
        self.temp_lbl = QtWidgets.QLabel("—")
        self.stat_lbl = QtWidgets.QLabel("—")
        rows = [
            ("有符号 Load", self.load_lbl),
            ("滤波幅值", self.filtered_lbl),
            ("计数/目标", self.pos_lbl),
            ("速度", self.speed_lbl),
            ("反馈年龄", self.age_lbl),
            ("c0 (mm)", self.c0_lbl),
            ("当前 c (mm)", self.c_lbl),
            ("alpha", self.alpha_lbl),
            ("学习状态", self.learn_lbl),
            ("电压 (V)", self.volt_lbl),
            ("温度 (°C)", self.temp_lbl),
            ("状态位", self.stat_lbl),
        ]
        for r, (name, lbl) in enumerate(rows):
            grid.addWidget(QtWidgets.QLabel(name), r, 0)
            grid.addWidget(lbl, r, 1)
        grid.addWidget(self.load_bar, 1, 0, 1, 2)
        self._age_raw: Optional[str] = None

    def update_card(self, snap, cal: Optional[Calibration], params) -> None:
        c = snap.cable if snap else None
        if c is None:
            return
        fresh = bool(c.fresh_mask & (1 << self.idx))
        self.setEnabled(fresh)  # 反馈无效：灰显但保留最后值
        if fresh:
            self.load_lbl.setText(f"{c.signed_load[self.idx]:+d}")
            self.load_bar.setValue(int(min(c.load[self.idx], self.load_bar.maximum())))
            self.filtered_lbl.setText(f"{c.load_filtered[self.idx]:.2f}")
            self.pos_lbl.setText(f"{c.p[self.idx]} / {c.goal[self.idx]}")
            self.speed_lbl.setText(f"{c.speed[self.idx]}")
            self.age_lbl.setText(f"{c.age_ms[self.idx]} ms")
            self.alpha_lbl.setText(f"{c.alpha[self.idx]:.4f}")
            self.c_lbl.setText(f"{c.comp_mm[self.idx]:.3f} mm")
            self.learn_lbl.setText(
                f"{c.learn_state[self.idx]}"
                + ("" if c.learn_allowed[self.idx] else f"（冻结：{c.freeze_reason[self.idx]}）"))
            self.volt_lbl.setText(f"{c.voltage[self.idx] / 10:.2f}")
            self.temp_lbl.setText(f"{c.temp[self.idx]:.1f}")
            self.stat_lbl.setText(f"0x{c.status[self.idx]:04X}"
                                  + (" ⚠ 报警" if c.status[self.idx] else ""))
        c0 = cal.get(self.idx + 1) if cal else None
        self.c0_lbl.setText(f"{c0.c0_mm:.3f}" if c0 and c0.c0_mm is not None else "未标定")


class TensionPanel(QtWidgets.QWidget):
    """依赖 ctrl 鸭子类型：changed Signal；数据全部来自 AppState。"""

    def __init__(self, state: AppState, ctrl, parent=None):
        super().__init__(parent)
        self.state = state
        self.ctrl = ctrl
        self._load_bufs = [_Buf() for _ in range(4)]
        self._alpha_bufs = [_Buf() for _ in range(4)]
        self._comp_bufs = [_Buf() for _ in range(4)]
        self._cal_history: Dict[int, List] = {}   # rev -> axis rows
        self._last_cable = None
        self._time_origin: Optional[float] = None

        root = QtWidgets.QVBoxLayout(self)

        # 四路卡片
        cards_row = QtWidgets.QHBoxLayout()
        self.cards = [CableCard(i) for i in range(4)]
        for c in self.cards:
            cards_row.addWidget(c)
        root.addLayout(cards_row)

        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        root.addWidget(split, 1)

        # Load 曲线
        load_box = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(load_box)
        lv.setContentsMargins(0, 0, 0, 0)
        lrow = QtWidgets.QHBoxLayout()
        self.load_title = QtWidgets.QLabel("Load（0.1% PWM）")
        lrow.addWidget(self.load_title)
        self.load_checks = []
        self.load_curves = []
        self.over_curves = []
        for i in range(4):
            chk = QtWidgets.QCheckBox(_CABLE_NAMES[i])
            chk.setChecked(i < 4)
            chk.toggled.connect(lambda on, i=i: self._toggle_curve(i, on))
            self.load_checks.append(chk)
            lrow.addWidget(chk)
        lrow.addStretch(1)
        lv.addLayout(lrow)
        self.load_plot = pg.PlotWidget()
        self.load_plot.setBackground("#101418")
        self.load_plot.showGrid(x=True, y=True, alpha=0.15)
        self.load_plot.setLabel("left", "Load（0.1% PWM）")
        self.load_plot.setXRange(0, HISTORY_S)
        lv.addWidget(self.load_plot)
        split.addWidget(load_box)

        # 补偿曲线（alpha 与 c 独立轴，不与 Load 混轴）
        comp_box = QtWidgets.QWidget()
        cv = QtWidgets.QVBoxLayout(comp_box)
        cv.setContentsMargins(0, 0, 0, 0)
        self.alpha_plot = pg.PlotWidget()
        self.alpha_plot.setBackground("#101418")
        self.alpha_plot.showGrid(x=True, y=True, alpha=0.15)
        self.alpha_plot.setLabel("left", "alpha（学习倍率）")
        self.alpha_plot.setXRange(0, HISTORY_S)
        self.comp_plot = pg.PlotWidget()
        self.comp_plot.setBackground("#101418")
        self.comp_plot.showGrid(x=True, y=True, alpha=0.15)
        self.comp_plot.setLabel("left", "补偿 c (mm)")
        self.comp_plot.setXRange(0, HISTORY_S)
        cv.addWidget(self.alpha_plot)
        cv.addWidget(self.comp_plot)
        split.addWidget(comp_box)

        # 标定结果表
        cal_box = QtWidgets.QGroupBox("标定结果（按 rev 聚合）")
        cvb = QtWidgets.QVBoxLayout(cal_box)
        self.cal_table = QtWidgets.QTableWidget(0, 8)
        self.cal_table.setHorizontalHeaderLabels(
            ["cal_rev", "轴", "c0 (mm)", "g_cal", "p_cal", "Load 均值", "目标偏差", "时间 (s)"])
        self.cal_table.horizontalHeader().setStretchLastSection(True)
        self.cal_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        cvb.addWidget(self.cal_table)
        split.addWidget(cal_box)

        # 阈值线与事件标记
        self._thresholds = {
            "low": pg.InfiniteLine(pos=20, angle=0, pen=pg.mkPen("#8a9ab0", style=QtCore.Qt.DashLine)),
            "target": pg.InfiniteLine(pos=60, angle=0, pen=pg.mkPen("#ffd166", width=1)),
            "high": pg.InfiniteLine(pos=100, angle=0, pen=pg.mkPen("#ff5252", style=QtCore.Qt.DashLine)),
        }
        self._band = pg.LinearRegionItem(values=[55, 65], brush=pg.mkBrush(30, 100, 200, 40),
                                         movable=False)
        for th in self._thresholds.values():
            self.load_plot.addItem(th)
        self.load_plot.addItem(self._band)
        self._markers: List[Tuple[pg.InfiniteLine, pg.TextItem]] = []

        colors = ["#ff5252", "#36d399", "#5aa0ff", "#ffd166"]
        for i in range(4):
            self.load_curves.append(self.load_plot.plot(
                [], [], pen=pg.mkPen(colors[i], width=2), connect="finite"))
            self.over_curves.append(self.load_plot.plot(
                [], [], pen=None, symbol="x", symbolBrush=pg.mkBrush("#ff8c8c"),
                symbolPen=pg.mkPen("#ff5252"), connect="finite"))
            self.alpha_plot.plot([], [], pen=pg.mkPen(colors[i], width=2),
                                 connect="finite", name=f"alpha {i+1}")
            self.comp_plot.plot([], [], pen=pg.mkPen(colors[i], width=2),
                                connect="finite", name=f"c {i+1}")
        self._alpha_curves = self.alpha_plot.listDataItems()
        self._comp_curves = self.comp_plot.listDataItems()

        self.ctrl.changed.connect(self.refresh)
        self.refresh()

    # ------------------------------------------------------------------
    def _toggle_curve(self, i: int, on: bool) -> None:
        self.load_curves[i].setVisible(on)
        self.over_curves[i].setVisible(on)
        self._alpha_curves[i].setVisible(on)
        self._comp_curves[i].setVisible(on)

    def _update_thresholds(self) -> None:
        p = self.state.params
        if p is None:
            return
        self._thresholds["low"].setValue(float(p.get("tension_low", p.get("load_low", 20))))
        self._thresholds["target"].setValue(float(p.get("load_target", 60)))
        self._thresholds["high"].setValue(float(p.get("tension_high", p.get("load_high", 180))))
        self._band.setRegion([float(p.get("tension_recover_low", p.get("recover_low", 40))),
                              float(p.get("tension_recover_high", p.get("recover_high", 80)))])
        self.load_bar_max = int(float(p.get("hard_load", 200)))
        for card in self.cards:
            card.load_bar.setMaximum(self.load_bar_max)

    def _markers_from_events(self) -> None:
        evs = [e for e in self.state.events[-60:]
               if e.get("kind") in {"phase", "ready", "stopped", "fault", "params"}]
        marker_key = tuple((e.get("t_ms"), e.get("kind")) for e in evs)
        if marker_key == getattr(self, "_marker_key", None):
            return
        self._marker_key = marker_key
        for m, t in self._markers:
            self.load_plot.removeItem(m)
            self.load_plot.removeItem(t)
        self._markers.clear()
        load_t0 = self._time_origin
        latest_s = (self._load_bufs[0].t[-1] - load_t0) / 1000.0 if self._load_bufs[0].t else 0
        for e in evs:
            kind = e.get("kind")
            label = None
            if kind == "phase" and e.get("name") == "CALIBRATING":
                label = "标定开始"
            elif kind == "ready":
                label = "标定结束"
            elif kind == "stopped":
                label = "STOP"
            elif kind == "fault":
                label = f"故障:{e.get('fault', '')}"
            elif kind == "params":
                label = f"参数生效 rev={e.get('rev', '?')}"
            if label is None or load_t0 is None:
                continue
            x = (e.get("t_ms", now_ms()) - load_t0) / 1000.0
            if x < max(0, latest_s - HISTORY_S) or x > max(HISTORY_S, latest_s):
                continue
            line = pg.InfiniteLine(pos=x, angle=90, pen=pg.mkPen("#b8860b", width=1,
                                                                style=QtCore.Qt.DashLine))
            txt = pg.TextItem(label, color="#e0c080", anchor=(0, 1))
            txt.setPos(x, self.load_plot.getViewBox().viewRect().top() * 0.9)
            self.load_plot.addItem(line)
            self.load_plot.addItem(txt)
            self._markers.append((line, txt))

    def _refresh_cal_table(self) -> None:
        cal = self.state.calibration
        if cal is getattr(self, "_last_cal", None):
            return
        self._last_cal = cal
        if cal is not None and cal.rev not in self._cal_history:
            rows = []
            target = float(self.state.params.get("load_target", 60)) \
                if self.state.params else 60.0
            for ax in cal.axes:
                rows.append((ax.axis, ax.c0_mm, ax.g_cal, ax.p_cal, ax.load,
                             None if ax.load is None else ax.load - target,
                             None if ax.t_us is None else ax.t_us / 1e6))
            self._cal_history[cal.rev] = rows
        flat = []
        for rev in sorted(self._cal_history):
            for row in self._cal_history[rev]:
                flat.append((rev, *row))
        self.cal_table.setRowCount(len(flat))
        for r, row in enumerate(flat):
            for c, v in enumerate(row):
                if v is None:
                    v = ""
                elif isinstance(v, float):
                    v = f"{v:.3f}"
                self.cal_table.setItem(r, c, QtWidgets.QTableWidgetItem(str(v)))

    # ------------------------------------------------------------------
    def refresh(self) -> None:
        snap = self.state.snapshot
        now = now_ms()
        if (snap is not None and snap.cable is not None
                and (snap.cable is not self._last_cable
                     or self.state.params is not getattr(self, "_last_plot_params", None))):
            self._last_plot_params = self.state.params
            c = snap.cable
            new_sample = c is not self._last_cable
            self._last_cable = c
            now = snap.host_time_ms
            if self._time_origin is None:
                self._time_origin = now
            target = float(self.state.params.get("load_target", 60)) \
                if self.state.params else 60.0
            for i in range(4):
                if new_sample:
                    self._load_bufs[i].add(now, c.load_filtered[i])
                    self._alpha_bufs[i].add(now, c.alpha[i])
                    self._comp_bufs[i].add(now, c.comp_mm[i])
                ts, vs = self._load_bufs[i].arrays(now, self._time_origin)
                self.load_curves[i].setData(ts, vs)
                over = [(t, v) for t, v in zip(ts, vs) if math.isfinite(v) and v > target]
                self.over_curves[i].setData([p[0] for p in over], [p[1] for p in over])
                self._alpha_curves[i].setData(*self._alpha_bufs[i].arrays(now, self._time_origin))
                self._comp_curves[i].setData(*self._comp_bufs[i].arrays(now, self._time_origin))
            right = max(HISTORY_S, (now - self._time_origin) / 1000.0)
            for plot in (self.load_plot, self.alpha_plot, self.comp_plot):
                plot.setLabel("bottom", "时间 (s)")
                plot.setXRange(right - HISTORY_S, right, padding=0)
        # 超阈值 vs 已触发调节：RUN 且 load_pause 时提示恢复带状态（与 CABLE 无关）
        if snap is not None and snap.state == State.RUN and snap.load_pause:
            self.load_title.setText("Load（0.1% PWM）— 高载恢复调节中")
        else:
            self.load_title.setText("Load（0.1% PWM）")
        for card in self.cards:
            card.update_card(snap, self.state.calibration, self.state.params)
        self._update_thresholds()
        self._markers_from_events()
        self._refresh_cal_table()
