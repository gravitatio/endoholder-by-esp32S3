"""合并控制台：电机数据 / XY 与 yaw / 操作 / 四路 Load。"""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Optional, Tuple

import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets

from .models import AppState, WORKSPACE_SIDE_MM, State, now_ms
from .dashboard_widgets import LoadChart, MotorTable, YawIndicator

HISTORY_S = 60.0          # 图表窗口
REFRESH_MS = 250          # 时钟类显示刷新


class _TrajBuf:
    """60s 环形轨迹缓冲；invalid/gap 处插入 NaN，曲线断开不补 0。"""

    def __init__(self, cap: int = 1500):
        self._t: List[float] = []
        self._x: List[float] = []
        self._y: List[float] = []
        self._valid: List[bool] = []
        self._cap = cap
        self._last_valid = False

    def add(self, t: float, x: float, y: float, valid: bool) -> None:
        self._t.append(t)
        self._x.append(x)
        self._y.append(y)
        self._valid.append(valid)
        self._last_valid = valid
        if len(self._t) > self._cap:
            self._t.pop(0)
            self._x.pop(0)
            self._y.pop(0)
            self._valid.pop(0)

    def arrays(self, now: float) -> Tuple[List[float], List[float]]:
        cutoff = now - HISTORY_S * 1000.0
        xs: List[float] = []
        ys: List[float] = []
        prev = None
        for t, x, y, v in zip(self._t, self._x, self._y, self._valid):
            if t < cutoff:
                continue
            if not v or (prev is not None and t - prev > 1500.0):
                xs.append(float("nan"))
                ys.append(float("nan"))
            if v:
                xs.append(x)
                ys.append(y)
            prev = t
        return xs, ys


class _XYPlot(pg.PlotWidget):
    """带拖动设目标与工作区引导线的 XY 平面视图。"""

    def __init__(self, on_drag_update, parent=None):
        super().__init__(parent=parent)
        self.on_drag_update = on_drag_update
        self._dragging = False
        self.setBackground("#101418")
        self.showGrid(x=True, y=True, alpha=0.15)
        self.setLabel("bottom", "X (mm)")
        self.setLabel("left", "Y (mm)")
        self.getPlotItem().setAspectLocked(True)
        self.setMouseEnabled(x=False, y=False)
        self.setMenuEnabled(False)
        self.hideButtons()
        self._ref = self.plot([], [], pen=pg.mkPen("#5aa0ff", width=2),
                              connect="finite", name="参考轨迹")
        self._est = self.plot([], [], pen=pg.mkPen("#36d399", width=2),
                              connect="finite", name="估计轨迹")
        self._tgt = pg.ScatterPlotItem(size=11, brush=pg.mkBrush("#ff5252"),
                                       pen=pg.mkPen("#ffffff", width=1))
        self._guides: List[pg.GraphicsObject] = []
        self.addItem(self._tgt)
        self._actual = pg.ScatterPlotItem(size=10, brush=pg.mkBrush("#36d399"), pen="w")
        self.addItem(self._actual)
        self._target_xy: Optional[Tuple[float, float]] = None
        self._target_valid = False
        self._guide_key = None

    # ------------------------------------------------------------------
    def set_guides(self, limits, workspace_side: float = WORKSPACE_SIDE_MM) -> None:
        key = (limits.half_diag_mm, limits.run_radius_mm, workspace_side)
        if key == self._guide_key:
            return
        self._guide_key = key
        for g in self._guides:
            self.removeItem(g)
        self._guides.clear()
        # Actual admissible workspace, including the diamond constraint at large radii.
        xs, ys = self._circle(limits.run_radius_mm)
        for i, (x, y) in enumerate(zip(xs, ys)):
            scale = min(1.0, limits.half_diag_mm / max(abs(x) + abs(y), 1e-9))
            xs[i], ys[i] = x * scale, y * scale
        self._guides.append(self.plot(xs, ys, pen=pg.mkPen("#687b90", style=QtCore.Qt.DashLine)))
        for angle in (0, 90):
            guide = pg.InfiniteLine(0, angle=angle, pen=pg.mkPen("#526273"))
            self.addItem(guide)
            self._guides.append(guide)
        span = max(limits.run_radius_mm * 1.15, 1)
        self.setXRange(-span, span, padding=0)
        self.setYRange(-span, span, padding=0)

    @staticmethod
    def _circle(r: float, n: int = 128):
        a = [2 * math.pi * i / n for i in range(n + 1)]
        return [r * math.cos(t) for t in a], [r * math.sin(t) for t in a]

    def set_trajectories(self, ref, est, now: float) -> None:
        self._ref.setData(ref[0], ref[1])
        self._est.setData(est[0], est[1])

    def set_target_point(self, x: float, y: float, valid: bool) -> None:
        self._target_xy = (x, y)
        self._target_valid = valid
        if valid:
            self._tgt.setData([x], [y])
        else:
            self._tgt.setData([], [])

    def set_actual_point(self, pose, valid: bool) -> None:
        self._actual.setData([pose.x], [pose.y]) if valid else self._actual.setData([], [])

    # ------------------------------------------------------------------
    def mousePressEvent(self, ev):
        if ev.button() == QtCore.Qt.LeftButton:
            self._dragging = True
            self._apply_drag(ev.position())
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev):
        if self._dragging:
            self._apply_drag(ev.position())
        super().mouseMoveEvent(ev)

    def mouseReleaseEvent(self, ev):
        if ev.button() == QtCore.Qt.LeftButton and self._dragging:
            self._dragging = False
            self._apply_drag(ev.position())
        super().mouseReleaseEvent(ev)

    def _apply_drag(self, pos) -> None:
        vb = self.getPlotItem().vb
        scene_pos = self.mapToScene(pos.toPoint())
        p = vb.mapSceneToView(scene_pos)
        self.on_drag_update(float(p.x()), float(p.y()))


class MotionPanel(QtWidgets.QWidget):
    """依赖 ctrl 鸭子类型：request(kind,**kw)/set_target(x,y,yaw)/set_target_hz/
    set_target_enabled/set_target_source/stop_target_source + changed Signal。"""

    record_start_requested = QtCore.Signal()
    record_stop_requested = QtCore.Signal()

    def __init__(self, state: AppState, ctrl, parent=None):
        super().__init__(parent)
        self.state = state
        self.ctrl = ctrl
        self._ref_buf = _TrajBuf()
        self._est_buf = _TrajBuf()

        root = QtWidgets.QGridLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(10)
        root.setColumnStretch(0, 1)
        root.setColumnStretch(1, 1)
        root.setRowStretch(0, 1)
        root.setRowStretch(1, 1)

        # 左上：四路数据与简短运行状态
        self.motor_group = QtWidgets.QGroupBox("四路电机 · 位置单位 counts")
        motors = QtWidgets.QVBoxLayout(self.motor_group)
        self.motor_table = MotorTable()
        motors.addWidget(self.motor_table, 1)
        self.status_lbl = QtWidgets.QLabel("未连接")
        self.status_lbl.setObjectName("statusBig")
        self.phase_lbl = QtWidgets.QLabel("")
        self.busy_lbl = QtWidgets.QLabel("")
        self.busy_lbl.setObjectName("busyLabel")
        status_row = QtWidgets.QHBoxLayout()
        status_row.addWidget(self.status_lbl)
        status_row.addWidget(self.phase_lbl)
        status_row.addStretch()
        status_row.addWidget(self.busy_lbl)
        self.btn_reset = QtWidgets.QPushButton("故障复位")
        self.btn_reset.clicked.connect(lambda: self.ctrl.request("RESET"))
        status_row.addWidget(self.btn_reset)
        motors.addLayout(status_row)
        chips = QtWidgets.QHBoxLayout()
        self.chip_zero = self._chip("零点")
        self.chip_cal = self._chip("标定")
        self.chip_torque = self._chip("力矩")
        self.chip_feed = self._chip("进给")
        for chip in (self.chip_zero, self.chip_cal, self.chip_torque, self.chip_feed):
            chips.addWidget(chip)
        chips.addStretch()
        motors.addLayout(chips)
        self.hint_lbl = QtWidgets.QLabel("")
        self.hint_lbl.setWordWrap(True)
        self.hint_lbl.setObjectName("hintLabel")
        motors.addWidget(self.hint_lbl)
        root.addWidget(self.motor_group, 0, 0)

        # 右上：实时 XY + 独立 yaw 显示条
        self.pose_group = QtWidgets.QGroupBox("实时位姿")
        pose_layout = QtWidgets.QVBoxLayout(self.pose_group)
        self.pose_lbl = QtWidgets.QLabel("X — mm    Y — mm")
        self.pose_lbl.setObjectName("poseValue")
        pose_layout.addWidget(self.pose_lbl)
        legend = QtWidgets.QLabel("● 估计位置    ● 参考轨迹    ● 设备目标")
        legend.setText('<span style="color:#36d399">● 估计位置</span>　'
                       '<span style="color:#5aa0ff">● 参考轨迹</span>　'
                       '<span style="color:#ff5252">● 设备目标</span>')
        pose_layout.addWidget(legend)
        self.plot = _XYPlot(self._on_drag)
        self.plot.setMinimumHeight(155)
        self.plot.setToolTip("手动模式下拖动可更新目标；勾选实时跟随后发送。")
        pose_layout.addWidget(self.plot, 1)
        yaw_row = QtWidgets.QHBoxLayout()
        yaw_row.addWidget(QtWidgets.QLabel("Yaw · 估计"))
        self.yaw_value_lbl = QtWidgets.QLabel("— °")
        yaw_row.addStretch()
        yaw_row.addWidget(self.yaw_value_lbl)
        pose_layout.addLayout(yaw_row)
        self.yaw_bar = YawIndicator()
        pose_layout.addWidget(self.yaw_bar)
        root.addWidget(self.pose_group, 0, 1)

        # 左下：滑块与操作；不常用的发送频率/演示轨迹折叠
        self.control_group = QtWidgets.QGroupBox("操作")
        controls = QtWidgets.QVBoxLayout(self.control_group)
        controls.setSpacing(7)
        targets = QtWidgets.QGridLayout()
        limits = self.state.limits()
        self.x_box = self._spin(-limits.run_radius_mm, limits.run_radius_mm, 0, 2)
        self.y_box = self._spin(-limits.run_radius_mm, limits.run_radius_mm, 0, 2)
        self.yaw_box = self._spin(-limits.run_yaw_limit_deg, limits.run_yaw_limit_deg, 0, 2)
        self.yaw_box.setWrapping(False)
        self.x_slider, self.y_slider, self.yaw_slider = [
            QtWidgets.QSlider(QtCore.Qt.Horizontal) for _ in range(3)]
        self._target_controls = list(zip(
            (self.x_box, self.y_box, self.yaw_box),
            (self.x_slider, self.y_slider, self.yaw_slider)))
        for row, (label, (box, slider), unit) in enumerate(zip(
                ("X", "Y", "Yaw"), self._target_controls, ("mm", "mm", "°"))):
            slider.setRange(int(box.minimum() * 100), int(box.maximum() * 100))
            slider.setSingleStep(10)
            slider.setPageStep(100)
            slider.valueChanged.connect(lambda value, b=box: b.setValue(value / 100))
            box.setSuffix(" " + unit)
            box.setMinimumWidth(105)
            box.valueChanged.connect(self._on_edit_target)
            targets.addWidget(QtWidgets.QLabel(label), row, 0)
            targets.addWidget(slider, row, 1)
            targets.addWidget(box, row, 2)
        targets.setColumnStretch(1, 1)
        controls.addLayout(targets)

        options = QtWidgets.QHBoxLayout()
        self.send_toggle = QtWidgets.QCheckBox("实时跟随目标")
        self.send_toggle.setToolTip("开启后，滑块和数值修改实时发送；关闭后停止目标流。")
        self.send_toggle.toggled.connect(self._on_send_toggled)
        options.addWidget(self.send_toggle)
        options.addStretch()
        self.params_btn = QtWidgets.QPushButton("参数设置…")
        options.addWidget(self.params_btn)
        self.more_btn = QtWidgets.QToolButton()
        self.more_btn.setText("更多控制")
        self.more_btn.setCheckable(True)
        self.more_btn.setArrowType(QtCore.Qt.RightArrow)
        self.more_btn.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        options.addWidget(self.more_btn)
        controls.addLayout(options)

        actions = QtWidgets.QHBoxLayout()
        self.btn_zero = QtWidgets.QPushButton("设零")
        self.btn_zero.setToolTip("在物理零位执行：把当前位置记录为零点，不驱动机构移动。")
        self.btn_center = QtWidgets.QPushButton("归中")
        self.btn_center.setToolTip("运行或暂停时切换到手动目标并开启跟随，按速度限制移动到 X=0、Y=0、yaw=0。")
        self.btn_start = QtWidgets.QPushButton("启动")
        self.btn_start.setToolTip("START：本次上电首次回零并张紧标定；之后复用有效标定，从当前位置继续。")
        self.btn_torque = QtWidgets.QPushButton("松弛")
        self.btn_torque.setToolTip("关闭舵机力矩并结束会话；编码器计数未丢失时保留零点和张紧标定，再次 START 即可。")
        self.btn_zero.clicked.connect(lambda: self.ctrl.request("ZERO"))
        self.btn_center.clicked.connect(self._on_center)
        self.btn_start.clicked.connect(lambda: self.ctrl.request("START"))
        self.btn_torque.clicked.connect(self._on_torque)
        for button in (self.btn_zero, self.btn_center, self.btn_start, self.btn_torque):
            button.setMinimumHeight(32)
            actions.addWidget(button)
        controls.addLayout(actions)

        self.more_controls = QtWidgets.QWidget()
        more = QtWidgets.QHBoxLayout(self.more_controls)
        more.setContentsMargins(0, 0, 0, 0)
        self.hz_combo = QtWidgets.QComboBox()
        self.hz_combo.addItems(["20 Hz", "10 Hz", "50 Hz"])
        self.hz_combo.currentIndexChanged.connect(self._on_hz_changed)
        more.addWidget(QtWidgets.QLabel("目标发送"))
        more.addWidget(self.hz_combo)
        self.src_combo = QtWidgets.QComboBox()
        self.src_combo.addItem("手动", "manual")
        self.src_combo.addItem("低速往返", "sweep")
        self.src_combo.addItem("圆形目标流", "circle")
        self.src_combo.currentIndexChanged.connect(self._on_source_changed)
        more.addWidget(self.src_combo, 1)
        self.src_stop_btn = QtWidgets.QPushButton("停止目标流")
        self.src_stop_btn.setToolTip("仅停止发送目标，设备随后进入暂停。")
        self.src_stop_btn.clicked.connect(lambda: self.ctrl.stop_target_source())
        more.addWidget(self.src_stop_btn)
        self.more_controls.hide()
        self.more_btn.toggled.connect(self.more_controls.setVisible)
        self.more_btn.toggled.connect(lambda on: self.more_btn.setArrowType(
            QtCore.Qt.DownArrow if on else QtCore.Qt.RightArrow))
        controls.addWidget(self.more_controls)

        g_feed = QtWidgets.QGroupBox("进给 FEED（步数）")
        gf = QtWidgets.QGridLayout(g_feed)
        self.feed_box = QtWidgets.QSpinBox()
        self.feed_box.setRange(0, 100000)
        self.feed_box.setValue(1000)
        self.btn_feed = QtWidgets.QPushButton("进给 N 步")
        self.btn_feed_neg = QtWidgets.QPushButton("进给 -N 步")
        self.btn_feed_cont = QtWidgets.QPushButton("连续进给")
        self.btn_feed_cont.setToolTip("连续进给仅能由 STOP 终止（无独立停止命令）")
        self.btn_feed.clicked.connect(lambda: self.ctrl.request("FEED", steps=self.feed_box.value()))
        self.btn_feed_neg.clicked.connect(lambda: self.ctrl.request("FEED", steps=-self.feed_box.value()))
        self.btn_feed_cont.clicked.connect(lambda: self.ctrl.request("FEED", steps=0))
        gf.addWidget(self.feed_box, 0, 0)
        gf.addWidget(self.btn_feed, 0, 1)
        gf.addWidget(self.btn_feed_neg, 1, 0)
        gf.addWidget(self.btn_feed_cont, 1, 1)
        self.feed_pos_lbl = QtWidgets.QLabel("步进位置：—")
        gf.addWidget(self.feed_pos_lbl, 2, 0, 1, 2)
        controls.addWidget(g_feed)
        controls.addStretch()
        root.addWidget(self.control_group, 1, 0)

        # 右下：四路滤波 Load 共用坐标系
        self.load_group = QtWidgets.QGroupBox("实时 Load · 四路滤波幅值 · 最近 60 s")
        load_layout = QtWidgets.QVBoxLayout(self.load_group)
        recording = QtWidgets.QHBoxLayout()
        self.rec_start_btn = QtWidgets.QPushButton("开始记录")
        self.rec_stop_btn = QtWidgets.QPushButton("停止记录")
        self.rec_start_btn.setToolTip("记录状态、四路 Load、补偿、参数和标定结果；建议启动前开始。")
        self.rec_stop_btn.setToolTip("结束记录并保存文件；不发送运动停止命令。")
        self.rec_start_btn.clicked.connect(self.record_start_requested.emit)
        self.rec_stop_btn.clicked.connect(self.record_stop_requested.emit)
        self.rec_status_lbl = QtWidgets.QLabel("未记录")
        self.rec_status_lbl.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        recording.addWidget(self.rec_start_btn)
        recording.addWidget(self.rec_stop_btn)
        recording.addWidget(self.rec_status_lbl, 1)
        load_layout.addLayout(recording)
        self.load_chart = LoadChart()
        load_layout.addWidget(self.load_chart)
        root.addWidget(self.load_group, 1, 1)

        self.ctrl.changed.connect(self.refresh)
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(REFRESH_MS)
        self._timer.timeout.connect(self.refresh)
        self._timer.start()
        self.refresh()

    # ------------------------------------------------------------------
    @staticmethod
    def _spin(lo: float, hi: float, val: float, decimals: int) -> QtWidgets.QDoubleSpinBox:
        b = QtWidgets.QDoubleSpinBox()
        b.setRange(lo, hi)
        b.setDecimals(decimals)
        b.setValue(val)
        b.setSingleStep(0.5)
        b.setKeyboardTracking(False)
        return b

    @staticmethod
    def _chip(text: str) -> QtWidgets.QLabel:
        l = QtWidgets.QLabel(text)
        l.setObjectName("chipOff")
        return l

    def _set_chip(self, chip: QtWidgets.QLabel, on: bool) -> None:
        name = "chipOn" if on else "chipOff"
        if chip.objectName() == name:
            return
        chip.setObjectName(name)
        chip.style().unpolish(chip)
        chip.style().polish(chip)

    # ------------------------------------------------------------------
    def _on_drag(self, x: float, y: float) -> None:
        """拖动：仅手动源 + 连接时更新最新目标；发送由实时发送开关控制。"""
        if (self.state.view_only or not self.state.connected or self.state.stale
                or not self.state.proto_ok or self.state.debug_mode):
            return
        if self.state.target_source not in (None, "manual"):
            return
        lim = self.state.limits()
        cx, cy = lim.clamp_xy(x, y)
        self._set_target_widgets(cx, cy, self.yaw_box.value())
        self._push_target()

    def _on_edit_target(self) -> None:
        if self.state.view_only or self.state.stale or self.state.debug_mode:
            return
        self._push_target()

    def _set_target_widgets(self, x, y, yaw) -> None:
        for value, (box, slider) in zip((x, y, yaw), self._target_controls):
            with QtCore.QSignalBlocker(box), QtCore.QSignalBlocker(slider):
                if abs(box.value() - round(value, box.decimals())) > 1e-9:
                    box.setValue(value)
                slider.setValue(round(box.value() * 100))

    def _sync_limits(self) -> None:
        lim = self.state.limits()
        for limit, (box, slider) in zip(
                (lim.run_radius_mm, lim.run_radius_mm, lim.run_yaw_limit_deg), self._target_controls):
            if box.maximum() != limit:
                with QtCore.QSignalBlocker(box), QtCore.QSignalBlocker(slider):
                    box.setRange(-limit, limit)
                    slider.setRange(-round(limit * 100), round(limit * 100))
                    slider.setValue(round(box.value() * 100))

    def _push_target(self) -> None:
        lim = self.state.limits()
        cx, cy = lim.clamp_xy(self.x_box.value(), self.y_box.value())
        scale = min(1.0, lim.half_diag_mm / max(abs(cx) + abs(cy), 1e-9))
        cx, cy = cx * scale, cy * scale
        yaw = max(-lim.run_yaw_limit_deg, min(lim.run_yaw_limit_deg, self.yaw_box.value()))
        self._set_target_widgets(cx, cy, yaw)
        self.state.pending_target = (cx, cy, yaw)
        self.ctrl.set_target(cx, cy, yaw)

    def _on_center(self) -> None:
        s = self.state
        if (not s.connected or not s.proto_ok or s.view_only or s.stale
                or s.debug_mode or s.state() not in {State.RUN, State.PAUSED}):
            return
        s.target_source = "manual"
        self.ctrl.set_target_source("manual")
        self._set_target_widgets(0, 0, 0)
        self._push_target()
        self._on_send_toggled(True)
        self.refresh()

    def _on_send_toggled(self, on: bool) -> None:
        self.state.target_send_enabled = on
        self.ctrl.set_target_enabled(on)

    def _on_hz_changed(self, idx: int) -> None:
        self.ctrl.set_target_hz([20, 10, 50][idx])

    def _on_source_changed(self, idx: int) -> None:
        name = self.src_combo.currentData()
        self.ctrl.set_target_source(name)

    def _on_torque(self) -> None:
        self.ctrl.stop_target_source()
        self._on_send_toggled(False)
        self.ctrl.request("TORQUE", on=False)

    # ------------------------------------------------------------------
    def _refresh_recording(self) -> None:
        rec = getattr(self.state, "recorder", None)
        active = bool(rec is not None and rec.recording)
        self.rec_start_btn.setEnabled(rec is not None and not active and not self.state.view_only)
        self.rec_stop_btn.setEnabled(active)
        path = self.state.recording_directory
        if active:
            self.rec_status_lbl.setText(f"记录中 · 丢弃 {rec.dropped}")
            self.rec_status_lbl.setToolTip(f"记录目录：{path}")
        elif rec is not None and rec.failed_reason:
            self.rec_status_lbl.setText("记录失败")
            self.rec_status_lbl.setToolTip(rec.failed_reason)
        elif path:
            self.rec_status_lbl.setText(f"已保存 · {Path(path).name}")
            self.rec_status_lbl.setToolTip(f"记录目录：{path}")
        else:
            self.rec_status_lbl.setText("未记录")
            self.rec_status_lbl.setToolTip("建议先开始记录，再启动机构；出现故障后停止记录。")

    def refresh(self) -> None:
        self._refresh_recording()
        s = self.state
        snap = s.snapshot
        now = now_ms()
        self._sync_limits()
        self.motor_table.refresh(s)
        self.load_chart.refresh(s)

        sample_key = (snap.boot, snap.sample_id, snap.host_time_ms) if snap else None
        last_key = getattr(self, "_last_sample_key", None)
        if snap is None or (last_key and (snap.boot != last_key[0] or snap.host_time_ms < last_key[2])):
            self._ref_buf, self._est_buf = _TrajBuf(), _TrajBuf()
            self._last_sample_key = None
            self.plot.set_trajectories(([], []), ([], []), now)
        if snap is not None and sample_key != getattr(self, "_last_sample_key", None):
            self._last_sample_key = sample_key
            now = snap.host_time_ms
            if snap.q_ref is not None:
                self._ref_buf.add(now, snap.q_ref.x, snap.q_ref.y, snap.q_ref.valid)
            if snap.q_est is not None:
                self._est_buf.add(now, snap.q_est.x, snap.q_est.y, snap.q_est.valid)
            self.plot.set_trajectories(self._ref_buf.arrays(now),
                                       self._est_buf.arrays(now), now)
        display_live = (s.connected or s.view_only) and not s.stale
        tgt = snap.q_target if snap else None
        self.plot.set_target_point(tgt.x if tgt else 0.0, tgt.y if tgt else 0.0,
                                   bool(display_live and tgt and tgt.valid))
        est = snap.q_est if snap else None
        valid = bool(display_live and snap and snap.pose_valid and est and est.valid and est.finite())
        self.plot.set_actual_point(est, valid)
        self.pose_lbl.setText(f"X {est.x:+.2f} mm    Y {est.y:+.2f} mm" if valid else "X — mm    Y — mm")
        self.yaw_value_lbl.setText(f"{est.yaw:+.2f} °" if valid else "— °")
        self.yaw_bar.set_value(est.yaw if valid else None, s.limits().run_yaw_limit_deg)
        self.plot.set_guides(s.limits())

        st = s.state()
        self.status_lbl.setText(s.connection_label())
        self.phase_lbl.setText(f"阶段：{s.phase}" if s.phase else "")
        self.hint_lbl.setText("")
        self.busy_lbl.setText("设备忙…" if s.busy else "")

        hints = []
        if not s.connected:
            hints.append("未连接设备。")
        elif s.connection_issue:
            hints.append(s.connection_issue)
        elif not s.proto_ok:
            hints.append("协议不匹配：仅允许查看原始消息与断开连接，运动命令已禁用。")
        elif snap is None:
            hints.append("串口已打开，正在等待设备 V2 状态；收到状态后启用运动操作。")
        elif s.view_only:
            hints.append("回放模式：仅显示，不发送任何数据。")
        if s.stale:
            hints.append("设备状态过期：已停止目标发送，并优先尝试 STOP。")
        if st == State.PAUSED:
            hints.append("已暂停（目标超时）：重新发送 TARGET 即恢复，无需重新 START。")
        if st == State.HOLD:
            if snap and snap.zero_valid:
                hints.append("会话已停止：重新 START 即可，无需重新 ZERO。")
            else:
                hints.append("零点无效：请将机构置于物理零位，重新 ZERO 设零 → START。")
        if st == State.FAULT and s.current_fault():
            hints.append(f"故障：{s.current_fault().label}（复位可用："
                         f"{'是' if s.snapshot and s.snapshot.reset_allowed else '否'}）")
        if st == State.RUN and snap is not None and snap.load_pause:
            hints.append("高载减速/恢复调节中。")
        self.hint_lbl.setText("\n".join(hints))

        self._set_chip(self.chip_zero, bool(snap and snap.zero_valid))
        self._set_chip(self.chip_cal, bool(snap and snap.cal_valid))
        self._set_chip(self.chip_torque, s.torque_on)
        self._set_chip(self.chip_feed, bool(snap and snap.step_running))

        self.feed_pos_lbl.setText(
            f"步进位置：{snap.step_position} 步" if snap and snap.step_running
            else f"步进位置：{snap.step_position} 步（空闲）" if snap
            else "步进位置：—")

        live = (s.connected and s.proto_ok and snap is not None
                and not s.view_only and not s.debug_mode and not s.stale)
        stopped_states = {State.IDLE, State.HOLD}
        self.btn_zero.setEnabled(live and st in stopped_states)
        self.btn_start.setEnabled(live and st in stopped_states)
        self.btn_reset.setEnabled(live and st == State.FAULT
                                  and bool(snap and snap.reset_allowed))
        self.btn_reset.setVisible(st == State.FAULT)
        self.btn_torque.setEnabled(live)
        self.btn_center.setEnabled(live and st in {State.RUN, State.PAUSED})
        torque_text = "未知" if s.torque_on is None else "开" if s.torque_on else "关"
        self.chip_torque.setText(f"力矩：{torque_text}")
        feed_ok = live and st in {State.RUN, State.PAUSED}
        for b in (self.btn_feed, self.btn_feed_neg, self.btn_feed_cont):
            b.setEnabled(feed_ok)
        self.send_toggle.setEnabled(live)
        self.src_combo.setEnabled(live)
        self.src_stop_btn.setEnabled(live and s.target_source_active)
        self.send_toggle.blockSignals(True)
        self.send_toggle.setChecked(s.target_send_enabled)
        self.send_toggle.blockSignals(False)
        self.src_combo.blockSignals(True)
        self.src_combo.setCurrentIndex(max(0, self.src_combo.findData(s.target_source)))
        self.src_combo.blockSignals(False)

        # 手动输入与源互斥
        manual = s.target_source in (None, "manual")
        for box, slider in self._target_controls:
            box.setEnabled(live and manual)
            slider.setEnabled(live and manual)
        if s.pending_target is not None:
            self._set_target_widgets(*s.pending_target)
