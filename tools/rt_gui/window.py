"""主窗口与控制器：GUI 线程唯一状态所有者；线程安全桥接到通信线程；全局 STOP。"""

from __future__ import annotations

import time
from dataclasses import asdict, is_dataclass
from pathlib import Path
from typing import Any, Callable, Dict, Optional

import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets

from . import __version__
from .diagnostics_panel import DiagnosticsPanel
from .mock_device import MockLink
from .models import AppState, FAULT_NEEDS_REZERO, FaultRecord, State, now_ms
from .motion_panel import MotionPanel
from .parameters_panel import ParametersPanel
from .recording import Recorder, ReplayReader
from .transport import CommsThread

MOCK_PORT_NAME = "MOCK"
_EVENT_KINDS = {"ack", "err", "evt", "info", "raw", "parse_drop", "request_timeout",
                "busy", "retry", "reboot", "proto_mismatch", "stale", "debug_ready",
                "debug_exited", "disconnected", "connected", "recorder", "params",
                "calibration", "fault", "stopped", "ready", "phase",
                "session_invalid", "target_rejected", "replay_loaded"}


def _event_data(kind: str, payload: Any) -> dict:
    """Normalize typed session events for both the log panel and JSON recording."""
    def plain(value):
        if is_dataclass(value):
            value = asdict(value)
        if isinstance(value, dict):
            return {k: plain(v) for k, v in value.items()}
        if isinstance(value, (tuple, list, set, frozenset)):
            return [plain(v) for v in value]
        return value

    data = plain(payload)
    if not isinstance(data, dict):
        key = {"phase": "name", "stopped": "reason", "ready": "session"}.get(kind, "value")
        data = {key: data}
    data.pop("kind", None)  # the event envelope owns this key
    return data


class Controller(QtCore.QObject):
    """窗口与通信线程之间的桥。所有跨线程调用经 CommsThread 的线程安全入口。"""

    changed = QtCore.Signal()          # AppState 已更新（GUI 线程）
    event_log = QtCore.Signal(str, object)

    def __init__(self, state: AppState, port_factory: Callable,
                 mock: bool = False, parent=None):
        super().__init__(parent)
        self.state = state
        self.mock = mock
        self.comms = CommsThread(port_factory, parent=self)
        self.comms.sig_connected.connect(self._on_connected)
        self.comms.sig_disconnected.connect(self._on_disconnected)
        self.comms.sig_event.connect(self._on_event)
        self.comms.sig_rx_line.connect(lambda l: self.event_log.emit("rx", l))
        self.comms.sig_tx_line.connect(lambda l: self.event_log.emit("tx", l))
        self.comms.sig_stats.connect(self._on_stats)

    # ------------------------------------------------------------------
    # 面板调用入口（GUI 线程）
    def list_ports(self) -> list:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if self.mock and MOCK_PORT_NAME not in ports:
            ports.insert(0, MOCK_PORT_NAME)
        return ports

    def connect_port(self, name: str) -> None:
        if self.state.connected or self.state.connecting:
            return
        self.state.connecting = True
        self.state.port_name = name
        self.changed.emit()
        self.comms.connect_port(name)

    def disconnect(self, reason: str = "用户断开") -> None:
        if self.state.connected or self.state.connecting:
            self.comms.disconnect(reason)

    def request(self, kind: str, **kw) -> None:
        if self.state.view_only:
            self.event_log.emit("recorder",
                                {"event": "回放模式：请求被忽略", "reason": kind})
            return
        if not self.state.connected:
            self.event_log.emit("recorder",
                                {"event": "未连接：请求被忽略", "reason": kind})
            return
        self.comms.request(kind, **kw)

    def set_target(self, x: float, y: float, yaw: float) -> None:
        if not self.state.view_only:
            self.comms.set_target(x, y, yaw)

    def set_target_enabled(self, on: bool) -> None:
        self.comms.set_target_enabled(on)

    def set_target_hz(self, hz: int) -> None:
        self.comms.set_target_hz(hz)

    def set_hb_hz(self, hz: int) -> None:
        self.comms.set_hb_hz(hz)

    def set_target_source(self, name: str) -> None:
        self.comms.set_target_source(name)

    def stop_target_source(self) -> None:
        self.comms.stop_target_source()

    def debug_raw(self, data: bytes) -> None:
        self.comms.debug_raw(data)

    def load_replay(self, path: str) -> None:
        self.disconnect("载入回放")
        self.state.view_only = True
        reader = ReplayReader(Path(path))
        meta = reader.load_meta()
        self.state.replay = reader
        self.state.params = reader.params
        self.state.calibration = reader.calibration
        self.state.events.clear()
        for e in reader.events():
            self.state.events.append({"t_ms": float(e.get("t_host_ms", 0)),
                                      "kind": str(e.get("kind", "replay")),
                                      "replay": True, **e})
        if reader.snapshot_count():
            self.state.snapshot = reader.snapshot_at(0)
        self.event_log.emit("replay_loaded", {"path": path, "meta": meta})
        self.changed.emit()

    # ------------------------------------------------------------------
    # 通信线程信号（已由队列连接保证在 GUI 线程执行）
    def _on_connected(self, name: str) -> None:
        s = self.state
        s.connected = True
        s.connecting = False
        s.port_name = name
        s.last_disconnect_reason = ""
        s.connection_issue = ""
        s.proto_ok = True
        s.stale = False
        s.debug_mode = False
        s.snapshot = None
        s.info = None
        s.params = None
        s.calibration = None
        s.busy = False
        s.ready = False
        s.phase = None
        s.torque_on = None
        s.target_source = "manual"
        s.target_source_active = False
        s.pending_target = None
        # 重连不重发目标：把发送开关恢复为关（与协议"不自动恢复目标流"一致）
        if s.target_send_enabled:
            s.target_send_enabled = False
            self.comms.set_target_enabled(False)
        self.event_log.emit("connected", {"port": name})
        self.changed.emit()

    def _on_disconnected(self, reason: str) -> None:
        s = self.state
        s.connected = False
        s.connecting = False
        s.last_disconnect_reason = reason
        s.stale = False
        s.debug_mode = False
        # 断开立即停本地目标发送
        s.pending_target = None
        s.target_source_active = False
        s.target_send_enabled = False
        s.ready = False
        s.phase = None
        s.torque_on = None
        self.event_log.emit("disconnected", {"reason": reason})
        self._record_event("disconnected", {"reason": reason})
        self.changed.emit()

    def _on_stats(self, stats: dict) -> None:
        self.state.stats = stats

    def _record_event(self, kind: str, payload: Any) -> None:
        s = self.state
        entry = {"t_ms": now_ms(), "kind": kind}
        if isinstance(payload, dict):
            entry.update(payload)
        else:
            entry["value"] = payload
        s.events.append(entry)
        if len(s.events) > 300:
            del s.events[:len(s.events) - 300]
        rec = getattr(s, "recorder", None)
        if rec is not None and rec.recording and isinstance(payload, dict):
            rec.enqueue_event(kind, dict(payload))

    def _on_event(self, kind: str, payload: Any) -> None:
        s = self.state
        if kind == "info":
            s.info = payload
            s.proto_ok = bool(payload and getattr(payload, "proto", 2) == 2)
            if s.proto_ok:
                s.connection_issue = ""
        elif kind == "proto_mismatch":
            s.proto_ok = False
            s.connection_issue = (
                "检测到旧版固件。请烧录 esp32s3_realtime（协议 V2），然后重新连接。"
                if payload == "legacy" else
                f"设备协议版本 {payload} 与 GUI 所需的 V2 不匹配。")
        elif kind == "params":
            s.params = payload
            rec = getattr(s, "recorder", None)
            if rec is not None and rec.recording:
                rec.write_params(payload)
        elif kind == "calibration":
            s.calibration = payload
            rec = getattr(s, "recorder", None)
            if rec is not None and rec.recording:
                rec.write_calibration(payload)
        elif kind == "snapshot":
            s.snapshot = payload
            if s.proto_ok:
                s.connection_issue = ""
            s.ready = payload.state in {State.RUN, State.PAUSED} and bool(payload.session)
            rec = getattr(s, "recorder", None)
            if rec is not None and rec.recording:
                rec.enqueue_snapshot(payload)
        elif kind == "fault":
            rec = payload
            if not isinstance(rec, FaultRecord):
                fault = payload.get("fault", "UNKNOWN")
                rec = FaultRecord(fault=fault, host_time_ms=now_ms(),
                                  needs_rezero=(not s.snapshot.zero_valid if s.snapshot is not None
                                                else fault in FAULT_NEEDS_REZERO),
                                  snapshot=s.snapshot)
            s.fault_records.append(rec)
            if len(s.fault_records) > 50:
                s.fault_records.pop(0)
        elif kind == "stale":
            s.stale = bool(payload)
        elif kind == "debug_ready":
            s.debug_mode = True
            s.torque_on = None
        elif kind == "debug_exited":
            s.debug_mode = False
            s.torque_on = None
        elif kind == "torque":
            s.torque_on = payload
        elif kind == "target_source":
            s.target_source = payload["name"]
            s.target_source_active = payload["active"]
        elif kind == "target_enabled":
            s.target_send_enabled = bool(payload)
        elif kind == "target_seeded":
            s.pending_target = (payload.x, payload.y, payload.yaw)
        elif kind == "busy":
            s.busy = True
        elif kind == "request_done" or kind == "request_timeout":
            s.busy = False
            if (kind == "request_timeout" and payload.get("kind") == "HELLO"
                    and s.info is None and s.snapshot is None and s.proto_ok):
                s.connection_issue = "串口已打开，但未收到 V2 握手回复。请核对串口、115200 波特率及 esp32s3_realtime 固件。"
        elif kind == "phase":
            s.phase = payload.get("name") if isinstance(payload, dict) else payload
        elif kind == "ready":
            s.phase = None
            s.ready = True
        elif kind == "stopped":
            s.ready = False
            s.phase = None
        if kind in _EVENT_KINDS:
            data = _event_data(kind, payload)
            self._record_event(kind, data)
            self.event_log.emit(kind, data)
        if kind in {"info", "params", "calibration", "snapshot", "fault", "stale",
                    "debug_ready", "debug_exited", "torque", "target_source",
                    "target_enabled", "target_seeded", "busy", "request_done",
                    "request_timeout", "phase", "ready", "stopped", "proto_mismatch"}:
            self.changed.emit()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, mock: bool = False, port: Optional[str] = None,
                 replay: Optional[str] = None, auto_connect: bool = True,
                 parent=None):
        super().__init__(parent)
        self.setWindowTitle(f"RCM EndoHolder 实时控制台 v{__version__}")
        self.resize(1400, 900)
        # Match the plots and status colors even when Windows uses a light theme.
        palette = self.palette()
        for role, color in (
                (QtGui.QPalette.Window, "#282c34"),
                (QtGui.QPalette.WindowText, "#e4edf5"),
                (QtGui.QPalette.Base, "#171b22"),
                (QtGui.QPalette.AlternateBase, "#202630"),
                (QtGui.QPalette.Text, "#e4edf5"),
                (QtGui.QPalette.Button, "#343b46"),
                (QtGui.QPalette.ButtonText, "#e4edf5"),
                (QtGui.QPalette.Highlight, "#3479b7"),
                (QtGui.QPalette.HighlightedText, "#ffffff")):
            palette.setColor(role, QtGui.QColor(color))
        for role in (QtGui.QPalette.Text, QtGui.QPalette.WindowText, QtGui.QPalette.ButtonText):
            palette.setColor(QtGui.QPalette.Disabled, role, QtGui.QColor("#818994"))
        QtWidgets.QApplication.setPalette(palette)

        state = AppState()
        state.mock = mock
        state.recorder = Recorder()
        state.replay = None
        state.phase = None
        self.state = state

        if mock:
            factory = lambda name: MockLink().port  # noqa: E731
        else:
            from .transport import SerialPort
            factory = SerialPort
        self.ctrl = Controller(state, factory, mock=mock, parent=self)

        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(6, 6, 6, 6)
        self.setCentralWidget(central)

        # ---------- 顶栏 ----------
        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(QtWidgets.QLabel("端口"))
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(160)
        self.port_combo.addItems(self.ctrl.list_ports())
        bar.addWidget(self.port_combo)
        self.refresh_btn = QtWidgets.QPushButton("刷新")
        self.refresh_btn.clicked.connect(self._refresh_ports)
        bar.addWidget(self.refresh_btn)
        self.connect_btn = QtWidgets.QPushButton("连接")
        self.connect_btn.clicked.connect(self._on_connect_toggle)
        bar.addWidget(self.connect_btn)
        self.top_status = QtWidgets.QLabel("未连接")
        self.top_status.setObjectName("topStatus")
        bar.addWidget(self.top_status, 1)
        self.stop_btn = QtWidgets.QPushButton("STOP")
        self.stop_btn.setObjectName("stopButton")
        self.stop_btn.setToolTip("全局停止：独立最高优先级，立即作废会话")
        self.stop_btn.clicked.connect(lambda: self.ctrl.request("STOP"))
        bar.addWidget(self.stop_btn)
        root.addLayout(bar)

        # ---------- 横幅 ----------
        self.mock_banner = QtWidgets.QLabel("⚠ 模拟设备模式：数据为本地模拟，不连接任何硬件")
        self.mock_banner.setObjectName("mockBanner")
        self.mock_banner.setVisible(mock)
        root.addWidget(self.mock_banner)
        self.replay_banner = QtWidgets.QLabel("⏵ 离线回放模式：仅驱动显示，通信已禁用")
        self.replay_banner.setObjectName("replayBanner")
        self.replay_banner.setVisible(False)
        root.addWidget(self.replay_banner)

        # ---------- 页面 ----------
        self.tabs = QtWidgets.QTabWidget()
        self.motion_panel = MotionPanel(state, self.ctrl)
        self.params_dialog = QtWidgets.QDialog(self)
        self.params_dialog.setWindowTitle("参数设置")
        self.params_dialog.resize(1050, 760)
        params_layout = QtWidgets.QVBoxLayout(self.params_dialog)
        self.params_panel = ParametersPanel(state, self.ctrl)
        params_layout.addWidget(self.params_panel)
        self.motion_panel.params_btn.clicked.connect(self._show_parameters)
        self.diag_panel = DiagnosticsPanel(state, self.ctrl)
        self.motion_panel.record_start_requested.connect(self.diag_panel.start_recording)
        self.motion_panel.record_stop_requested.connect(self.diag_panel.stop_recording)
        self.tabs.addTab(self.motion_panel, "控制台")
        self.tabs.addTab(self.diag_panel, "诊断与日志")
        root.addWidget(self.tabs, 1)

        # ---------- 菜单 ----------
        m_file = self.menuBar().addMenu("文件")
        act_imp = m_file.addAction("导入参数 JSON…")
        act_imp.triggered.connect(self.params_panel._on_import)
        act_exp = m_file.addAction("导出参数 JSON…")
        act_exp.triggered.connect(self.params_panel._on_export)
        m_file.addSeparator()
        act_rec = m_file.addAction("开始/停止记录")
        act_rec.triggered.connect(self.diag_panel._on_record)
        act_quit = m_file.addAction("退出")
        act_quit.triggered.connect(self.close)
        m_help = self.menuBar().addMenu("帮助")
        act_about = m_help.addAction("关于")
        act_about.triggered.connect(self._about)

        self.ctrl.changed.connect(self._refresh_top)
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(500)
        self._timer.timeout.connect(self._refresh_top)
        self._timer.start()

        self.setStyleSheet(_STYLESHEET)

        # ---------- 启动连接 ----------
        # auto_connect=False 仅供测试：不产生通信线程，
        # 避免 pytest teardown 销毁 Qt 对象时线程仍在发信号导致崩溃。
        if auto_connect:
            if replay:
                QtCore.QTimer.singleShot(0, lambda: self.ctrl.load_replay(replay))
            elif port:
                QtCore.QTimer.singleShot(0, lambda: self.ctrl.connect_port(port))
            elif mock:
                QtCore.QTimer.singleShot(0,
                    lambda: self.ctrl.connect_port(MOCK_PORT_NAME))

    # ------------------------------------------------------------------
    def _show_parameters(self) -> None:
        self.params_dialog.show()
        self.params_dialog.raise_()
        self.params_dialog.activateWindow()

    def _refresh_ports(self) -> None:
        cur = self.port_combo.currentText()
        self.port_combo.clear()
        self.port_combo.addItems(self.ctrl.list_ports())
        i = self.port_combo.findText(cur)
        if i >= 0:
            self.port_combo.setCurrentIndex(i)

    def _on_connect_toggle(self) -> None:
        if self.state.connected or self.state.connecting:
            self.ctrl.disconnect()
        else:
            name = self.port_combo.currentText()
            if name:
                self.ctrl.connect_port(name)

    def _refresh_top(self) -> None:
        s = self.state
        self.replay_banner.setVisible(s.view_only)
        if s.connected or s.connecting:
            if self.port_combo.findText(s.port_name) < 0:
                self.port_combo.addItem(s.port_name)
            self.port_combo.setCurrentText(s.port_name)
        self.port_combo.setEnabled(not (s.connected or s.connecting or s.view_only))
        self.refresh_btn.setEnabled(not (s.connected or s.connecting or s.view_only))
        if s.connected:
            self.connect_btn.setText("断开")
            st = s.state()
            label = st.value if st and s.proto_ok else s.connection_label()
            if s.connection_issue:
                label = s.connection_issue if s.proto_ok else "协议不匹配 · " + s.connection_issue
            elif s.stale:
                label = "状态过期（已尝试 STOP）"
            elif st == State.PAUSED:
                label = "已暂停（目标超时）"
            elif s.busy:
                label += " · 设备忙"
            self.top_status.setText(f"{s.port_name} · {label}")
        else:
            self.connect_btn.setText("连接" if not s.connecting else "连接中…")
            self.top_status.setText(s.last_disconnect_reason or "未连接")
        live = s.connected and s.proto_ok and not s.view_only
        self.stop_btn.setEnabled(live)

    def _about(self) -> None:
        QtWidgets.QMessageBox.about(
            self, "关于",
            f"RCM EndoHolder 实时控制台 v{__version__}\n\n"
            f"协议版本：{self.state.info.proto if self.state.info else 2}\n"
            "计划依据：docs/superpowers/plans/2026-12-01-realtime-gui-plan.md\n"
            "协议契约：docs/realtime_protocol_v2.md")

    # ------------------------------------------------------------------
    def closeEvent(self, ev) -> None:
        rec = getattr(self.state, "recorder", None)
        if rec is not None and rec.recording:
            rec.stop()
        if self.state.connected:
            # 退出时发 STOP，有限等待后停止通信线程
            self.ctrl.request("STOP")
            QtCore.QThread.msleep(250)
            self.ctrl.disconnect("应用退出")
            if not self.ctrl.comms.wait(1500):
                # 兜底：线程未在时限内退出时强制终止，
                # 防止 QThread 销毁时仍在运行导致的访问违例崩溃
                self.ctrl.comms.terminate()
        super().closeEvent(ev)


_STYLESHEET = """
QWidget { font-size: 13px; }
#stopButton {
    background: #c62828; color: white; font-size: 16px; font-weight: bold;
    border-radius: 6px; padding: 8px 28px;
}
#stopButton:hover { background: #e53935; }
#stopButton:disabled { background: #5a3030; color: #999; }
#statusBig { font-size: 22px; font-weight: bold; color: #d9e8ff; }
#hintLabel { color: #e8c8a0; }
#busyLabel { color: #ffd166; font-weight: bold; }
#topStatus { color: #d9e8ff; }
#chipOn { background: #1f6f43; color: #d0f0dc; border-radius: 8px; padding: 2px 10px; }
#chipOff { background: #3a3f46; color: #8a9098; border-radius: 8px; padding: 2px 10px; }
#mockBanner { background: #5a4a10; color: #ffe08a; padding: 4px 10px; border-radius: 4px; }
#replayBanner { background: #10405a; color: #9adcff; padding: 4px 10px; border-radius: 4px; }
#dirtyLabel { color: #ffb74d; }
#paramStatus { font-weight: bold; }
#loadValue { font-size: 18px; font-weight: bold; color: #d9e8ff; }
#poseValue { font-size: 16px; font-weight: bold; }
#infoLabel { color: #c8d8e8; }
QGroupBox { font-weight: bold; margin-top: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
"""
