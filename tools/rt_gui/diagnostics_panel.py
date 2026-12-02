"""诊断与日志面板：连接信息、原始收发监视、DEBUG 透传、事件日志、记录与回放控制。"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Dict, Optional

from PySide6 import QtCore, QtGui, QtWidgets

from .models import AppState, State
from .recording import ReplayReader

MAX_LOG_LINES = 2000
MAX_EVENT_ROWS = 500
REPLAY_STEP_MS = 100


class DiagnosticsPanel(QtWidgets.QWidget):
    """依赖 ctrl 鸭子类型：request/set_*/connect_port/disconnect/load_replay/
    changed Signal/event_log Signal（(kind, payload)）。"""

    def __init__(self, state: AppState, ctrl, parent=None):
        super().__init__(parent)
        self.state = state
        self.ctrl = ctrl
        self._replay_timer = QtCore.QTimer(self)
        self._replay_timer.setInterval(REPLAY_STEP_MS)
        self._replay_timer.timeout.connect(self._replay_step)

        root = QtWidgets.QVBoxLayout(self)
        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        root.addWidget(split, 1)

        # ---------- 顶部：连接信息 + 记录/回放 ----------
        top = QtWidgets.QWidget()
        tl = QtWidgets.QGridLayout(top)
        self.info_lbl = QtWidgets.QLabel("未连接")
        self.info_lbl.setObjectName("infoLabel")
        self.info_lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        tl.addWidget(self.info_lbl, 0, 0, 1, 4)

        self.rec_btn = QtWidgets.QPushButton("开始记录")
        self.rec_btn.clicked.connect(self._on_record)
        self.rec_dir_lbl = QtWidgets.QLabel("记录：未开始")
        self.rec_dir_lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        tl.addWidget(self.rec_btn, 1, 0)
        tl.addWidget(self.rec_dir_lbl, 1, 1, 1, 3)

        self.replay_btn = QtWidgets.QPushButton("载入回放目录…")
        self.replay_btn.clicked.connect(self._on_load_replay)
        self.replay_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.replay_slider.setEnabled(False)
        self.replay_slider.valueChanged.connect(self._replay_jump)
        self.play_btn = QtWidgets.QPushButton("播放")
        self.play_btn.setEnabled(False)
        self.play_btn.clicked.connect(self._on_play)
        self.replay_lbl = QtWidgets.QLabel("回放：未载入")
        tl.addWidget(self.replay_btn, 2, 0)
        tl.addWidget(self.replay_slider, 2, 1)
        tl.addWidget(self.play_btn, 2, 2)
        tl.addWidget(self.replay_lbl, 2, 3)
        split.addWidget(top)

        # ---------- 原始收发监视 ----------
        mon_box = QtWidgets.QGroupBox("原始收发监视")
        mv = QtWidgets.QVBoxLayout(mon_box)
        self.monitor = QtWidgets.QPlainTextEdit()
        self.monitor.setReadOnly(True)
        self.monitor.setMaximumBlockCount(MAX_LOG_LINES)
        self.monitor.setFont(QtGui.QFont("Consolas", 9))
        mv.addWidget(self.monitor)
        mrow = QtWidgets.QHBoxLayout()
        self.hex_in = QtWidgets.QLineEdit()
        self.hex_in.setPlaceholderText("十六进制原始帧，例如 FF FF 01 02 01 FB；退出请用 +++ 按钮")
        self.hex_in.returnPressed.connect(self._on_send_hex)
        self.hex_send_btn = QtWidgets.QPushButton("发送")
        self.hex_send_btn.clicked.connect(self._on_send_hex)
        self.debug_btn = QtWidgets.QPushButton("进入调试模式")
        self.debug_btn.clicked.connect(lambda: self.ctrl.request("DEBUG"))
        self.debug_exit_btn = QtWidgets.QPushButton("+++ 退出")
        self.debug_exit_btn.clicked.connect(lambda: self.ctrl.request("DEBUG_EXIT"))
        self.export_btn = QtWidgets.QPushButton("导出原始日志…")
        self.export_btn.clicked.connect(self._on_export_log)
        mrow.addWidget(self.hex_in, 1)
        mrow.addWidget(self.hex_send_btn)
        mrow.addWidget(self.debug_btn)
        mrow.addWidget(self.debug_exit_btn)
        mrow.addWidget(self.export_btn)
        mv.addLayout(mrow)
        split.addWidget(mon_box)

        # ---------- 事件日志 ----------
        ev_box = QtWidgets.QGroupBox("事件日志（ACK/ERR/EVT/参数/连接/溢出）")
        evl = QtWidgets.QVBoxLayout(ev_box)
        self.events_list = QtWidgets.QListWidget()
        self.events_list.setMaximumHeight(160)
        evl.addWidget(self.events_list)
        split.addWidget(ev_box)

        self.ctrl.changed.connect(self.refresh)
        if hasattr(self.ctrl, "event_log"):
            self.ctrl.event_log.connect(self._on_log)
        self.refresh()

    # ------------------------------------------------------------------
    # 记录
    def _on_record(self) -> None:
        rec = getattr(self.state, "recorder", None)
        if rec is not None and rec.recording:
            self.stop_recording()
        else:
            self.start_recording()

    def start_recording(self) -> None:
        rec = getattr(self.state, "recorder", None)
        if rec is None or rec.recording or self.state.view_only:
            return
        logs = Path(__file__).resolve().parent / "logs"
        meta = {"device": self.state.port_name or "?",
                "boot": self.state.info.boot if self.state.info else None,
                "param_rev": self.state.params.rev if self.state.params else None,
                "initial_params": (dict(self.state.params.values)
                                   if self.state.params else None)}
        if rec.start(logs, meta):
            self.state.recording_directory = str(rec._dir)
            # Starting mid-session must retain the calibration basis used by alpha.
            if self.state.params is not None:
                rec.write_params(self.state.params)
            if self.state.calibration is not None:
                rec.write_calibration(self.state.calibration)
            if self.state.snapshot is not None:
                rec.enqueue_snapshot(self.state.snapshot)
        self.ctrl.changed.emit()

    def stop_recording(self) -> None:
        rec = getattr(self.state, "recorder", None)
        if rec is None or not rec.recording:
            return
        directory = rec.stop()
        if directory is not None:
            self.state.recording_directory = str(directory)
        self.ctrl.changed.emit()

    # ------------------------------------------------------------------
    # 回放
    def _on_load_replay(self) -> None:
        path = QtWidgets.QFileDialog.getExistingDirectory(self, "选择记录目录")
        if not path:
            return
        try:
            self.ctrl.load_replay(path)
        except (OSError, ValueError) as e:
            self.replay_lbl.setText(f"回放载入失败：{e}")
            return
        reader: Optional[ReplayReader] = getattr(self.state, "replay", None)
        self.replay_lbl.setText(f"回放：{path}（{reader.snapshot_count()} 帧）"
                                if reader else "回放载入失败")
        self.replay_slider.setEnabled(reader is not None)
        if reader is not None:
            self.replay_slider.setRange(0, max(reader.snapshot_count() - 1, 0))
            self.replay_slider.setValue(0)
            self._apply_replay_frame(0)
        self.play_btn.setEnabled(reader is not None)

    def _on_play(self) -> None:
        if self._replay_timer.isActive():
            self._replay_timer.stop()
            self.play_btn.setText("播放")
            return
        if self.replay_slider.value() >= self.replay_slider.maximum():
            self.replay_slider.setValue(0)
        self._replay_timer.start()
        self.play_btn.setText("暂停")

    def _replay_step(self) -> None:
        i = self.replay_slider.value() + 1
        if i > self.replay_slider.maximum():
            self._replay_timer.stop()
            self.play_btn.setText("播放")
            return
        self.replay_slider.setValue(i)

    def _replay_jump(self, i: int) -> None:
        self._apply_replay_frame(i)

    def _apply_replay_frame(self, i: int) -> None:
        reader: Optional[ReplayReader] = getattr(self.state, "replay", None)
        if reader is None:
            return
        snap = reader.snapshot_at(i)
        if snap is not None:
            self.state.snapshot = snap
            self.ctrl.changed.emit()

    # ------------------------------------------------------------------
    # 原始帧收发
    def _on_send_hex(self) -> None:
        text = self.hex_in.text()
        if not text:
            return
        if not self.state.debug_mode:
            return
        try:
            data = bytes.fromhex(text)
        except ValueError:
            self._on_log("recorder", {"event": "发送失败", "reason": "请输入成对的十六进制字节"})
            return
        if data:
            self.hex_in.clear()
            self.ctrl.request("DEBUG_RAW", data=data)

    def _on_export_log(self) -> None:
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出原始日志", "rt_raw_log.txt", "文本 (*.txt)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.monitor.toPlainText())
        except OSError as e:
            self.replay_lbl.setText(f"导出失败：{e}")

    # ------------------------------------------------------------------
    def _on_log(self, kind: str, payload: Any) -> None:
        if kind in ("rx", "tx"):
            line = str(payload)
            color = "#6fb3ff" if kind == "rx" else "#a8e0a0"
            self.monitor.appendHtml(
                f'<span style="color:{color}">{"←RX" if kind == "rx" else "TX→"} '
                f'{_escape(line)}</span>')
        elif kind in ("ack", "err", "evt", "info", "raw", "parse_drop",
                      "request_timeout", "busy", "retry", "reboot",
                      "proto_mismatch", "stale", "debug_ready", "debug_exited",
                      "disconnected", "connected", "recorder", "params",
                      "calibration", "fault", "stopped", "ready", "phase",
                      "session_invalid", "target_rejected"):
            text = _event_text(kind, payload)
            if self.events_list.count() >= MAX_EVENT_ROWS:
                self.events_list.takeItem(self.events_list.count() - 1)
            self.events_list.insertItem(0, text)

    # ------------------------------------------------------------------
    def refresh(self) -> None:
        s = self.state
        parts = []
        if s.port_name:
            parts.append(f"端口 {s.port_name}")
        if s.connected:
            parts.append("已连接")
        elif s.connecting:
            parts.append("连接中…")
        else:
            parts.append("未连接")
        if s.last_disconnect_reason:
            parts.append(f"断开原因：{s.last_disconnect_reason}")
        info = s.info
        if info is not None:
            parts.append(f"proto={info.proto} boot={info.boot} "
                         f"session={info.session} state={info.state}")
            parts.append("cap=" + ",".join(sorted(info.caps)))
            if info.proto != 2:
                parts.append("⚠ 协议不匹配")
        if s.stats:
            st = s.stats
            parts.append(f"RX {st.get('rx_rate', 0):.0f} B/s · TX "
                         f"{st.get('tx_rate', 0):.0f} B/s · 丢弃 "
                         f"{st.get('dropped', 0)} · 待发 {st.get('pending', 0)}")
        self.info_lbl.setText("  |  ".join(parts))

        rec = getattr(s, "recorder", None)
        active = bool(rec is not None and rec.recording)
        self.rec_btn.setText("停止记录" if active else "开始记录")
        if active:
            self.rec_dir_lbl.setText(f"记录中：{s.recording_directory or rec._dir}（丢弃 {rec.dropped}）")
        elif rec is not None and rec.failed_reason:
            self.rec_dir_lbl.setText(f"记录失败：{rec.failed_reason}")
        elif s.recording_directory:
            self.rec_dir_lbl.setText(f"记录已停止：{s.recording_directory}")
        else:
            self.rec_dir_lbl.setText("记录：未开始")
        self.rec_btn.setEnabled(rec is not None and (active or not s.view_only))

        st = s.state()
        stopped = st in {State.IDLE, State.HOLD}
        self.debug_btn.setEnabled(s.connected and s.proto_ok and stopped
                                  and not s.view_only and not s.debug_mode)
        self.debug_exit_btn.setEnabled(s.debug_mode)
        self.hex_in.setEnabled(s.debug_mode)
        self.hex_send_btn.setEnabled(s.debug_mode)
        if s.debug_mode:
            self.info_lbl.setText(self.info_lbl.text() + "  |  ⚠ 调试透传模式：仅转发原始帧")
        self.replay_btn.setEnabled(not s.connected or not s.recorder
                                   or True)


def _escape(s: str) -> str:
    return (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def _event_text(kind: str, payload: Any) -> str:
    t = time.strftime("%H:%M:%S")
    if isinstance(payload, dict):
        if kind == "err":
            return (f"[{t}] ERR {payload.get('cmd', '?')} "
                    f"{payload.get('code', '?')} "
                    f"{payload.get('extra', '')}".strip())
        if kind == "ack":
            return (f"[{t}] ACK {payload.get('cmd', '?')} "
                    f"{payload.get('action', '?')} "
                    f"{payload.get('extra', '')}".strip())
        if kind == "evt":
            fields = " ".join(f"{k}={v}" for k, v in payload.items()
                              if k not in ("name",))
            return f"[{t}] EVT {payload.get('name', '?')} {fields}".strip()
        if kind == "info":
            return (f"[{t}] INFO proto={payload.get('proto')} "
                    f"boot={payload.get('boot')} state={payload.get('state')}")
        if kind == "fault":
            return f"[{t}] 故障 {payload.get('fault', '?')}"
        if kind == "params":
            return f"[{t}] 参数生效 rev={payload.get('rev', '?')}"
        if kind == "phase":
            return f"[{t}] 阶段 {payload.get('name', '?')}"
        if kind == "disconnected":
            return f"[{t}] 断开：{payload.get('reason', '')}"
        if kind == "recorder":
            return f"[{t}] 记录：{payload.get('event', '')} {payload.get('reason', '')}"
        return f"[{t}] {kind} {payload}"
    return f"[{t}] {kind} {payload}"
