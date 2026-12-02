"""诊断与日志页 UI 测试：记录开关、调试透传、原始日志、事件列表。"""

from __future__ import annotations

from rt_gui.models import DeviceInfo, Snapshot, State
from rt_gui.diagnostics_panel import DiagnosticsPanel


def _panel(qtbot, state, ctrl):
    p = DiagnosticsPanel(state, ctrl)
    qtbot.addWidget(p)
    return p


def test_info_label_parts(qtbot, state_with_recorder, fake_ctrl):
    p = _panel(qtbot, state_with_recorder, fake_ctrl)
    s = state_with_recorder
    s.connected = True
    s.port_name = "COM9"
    s.info = DeviceInfo(proto=2, boot=7, session=3, state="RUN",
                        caps=frozenset({"TARGET", "STOP"}))
    p.refresh()
    assert "COM9" in p.info_lbl.text()
    assert "proto=2" in p.info_lbl.text() and "boot=7" in p.info_lbl.text()


class _StubRecorder:
    def __init__(self):
        self.recording = False
        self.failed_reason = None
        self.dropped = 0
        self._dir = None
        self.started_dir = None
        self.stopped = False

    def start(self, base_dir, meta):
        self.recording = True
        self.started_dir = base_dir
        self._dir = base_dir / "stub"
        return True

    def write_params(self, params):
        self.params = params

    def write_calibration(self, calibration):
        self.calibration = calibration

    def stop(self):
        self.recording = False
        self.stopped = True
        return self._dir


def test_record_btn_toggles_recorder(qtbot, state_with_recorder, fake_ctrl):
    p = _panel(qtbot, state_with_recorder, fake_ctrl)
    stub = _StubRecorder()
    state_with_recorder.recorder = stub
    p.refresh()
    assert p.rec_btn.text() == "开始记录"
    p.rec_btn.click()
    assert stub.recording and stub.started_dir is not None
    p.refresh()
    assert p.rec_btn.text() == "停止记录"
    p.rec_btn.click()
    assert not stub.recording and stub.stopped


def test_debug_button_gating_and_request(qtbot, state_with_recorder, fake_ctrl):
    p = _panel(qtbot, state_with_recorder, fake_ctrl)
    s = state_with_recorder
    # 未连接：调试按钮禁用
    p.refresh()
    assert not p.debug_btn.isEnabled()
    s.connected = s.proto_ok = True
    s.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.IDLE)
    p.refresh()
    assert p.debug_btn.isEnabled()          # IDLE + 已连接
    p.debug_btn.click()
    assert fake_ctrl.requests[-1] == ("DEBUG", {})
    s.debug_mode = True
    p.refresh()
    assert p.debug_exit_btn.isEnabled()
    p.debug_exit_btn.click()
    assert fake_ctrl.requests[-1] == ("DEBUG_EXIT", {})


def test_hex_send_only_in_debug_mode(qtbot, state_with_recorder, fake_ctrl):
    p = _panel(qtbot, state_with_recorder, fake_ctrl)
    s = state_with_recorder
    p.refresh()
    assert not p.hex_send_btn.isEnabled()
    s.debug_mode = True
    p.refresh()
    assert p.hex_send_btn.isEnabled()
    p.hex_in.setText("FF FF 01 02 01 FB")
    p.hex_send_btn.click()
    assert fake_ctrl.requests[-1] == ("DEBUG_RAW", {"data": bytes.fromhex("FF FF 01 02 01 FB")})
    count = len(fake_ctrl.requests)
    p.hex_in.setText("M1 G0")
    p.hex_send_btn.click()
    assert len(fake_ctrl.requests) == count
    assert "十六进制" in p.events_list.item(0).text()


def test_log_and_events_display(qtbot, state_with_recorder, fake_ctrl):
    p = _panel(qtbot, state_with_recorder, fake_ctrl)
    p._on_log("rx", "STATE,1,boot=1")
    p._on_log("tx", "TARGET,2,1,0,0,0,250")
    assert "STATE,1,boot=1" in p.monitor.toPlainText()
    assert "TARGET,2,1,0,0,0,250" in p.monitor.toPlainText()
    p._on_log("fault", {"fault": "HARD_LOAD"})
    assert p.events_list.count() >= 1
    assert "故障" in p.events_list.item(0).text()
