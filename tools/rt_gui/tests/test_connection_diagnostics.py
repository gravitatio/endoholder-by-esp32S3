"""Connection regressions using the legacy reply captured on COM16."""
import pytest

from rt_gui.session import Session
from rt_gui.transport import Outbox
from rt_gui.window import MainWindow


@pytest.fixture
def connection(qtbot):
    window = MainWindow(auto_connect=False)
    qtbot.addWidget(window)
    box = Outbox()
    now = [0.0]
    session = Session(box, window.ctrl._on_event, clock=lambda: now[0])
    window.ctrl._on_connected("COM16")
    session.on_connected()
    window.ctrl.comms.request = session.request
    yield window, session, box, now
    window.ctrl._on_disconnected("")
    window.close()


def test_open_port_without_telemetry_is_not_disconnected(connection):
    w, _, _, _ = connection
    assert w.state.connected
    assert "等待" in w.motion_panel.status_lbl.text()
    assert "串口已打开" in w.top_status.text()
    assert not w.motion_panel.btn_start.isEnabled()
    assert not w.motion_panel.send_toggle.isEnabled()


def test_port_selector_tracks_actual_connection(connection):
    w, _, _, _ = connection
    assert w.port_combo.currentText() == "COM16"
    assert not w.port_combo.isEnabled()
    w.ctrl._on_disconnected("test")
    assert w.port_combo.isEnabled()


@pytest.mark.parametrize("line", ["ERR,UNKNOWN", "RCM-ENDOHOLDER READY (STANDBY)", "OK,ZERO,PRESET"])
def test_legacy_reply_reports_firmware_mismatch(connection, line):
    w, session, box, _ = connection
    session.on_line(line)
    assert w.state.connected
    assert not w.state.proto_ok
    assert not session.proto_ok
    assert "旧版固件" in w.motion_panel.hint_lbl.text()
    assert "esp32s3_realtime" in w.motion_panel.hint_lbl.text()
    assert "协议不匹配" in w.top_status.text()
    assert not session.request("START")
    assert not session.request("ZERO")
    assert not w.motion_panel.send_toggle.isEnabled()
    while box.next_out() is not None:
        pass
    session.tick()
    assert box.next_out() is None


def test_no_response_explains_timeout_and_can_recover(connection):
    w, session, _, now = connection
    session.tick()
    now[0] = 1.1
    session.tick()
    now[0] = 2.2
    session.tick()
    assert "未收到 V2" in w.motion_panel.hint_lbl.text()
    session.on_line("INFO,1,proto=2,boot=1,session=0,state=IDLE,cap=TARGET")
    session.on_line("STATE,1,boot=1,session=0,state=IDLE,zero_valid=0,fault=NONE")
    assert w.state.proto_ok
    assert w.motion_panel.btn_zero.isEnabled()
    assert "未收到 V2" not in w.motion_panel.hint_lbl.text()


def test_v2_version_mismatch_blocks_backend_requests(connection):
    w, session, _, _ = connection
    session.on_line("INFO,1,proto=3,boot=1,session=0,state=IDLE,cap=TARGET")
    assert "协议不匹配" in w.top_status.text()
    assert not session.request("ZERO")
    assert not session.request("START")
