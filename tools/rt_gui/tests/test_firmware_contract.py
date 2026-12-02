"""Regressions against firmware V2, not the GUI mock's historical wire format."""
from dataclasses import replace
import csv
import json

import pytest

from rt_gui.models import ParamsSnapshot, Pose, Snapshot, State, cable_from_line, state_from_line
from rt_gui.protocol import encode_param_set, parse_line, LineSplitter
from rt_gui.mock_device import MockDevice
from rt_gui.recording import Recorder, ReplayReader
from rt_gui.session import Session
from rt_gui.transport import Outbox, CommsThread
from rt_gui.window import MainWindow


CABLE = (
    "CABLE,42,p=2000/-2001/2002/2003,goal=2072/2073/2074/2075,"
    "speed=1/-2/3/4,signed_load=60/-58/62/61,load=60/58/62/61,"
    "load_filtered=59.5/58.5/62.5/61.5,alpha=1/-1/0.5/1.5,"
    "comp_mm=1/-1/0.5/1.5,learn_state=MONITOR/RELEASE/TIGHTEN/MONITOR,"
    "learn_allowed=1/0/1/1,freeze_reason=NONE/MOVING/NONE/NONE,"
    "fresh_mask=15,age_ms=0/1/2/3,voltage=120/121/122/123,"
    "temp=25/26/27/28,status=0/1/2/4,moving=0/1/0/1"
)


def test_firmware_arrays_and_per_axis_hardware():
    c = cable_from_line(parse_line(CABLE))
    assert c.p == (2000, -2001, 2002, 2003)
    assert c.load_filtered == (59.5, 58.5, 62.5, 61.5)
    assert c.alpha == (1, -1, .5, 1.5)
    assert c.voltage == (120, 121, 122, 123)  # protocol units: 0.1 V
    assert c.temp == (25, 26, 27, 28)
    assert c.status == (0, 1, 2, 4)
    assert c.moving == (0, 1, 0, 1)


def test_parameter_arrays_match_firmware_in_both_directions():
    p = ParamsSnapshot.from_lines([parse_line(
        "PARAM,1,rev=2,length_sign=-1/-1/1/1,Lfixed=0/1.5/2.25/3")])
    assert p.get("length_sign") == [-1, -1, 1, 1]
    assert p.get("Lfixed") == [0, 1.5, 2.25, 3]
    assert encode_param_set(2, 2, {"Lfixed": [0, 1.5, 2.25, 3]}) == (
        b"PARAM_SET,2,2,Lfixed=0/1.5/2.25/3\n")


def test_mock_emits_firmware_array_format():
    d = MockDevice()
    m = parse_line(d._cable_line())
    for key in ("p", "goal", "speed", "load", "alpha", "voltage", "temp", "status", "moving"):
        assert len(m.fields[key].split("/")) == 4, key
    assert ",length_sign=-1/-1/-1/-1," in ",".join(d._param_lines(1))


def test_per_axis_recording_roundtrip(tmp_path):
    c = cable_from_line(parse_line(CABLE))
    snap = Snapshot(sample_id=42, host_time_ms=1, cable=c, step_position=-25)
    r = Recorder()
    assert r.start(tmp_path, {})
    r.enqueue_snapshot(snap)
    directory = r.stop()
    replay = ReplayReader(directory).snapshot_at(0)
    assert replay.cable.voltage == (120, 121, 122, 123)
    assert replay.cable.status == (0, 1, 2, 4)
    assert replay.step_position == -25


@pytest.fixture
def bridge(qtbot):
    w = MainWindow(mock=True, auto_connect=False)
    qtbot.addWidget(w)
    w.state.connected = w.state.proto_ok = True
    box = Outbox()
    s = Session(box, w.ctrl._on_event)
    s.on_connected()
    w.ctrl.comms.request = s.request
    w.ctrl.comms.set_target_source = s.set_target_source
    w.ctrl.comms.stop_target_source = s.stop_target_source
    w.ctrl.comms.set_target_enabled = s.set_target_enabled
    s.on_line("STATE,1,boot=1,session=1,state=RUN,zero_valid=1,q_ref=0/0/0,fault=NONE")
    yield w, s, box
    w.state.connected = False
    w.close()


def test_source_state_buttons_and_stop_disable_sending(bridge):
    w, s, box = bridge
    w.motion_panel.src_combo.setCurrentIndex(2)
    assert w.state.target_source == "circle"
    assert w.state.target_source_active
    assert w.motion_panel.src_stop_btn.isEnabled()
    assert not w.motion_panel.x_box.isEnabled()
    w.motion_panel.send_toggle.setChecked(True)
    w.motion_panel.src_stop_btn.click()
    assert not s.target_enabled
    assert not w.motion_panel.send_toggle.isChecked()
    assert box._target is None
    w.motion_panel.src_combo.setCurrentIndex(0)
    assert w.motion_panel.x_box.isEnabled()


def test_phase_and_fault_payload_reach_ui_and_log(bridge):
    w, s, _ = bridge
    s.on_line("EVT,5,PHASE,name=CALIBRATING")
    assert w.state.phase == "CALIBRATING"
    assert w.state.events[-1]["name"] == "CALIBRATING"
    s.on_line("STATE,2,boot=1,session=0,state=FAULT,fault=HARD_LOAD,reset_allowed=1")
    assert w.state.current_fault().fault == "HARD_LOAD"
    assert "HARD_LOAD" in str(w.state.events)
    assert "故障" in w.motion_panel.hint_lbl.text()


def test_torque_tracks_matching_applied_reply_and_survives_stop(bridge):
    w, s, _ = bridge
    s.request("TORQUE", on=True)
    seq = s.seq
    s.on_line(f"ACK,{seq},TORQUE,APPLIED")
    assert w.state.torque_on is True
    s.on_line("EVT,8,STOPPED,reason=USER")
    assert w.state.torque_on is True  # STOP holds; it does not switch torque off.
    s.request("TORQUE", on=False)
    s.on_line(f"ERR,{s.seq},TORQUE,NOT_READY")
    assert w.state.torque_on is True
    s.request("TORQUE", on=False)
    s.on_line(f"ACK,{s.seq},TORQUE,APPLIED")
    assert w.state.torque_on is False


def test_debug_bytes_pass_only_after_ready(bridge):
    w, s, box = bridge
    raw = bytes.fromhex("FF FF 01 02 01 FB")
    assert not s.request("DEBUG_RAW", data=raw)
    s.on_line("EVT,1,DEBUG_READY")
    w.diag_panel.hex_in.setText("FF FF 01 02 01 FB")
    w.diag_panel.hex_send_btn.click()
    assert box.take_debug() == raw
    assert not s.request("TARGET")
    assert s.request("DEBUG_EXIT")
    assert box.take_debug() == b"+++\n"


def test_zero_and_hold_describe_reference_not_motion(bridge):
    w, s, _ = bridge
    assert "设零" in w.motion_panel.btn_zero.text()
    s.on_line("STATE,2,state=HOLD,session=0,zero_valid=1,fault=NONE")
    assert "无需重新 ZERO" in w.motion_panel.hint_lbl.text()
    s.on_line("STATE,3,state=HOLD,session=0,zero_valid=0,fault=NONE")
    assert "物理零位" in w.motion_panel.hint_lbl.text()


def test_firmware_cable_displays_correct_channel(bridge):
    w, s, _ = bridge
    s.on_line("STATE,42,state=RUN,session=1,fault=NONE")
    s.on_line(CABLE)
    table = w.motion_panel.motor_table
    assert "12.10" in table.item(1, 0).toolTip()
    assert "26.0" in table.item(1, 0).toolTip()
    assert "0001" in table.item(1, 0).toolTip()
    assert table.item(1, 2).text() == "-2001"
    assert table.item(1, 1).text() == "2073"


def test_ready_calibration_rows_without_end_publish_once(bridge):
    w, s, _ = bridge
    s.on_line("EVT,5,READY,session=1")
    for i in range(1, 5):
        s.on_line(f"CAL,5,rev=3,axis={i},c0_mm=1,g_cal=2072,p_cal=2050,load=60,t_us=1000")
    assert w.state.calibration.rev == 3
    assert len(w.state.calibration.axes) == 4
    assert [a.axis for a in w.state.calibration.axes] == [1, 2, 3, 4]
    s.on_line("END,5")
    assert sum(e["kind"] == "calibration" for e in w.state.events) == 1


def test_typed_events_record_as_json(bridge, tmp_path):
    w, s, _ = bridge
    assert w.state.recorder.start(tmp_path, {})
    s.on_line("EVT,5,PHASE,name=CALIBRATING")
    s.on_line("ACK,5,START,ACCEPTED")
    s.on_line("STATE,2,state=FAULT,fault=HARD_LOAD")
    path = w.state.recorder.stop()
    events = [json.loads(line) for line in (path / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    assert any(e["kind"] == "phase" and e["name"] == "CALIBRATING" for e in events)
    assert any(e["kind"] == "ack" and e["cmd"] == "START" for e in events)
    assert any(e["kind"] == "fault" and e["fault"] == "HARD_LOAD" for e in events)


def test_fractional_fixed_lengths_survive_parameter_editor(bridge):
    w, s, _ = bridge
    s.on_line("STATE,2,state=HOLD,session=0,zero_valid=1,fault=NONE")
    s.on_line("PARAM,6,rev=3,Lfixed=0/1.5/2.25/3")
    s.on_line("END,6")
    row = w.params_panel._rows["Lfixed"]
    assert row.value() == [0, 1.5, 2.25, 3]
    assert not row.is_dirty(w.state.params)


def test_new_start_reseeds_previous_target(bridge):
    w, s, _ = bridge
    s.set_target(9, 0, 0)
    s.request("STOP")
    s.on_line("STATE,2,state=HOLD,session=0,q_ref=3/0/0,zero_valid=1,fault=NONE")
    s.on_line("EVT,5,STARTING,session=2")
    s.on_line("EVT,5,READY,session=2")
    s.on_line("STATE,3,state=RUN,session=2,q_ref=0/0/0,zero_valid=1,fault=NONE")
    assert s.pending_target == Pose(0, 0, 0)
    assert w.state.pending_target == (0, 0, 0)


def test_initial_exports_are_serialized():
    box = Outbox()
    s = Session(box, lambda *args: None)
    s.on_connected()
    box.next_out()
    s.on_line("INFO,1,proto=2,boot=1,session=0,state=IDLE,cap=CAL_GET")
    param_request = box.next_out()
    assert param_request.startswith(b"PARAM_GET,")
    assert box.next_out() is None
    seq = int(param_request.split(b",")[1])
    s.on_line(f"PARAM,{seq},rev=1,load_target=60")
    s.on_line(f"END,{seq}")
    assert box.next_out().startswith(b"CAL_GET,")


def test_tension_plot_uses_seconds_and_does_not_duplicate_samples(bridge):
    w, s, _ = bridge
    s.on_line("STATE,42,state=RUN,session=1,fault=NONE")
    s.on_line(CABLE)
    panel = w.motion_panel.load_chart
    n = len(panel._load_bufs[0].t)
    panel.refresh(w.state)
    panel.refresh(w.state)
    assert len(panel._load_bufs[0].t) == n
    xs, ys = panel.load_curves[0].getData()
    lo, hi = panel.viewRange()[0]
    assert lo <= xs[-1] <= hi
    assert ys[-1] == 59.5


def test_firmware_timestamps_are_uint64():
    timestamp = 4_294_967_296
    cal = parse_line(f"CAL,5,rev=3,axis=1,c0_mm=1,g_cal=2072,p_cal=2050,load=60,t_us={timestamp}")
    assert cal is not None
    assert cal.t_us == timestamp
    state = state_from_line(parse_line(f"STATE,1,state=RUN,t_us={timestamp}"), 1)
    assert state.t_us == timestamp


def test_debug_binary_rx_and_split_exit(qtbot):
    thread = CommsThread()
    session = Session(Outbox(), lambda *args: None)
    session.on_connected()
    splitter = LineSplitter()
    received = []
    thread.sig_rx_line.connect(received.append)
    thread._receive_data(session, splitter, b"EVT,1,DEBUG_READY\n\xff\xff\x01\x02\x00\xfc")
    assert session.debug_mode
    assert any("FF FF 01 02 00 FC" in line for line in received)
    thread._receive_data(session, splitter, b"EVT,0,DEBUG_EX")
    thread._receive_data(session, splitter, b"ITED\nSTATE,1,state=IDLE\n")
    assert not session.debug_mode
    assert session.last_snapshot.state == State.IDLE
