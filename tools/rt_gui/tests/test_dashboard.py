"""Merged console: layout, direct controls and truthful telemetry."""
from dataclasses import replace
import math

import pytest
from PySide6 import QtCore

from rt_gui.models import CableSample, ParamsSnapshot, Pose, Snapshot, State, now_ms
from rt_gui.motion_panel import MotionPanel
from rt_gui.window import MainWindow


def panel(qtbot, state, ctrl):
    state.connected = state.proto_ok = True
    state.snapshot = Snapshot(1, now_ms(), state=State.RUN, session=1)
    p = MotionPanel(state, ctrl)
    qtbot.addWidget(p)
    return p


@pytest.mark.parametrize("size", [(1500, 950), (1200, 800)])
def test_two_tabs_and_sketch_quadrants(qtbot, size):
    w = MainWindow(mock=True, auto_connect=False)
    qtbot.addWidget(w)
    w.resize(*size)
    w.show()
    qtbot.wait(30)
    assert [w.tabs.tabText(i) for i in range(w.tabs.count())] == ["控制台", "诊断与日志"]
    p = w.motion_panel
    motor, control, pose, load = [g.geometry() for g in
        (p.motor_group, p.control_group, p.pose_group, p.load_group)]
    assert motor.right() < pose.left()
    assert motor.bottom() < control.top()
    assert pose.bottom() < load.top()
    assert control.right() < load.left()
    assert w.width() <= size[0] and w.height() <= size[1]
    assert p.motor_table.columnWidth(1) >= 70
    p.params_btn.click()
    assert w.params_dialog.isVisible()
    assert w.params_panel.isVisible()
    w.params_dialog.close()
    assert not w.params_dialog.isVisible()


def test_slider_spin_sync_and_one_target_per_change(qtbot, state, fake_ctrl):
    state.params = ParamsSnapshot(rev=1, values={"run_radius_mm": 10, "run_yaw_limit_deg": 30})
    p = panel(qtbot, state, fake_ctrl)
    p.x_slider.setValue(350)
    assert p.x_box.value() == 3.5
    assert fake_ctrl.targets == [(3.5, 0, 0)]
    p.y_box.setValue(-2.25)
    assert p.y_slider.value() == -225
    assert len(fake_ctrl.targets) == 2
    p.refresh()
    assert len(fake_ctrl.targets) == 2
    p.x_slider.setValue(1000)
    assert math.hypot(*fake_ctrl.targets[-1][:2]) <= 10.00001
    assert p.x_box.value() == pytest.approx(fake_ctrl.targets[-1][0], abs=0.01)


@pytest.mark.parametrize("axis,limit", [("x", 30), ("y", 30), ("yaw", 180)])
def test_default_sliders_reach_requested_positive_and_negative_limits(qtbot, state, fake_ctrl, axis, limit):
    p = panel(qtbot, state, fake_ctrl)
    slider, box = getattr(p, axis + "_slider"), getattr(p, axis + "_box")
    assert (slider.minimum(), slider.maximum()) == (-limit * 100, limit * 100)
    assert fake_ctrl.targets == []
    for sign in (-1, 1):
        slider.setValue(sign * limit * 100)
        assert box.value() == sign * limit
        expected = [0, 0, 0]
        expected[("x", "y", "yaw").index(axis)] = sign * limit
        assert fake_ctrl.targets[-1] == tuple(expected)
    assert len(fake_ctrl.targets) == 2


def test_controls_follow_device_limits_without_sending(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    state.params = ParamsSnapshot(rev=1, values={"run_radius_mm": 5, "run_yaw_limit_deg": 120})
    p.refresh()
    assert (p.x_slider.minimum(), p.x_slider.maximum()) == (-500, 500)
    assert p.yaw_box.maximum() == 120
    assert fake_ctrl.targets == []
    p.yaw_slider.setValue(-10500)
    assert fake_ctrl.targets[-1] == (0, 0, -105)


def test_center_switches_to_manual_and_streams_zero_once(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    state.pending_target = (3, 2, 20)
    state.target_source = "circle"
    p.refresh()
    p.btn_center.click()
    assert fake_ctrl.sources[-1] == "manual"
    assert fake_ctrl.targets == [(0, 0, 0)]
    assert fake_ctrl.enabled[-1] is True
    assert state.pending_target == (0, 0, 0)
    assert fake_ctrl.requests == []  # Must never redefine ZERO.
    state.snapshot = replace(state.snapshot, state=State.HOLD)
    p.refresh()
    assert not p.btn_center.isEnabled()


@pytest.mark.parametrize("torque", [None, False, True])
def test_relax_always_disables_torque_and_stops_target_stream(qtbot, state, fake_ctrl, torque):
    p = panel(qtbot, state, fake_ctrl)
    state.torque_on = torque
    p.refresh()
    p.btn_torque.click()
    assert fake_ctrl.requests == [("TORQUE", {"on": False})]
    assert fake_ctrl.enabled[-1] is False
    assert "松弛" in p.btn_torque.text()


def test_motor_values_freshness_and_invalid_pose(qtbot, state, fake_ctrl, monkeypatch):
    p = panel(qtbot, state, fake_ctrl)
    monkeypatch.setattr("rt_gui.dashboard_widgets.now_ms", lambda: state.snapshot.host_time_ms)
    c = CableSample(2, p=(11, -22, 33, 44), goal=(21, 32, 43, 54),
                    load=(50, 60, 70, 80), fresh_mask=13, age_ms=("1", "300", "?", "2"))
    state.snapshot = replace(state.snapshot, sample_id=2, cable=c,
                             pose_valid=True, q_est=Pose(1, 2, -15))
    p.refresh()
    assert [p.motor_table.item(1, col).text() for col in range(4)] == ["ID 2", "32", "-22", "60"]
    assert "300" in p.motor_table.item(1, 4).text()
    assert "过期" in p.motor_table.item(1, 4).text()
    assert p.yaw_bar.value == -15
    state.snapshot = replace(state.snapshot, pose_valid=False, q_est=Pose(valid=False))
    p.refresh()
    assert p.yaw_bar.value is None
    assert "—" in p.yaw_value_lbl.text()


def test_load_history_deduplicates_and_breaks_stale_channel(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    c = CableSample(2, load_filtered=(59.5, 60, 65, 50), fresh_mask=13)
    state.snapshot = replace(state.snapshot, sample_id=2, cable=c)
    p.refresh()
    p.refresh()
    chart = p.load_chart
    assert len(chart._load_bufs[0].t) == 1
    assert chart.load_curves[0].getData()[1][-1] == 59.5
    assert math.isnan(chart.load_curves[1].getData()[1][-1])
    state.snapshot = replace(state.snapshot, boot=2, cable=replace(c, sample_id=1), sample_id=1)
    p.refresh()
    assert len(chart._load_bufs[0].t) == 1  # Clear old boot's history.


def test_zero_load_remains_visible_and_fault_samples_keep_updating(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    state.snapshot = replace(state.snapshot, sample_id=2, state=State.FAULT,
                             cable=CableSample(2, load_filtered=(0, 0, 0, 0), fresh_mask=15))
    p.refresh()
    chart = p.load_chart
    # A zero-load line must not sit exactly on the plot's clipping boundary.
    assert chart.viewRange()[1][0] < 0 < chart.viewRange()[1][1]
    state.snapshot = replace(state.snapshot, sample_id=3,
                             host_time_ms=state.snapshot.host_time_ms + 100,
                             cable=CableSample(3, load_filtered=(40, 60, 80, 100), fresh_mask=15))
    p.refresh()
    for i, curve in enumerate(chart.load_curves):
        assert list(curve.getData()[1]) == [0, (40, 60, 80, 100)[i]]


def test_load_chart_uses_runtime_limits_and_falls_back_for_old_firmware(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    state.params = ParamsSnapshot(1, dict(load_low=20, load_target=60, load_high=180,
                                          tension_low=50, tension_high=70))
    p.refresh()
    lines = p.load_chart.threshold_lines
    assert lines["load_low"].value() == 50
    assert lines["load_high"].value() == 70
    assert lines["load_pause"].value() == 180
    assert lines["load_pause"].isVisible()
    state.params = ParamsSnapshot(2, dict(load_low=20, load_target=60, load_high=150))
    p.refresh()
    assert lines["load_low"].value() == 20
    assert lines["load_high"].value() == 150
    assert not lines["load_pause"].isVisible()


def test_stale_and_replay_disable_all_motion_inputs(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    for mode in ("stale", "view_only"):
        setattr(state, mode, True)
        p.refresh()
        for control in (p.x_slider, p.yaw_slider, p.btn_center, p.btn_torque, p.send_toggle):
            assert not control.isEnabled()
        p._on_drag(2, 3)
        setattr(state, mode, False)
    assert fake_ctrl.targets == []


def test_refresh_does_not_replace_uncommitted_number(qtbot, state, fake_ctrl):
    p = panel(qtbot, state, fake_ctrl)
    p.show()
    p.x_box.setValue(1)
    p.x_box.setFocus()
    p.x_box.lineEdit().selectAll()
    qtbot.keyClicks(p.x_box.lineEdit(), "2.5")
    p.refresh()
    assert p.x_box.lineEdit().text().startswith("2.5")
    assert fake_ctrl.targets == [(1, 0, 0)]
    qtbot.keyPress(p.x_box, QtCore.Qt.Key_Return)
    assert fake_ctrl.targets[-1] == (2.5, 0, 0)


def test_xy_trace_breaks_for_unknown_pose():
    from rt_gui.motion_panel import _TrajBuf
    buf = _TrajBuf()
    buf.add(0, 2, 3, True)
    buf.add(100, 0, 0, False)
    xs, ys = buf.arrays(100)
    assert math.isnan(xs[-1]) and math.isnan(ys[-1])


@pytest.fixture
def recording_window(qtbot, monkeypatch, tmp_path):
    from rt_gui.recording import Recorder
    original_start = Recorder.start
    starts = []
    def start_local(rec, directory, metadata):
        starts.append(directory)
        return original_start(rec, tmp_path / str(len(starts)), metadata)
    monkeypatch.setattr(Recorder, "start", start_local)
    w = MainWindow(mock=True, auto_connect=False)
    qtbot.addWidget(w)
    requests = []
    monkeypatch.setattr(w.ctrl, "request", lambda *a, **k: requests.append((a, k)))
    yield w, starts, requests
    w.state.connected = False
    w.state.recorder.stop()


def test_first_page_records_initial_context_and_stops_after_fault(recording_window):
    import json
    from pathlib import Path
    from rt_gui.models import CalAxis, Calibration
    from rt_gui.recording import ReplayReader
    w, starts, requests = recording_window
    p = w.motion_panel
    w.state.params = ParamsSnapshot(3, {"alpha_max": 1.5, "comp_max_counts": 350})
    w.state.calibration = Calibration(2, (CalAxis(1, 1.65, 2120, 2118, 60, 1000),))
    w.ctrl.changed.emit()
    assert p.rec_start_btn.isEnabled() and not p.rec_stop_btn.isEnabled()
    p.rec_start_btn.click()
    directory = Path(w.state.recording_directory)
    assert w.state.recorder.recording
    assert not p.rec_start_btn.isEnabled() and p.rec_stop_btn.isEnabled()
    assert "记录中" in p.rec_status_lbl.text()
    assert w.diag_panel.rec_btn.text() == "停止记录"
    assert json.loads((directory / "params.json").read_text(encoding="utf-8"))["values"]["alpha_max"] == 1.5
    assert json.loads((directory / "calibration.json").read_text(encoding="utf-8"))["axes"][0]["c0_mm"] == 1.65
    p.rec_start_btn.click()
    assert len(starts) == 1
    snap = Snapshot(1, now_ms(), state=State.FAULT, fault="COMP_LIMIT",
                    cable=CableSample(1, alpha=(1.5, 1, 1, 1), load=(10, 60, 60, 60)))
    w.ctrl._on_event("snapshot", snap)
    w.ctrl._on_event("fault", {"fault": "COMP_LIMIT"})
    w.state.connected = False
    w.state.stale = True
    w.ctrl.changed.emit()
    assert p.rec_stop_btn.isEnabled()
    p.rec_stop_btn.click()
    assert not w.state.recorder.recording and not p.rec_stop_btn.isEnabled()
    assert p.rec_start_btn.isEnabled()
    assert "已保存" in p.rec_status_lbl.text()
    assert str(directory) in p.rec_status_lbl.toolTip()
    assert w.diag_panel.rec_btn.text() == "开始记录"
    assert "记录已停止" in w.diag_panel.rec_dir_lbl.text()
    replay = ReplayReader(directory)
    assert replay.snapshot_at(0).fault == "COMP_LIMIT"
    assert any(e.get("fault") == "COMP_LIMIT" for e in replay.events())
    assert requests == []


def test_record_controls_share_state_with_diagnostics_and_replay_gate(recording_window):
    w, starts, requests = recording_window
    p = w.motion_panel
    w.diag_panel.rec_btn.click()
    assert w.state.recorder.recording and p.rec_stop_btn.isEnabled()
    p.rec_stop_btn.click()
    assert not w.state.recorder.recording
    p.rec_start_btn.click()
    assert w.state.recorder.recording
    w.diag_panel.rec_btn.click()
    assert not w.state.recorder.recording and not p.rec_stop_btn.isEnabled()
    w.state.view_only = True
    w.ctrl.changed.emit()
    assert not p.rec_start_btn.isEnabled()
    p.rec_start_btn.click()
    assert len(starts) == 2 and requests == []


def test_record_start_failure_is_visible_on_first_page(recording_window, monkeypatch):
    w, starts, requests = recording_window
    def fail_start(*args):
        w.state.recorder.failed_reason = "test disk failure"
        return False
    monkeypatch.setattr(w.state.recorder, "start", fail_start)
    w.motion_panel.rec_start_btn.click()
    assert "记录失败" in w.motion_panel.rec_status_lbl.text()
    assert "test disk failure" in w.motion_panel.rec_status_lbl.toolTip()
    assert not w.motion_panel.rec_stop_btn.isEnabled()
    assert requests == []
