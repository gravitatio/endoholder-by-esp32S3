"""运动控制页 UI 测试：目标推送、发送开关、命令请求、提示、拖动与连续 yaw。"""

from __future__ import annotations

from rt_gui.models import ParamsSnapshot, Pose, Snapshot, State
from rt_gui.motion_panel import MotionPanel


def _panel(qtbot, state, ctrl):
    p = MotionPanel(state, ctrl)
    qtbot.addWidget(p)
    return p


def test_initial_disabled_buttons(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    assert not p.send_toggle.isChecked()
    for b in (p.btn_zero, p.btn_start, p.btn_reset, p.btn_torque):
        assert not b.isEnabled()


def test_edit_pushes_single_latest_target(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = True
    p.x_box.setValue(3.5)
    p.y_box.setValue(-2.0)
    p.yaw_box.setValue(30.0)
    assert fake_ctrl.targets[-1] == (3.5, -2.0, 30.0)
    assert state.pending_target == (3.5, -2.0, 30.0)


def test_target_clamped_to_workspace(qtbot, state, fake_ctrl):
    state.params = ParamsSnapshot(rev=1, values={"run_radius_mm": 10, "run_yaw_limit_deg": 30})
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = True
    p.x_box.setValue(90.0)          # 超出 run_radius=10 → 径向夹取
    assert fake_ctrl.targets[-1][0] < 10.1


def test_send_toggle_and_hz_and_source(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    p.send_toggle.setChecked(True)
    assert state.target_send_enabled and fake_ctrl.enabled[-1] is True
    p.send_toggle.setChecked(False)
    assert not state.target_send_enabled and fake_ctrl.enabled[-1] is False
    p.hz_combo.setCurrentIndex(1)
    assert fake_ctrl.hz[-1] == ("target", 10)
    p.hz_combo.setCurrentIndex(2)
    assert fake_ctrl.hz[-1] == ("target", 50)
    p.src_combo.setCurrentIndex(2)
    assert fake_ctrl.sources[-1] == "circle"
    state.connected = True
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.RUN)
    state.target_source_active = True
    p.refresh()
    p.src_stop_btn.click()
    assert fake_ctrl.source_stops == 1


def test_action_buttons_request(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.IDLE)
    p.refresh()
    p.btn_zero.click()
    p.btn_start.click()
    assert fake_ctrl.requests == [("ZERO", {}), ("START", {})]
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.RUN)
    p.refresh()
    p.btn_feed.click()              # FEED 仅 RUN/PAUSED 可用
    assert fake_ctrl.requests[-1][0] == "FEED"
    assert fake_ctrl.requests[-1][1]["steps"] == 1000
    p.btn_feed_neg.click()
    assert fake_ctrl.requests[-1][1]["steps"] == -1000


def test_paused_hint_text(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.PAUSED)
    p.refresh()
    assert "已暂停（目标超时）" in p.hint_lbl.text()


def test_hold_hint_requires_restart(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.HOLD)
    p.refresh()
    assert "重新 ZERO" in p.hint_lbl.text()
    # HOLD 下 ZERO/START 可用，FEED 不可用
    assert p.btn_zero.isEnabled() and p.btn_start.isEnabled()
    assert not p.btn_feed.isEnabled()


def test_view_only_blocks_drag_and_edits(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = True
    state.view_only = True
    p._on_drag(5.0, 5.0)
    assert fake_ctrl.targets == []
    p.x_box.setValue(1.0)
    assert fake_ctrl.targets == []


def test_drag_clamped_and_single_target(qtbot, state, fake_ctrl):
    state.params = ParamsSnapshot(rev=1, values={"run_radius_mm": 10, "run_yaw_limit_deg": 30})
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = True
    p._on_drag(20.0, 0.0)           # run_radius=10 → 夹取到 (10, 0)
    assert fake_ctrl.targets == [(10.0, 0.0, 0.0)]
    p._on_drag(2.0, 3.0)
    assert fake_ctrl.targets[-1] == (2.0, 3.0, 0.0)
    # 自动目标源激活时拖动被忽略
    state.target_source = "circle"
    state.target_source_active = True
    p._on_drag(1.0, 1.0)
    assert fake_ctrl.targets[-1] == (2.0, 3.0, 0.0)


def test_yaw_continuous_no_wrap(qtbot, state, fake_ctrl):
    state.params = ParamsSnapshot(rev=1, values={"run_yaw_limit_deg": 270})
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = True
    p.yaw_box.setValue(200.0)       # 连续值：不自动 200→-160
    assert p.yaw_box.value() == 200.0
    p.yaw_box.setValue(280.0)       # 输入遵守设备偏航限位
    assert p.yaw_box.value() == 270.0
