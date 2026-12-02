"""STATE arrives before CABLE: display must not flash blank or fake freshness."""
from dataclasses import replace

from rt_gui.models import CableSample, Snapshot, State
from rt_gui.motion_panel import MotionPanel


def make_panel(qtbot, state, ctrl, monkeypatch):
    clock = [1000.0]
    monkeypatch.setattr("rt_gui.dashboard_widgets.now_ms", lambda: clock[0], raising=False)
    state.connected = True
    c = CableSample(10, p=(2071, -2016, 2048, 2095), goal=(2080, -2010, 2050, 2100),
                    load=(61, 59, 63, 58), fresh_mask=15, age_ms=("1", "3", "2", "1"))
    state.snapshot = Snapshot(10, clock[0], boot=42, state=State.IDLE, cable=c)
    panel = MotionPanel(state, ctrl)
    qtbot.addWidget(panel)
    return panel, clock, c


def test_state_only_update_keeps_last_received_motor_values(qtbot, state, fake_ctrl, monkeypatch):
    p, clock, c = make_panel(qtbot, state, fake_ctrl, monkeypatch)
    assert p.motor_table.item(0, 2).text() == "2071"
    clock[0] = 1100
    state.snapshot = replace(state.snapshot, sample_id=20, host_time_ms=1100, cable=None)
    p.refresh()
    assert state.snapshot.cable is None  # Don't fabricate a matched snapshot.
    assert p.motor_table.item(0, 2).text() == "2071"
    assert "过期" not in p.motor_table.item(0, 4).text()
    assert "101 ms" in p.motor_table.item(0, 4).text()
    state.snapshot = replace(state.snapshot, cable=replace(c, sample_id=20, p=(2080, -2016, 2048, 2095)))
    p.refresh()
    assert p.motor_table.item(0, 2).text() == "2080"
    assert p.motor_table.item(0, 4).text() == "1 ms"


def test_missing_cable_expires_even_when_state_keeps_arriving(qtbot, state, fake_ctrl, monkeypatch):
    p, clock, _ = make_panel(qtbot, state, fake_ctrl, monkeypatch)
    clock[0] = 1601
    state.snapshot = replace(state.snapshot, sample_id=70, host_time_ms=1601, cable=None)
    p.refresh()
    assert not state.stale  # STATE heartbeat alone doesn't prove motor feedback is current.
    assert p.motor_table.item(0, 2).text() == "2071"
    assert "过期" in p.motor_table.item(0, 4).text()
    assert "602 ms" in p.motor_table.item(0, 4).text()


def test_reboot_disconnect_and_replay_rewind_clear_cached_feedback(qtbot, state, fake_ctrl, monkeypatch):
    p, _, _ = make_panel(qtbot, state, fake_ctrl, monkeypatch)
    original = state.snapshot
    for changed in (replace(original, boot=43, cable=None),
                    replace(original, sample_id=1, host_time_ms=10, cable=None), None):
        state.snapshot = original
        p.refresh()
        assert p.motor_table.item(0, 2).text() == "2071"
        state.snapshot = changed
        p.refresh()
        assert p.motor_table.item(0, 2).text() == "—"
    state.snapshot = original
    p.refresh()
    state.connected = False
    p.refresh()
    assert p.motor_table.item(0, 2).text() == "—"


def test_replay_age_uses_recorded_time_not_wall_clock(qtbot, state, fake_ctrl, monkeypatch):
    p, clock, _ = make_panel(qtbot, state, fake_ctrl, monkeypatch)
    state.connected = False
    state.view_only = True
    clock[0] = 1e9
    p.refresh()
    assert p.motor_table.item(0, 4).text() == "1 ms"
