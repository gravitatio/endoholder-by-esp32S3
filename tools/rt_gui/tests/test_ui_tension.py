"""张紧监视页 UI 测试：卡片新鲜度、标定显示、阈值同步、标定表与事件标记。"""

from __future__ import annotations

from rt_gui.models import (
    PARAM_SPECS,
    CableSample,
    CalAxis,
    Calibration,
    ParamsSnapshot,
    Snapshot,
    State,
)
from rt_gui.tension_panel import TensionPanel


def _params(**over):
    vals = {k: s.default for k, s in PARAM_SPECS.items()}
    vals.update(over)
    return ParamsSnapshot(rev=0, values=vals)


def _snap(fresh_mask: int = 0b1111, state: State = State.RUN) -> Snapshot:
    return Snapshot(
        sample_id=1,
        host_time_ms=0.0,
        state=state,
        cable=CableSample(
            sample_id=1,
            load=(60, 70, 80, 90),
            load_filtered=(59.0, 69.0, 79.0, 89.0),
            alpha=(0.1, 0.2, 0.3, 0.4),
            comp_mm=(1.0, 2.0, 3.0, 4.0),
            fresh_mask=fresh_mask,
        ),
    )


def _panel(qtbot, state, ctrl):
    p = TensionPanel(state, ctrl)
    qtbot.addWidget(p)
    return p


def test_cards_gray_out_when_not_fresh(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.snapshot = _snap(fresh_mask=0b0101)
    p.refresh()
    assert p.cards[0].isEnabled() and p.cards[2].isEnabled()
    assert not p.cards[1].isEnabled() and not p.cards[3].isEnabled()


def test_calibration_c0_shown(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.calibration = Calibration(rev=1, axes=(
        CalAxis(axis=1, c0_mm=72.4, g_cal=2050, p_cal=2052, load=60.0, t_us=123000),
    ))
    state.snapshot = _snap()
    p.refresh()
    assert "72.4" in p.cards[0].c0_lbl.text()


def test_thresholds_follow_device_params(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params(load_low=25, load_target=70, load_high=110,
                           recover_low=60, recover_high=75, tension_low=50,
                           tension_high=90, tension_recover_low=65, tension_recover_high=75)
    p.refresh()
    assert p._thresholds["low"].value() == 50.0
    assert p._thresholds["target"].value() == 70.0
    assert p._thresholds["high"].value() == 90.0
    region = p._band.getRegion()
    assert region == (65.0, 75.0)


def test_cal_table_aggregates_by_rev(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params()
    state.calibration = Calibration(rev=1, axes=tuple(
        CalAxis(axis=i, c0_mm=72.0 + i, g_cal=2000 + i, p_cal=2001 + i,
                load=61.0, t_us=100000 + i)
        for i in (1, 2, 3, 4)))
    p.refresh()
    assert p.cal_table.rowCount() == 4
    assert p.cal_table.item(0, 0).text() == "1"          # cal_rev
    assert p.cal_table.item(0, 6).text() == "1.000"      # 目标偏差 61-60


def test_high_load_pause_title(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.RUN,
                              load_pause=True)
    p.refresh()
    assert "高载" in p.load_title.text()


def test_event_markers_created(qtbot, state, fake_ctrl):
    from rt_gui.models import now_ms
    p = _panel(qtbot, state, fake_ctrl)
    state.snapshot = _snap()          # 先有 Load 样本才有时间基准 load_t0
    t0 = state.snapshot.host_time_ms
    state.events = [
        {"t_ms": t0 + 10.0, "kind": "phase", "name": "CALIBRATING"},
        {"t_ms": t0 + 1000.0, "kind": "stopped", "reason": "USER"},
    ]
    p.refresh()
    assert len(p._markers) == 2
