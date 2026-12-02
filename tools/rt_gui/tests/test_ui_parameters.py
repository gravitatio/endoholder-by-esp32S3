"""参数页 UI 测试：双状态编辑、校验、应用/保存语义、恢复默认与导入导出。"""

from __future__ import annotations

import json
from PySide6 import QtCore

from rt_gui.models import PARAM_SPECS, ParamsSnapshot, Snapshot, State
from rt_gui.parameters_panel import ParametersPanel


def _panel(qtbot, state, ctrl):
    p = ParametersPanel(state, ctrl)
    qtbot.addWidget(p)
    return p


def _params(**over):
    vals = {k: s.default for k, s in PARAM_SPECS.items()}
    vals.update(over)
    return ParamsSnapshot(rev=0, values=vals)


def test_initial_no_revision(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    assert "—" in p.rev_lbl.text()


def test_telemetry_refresh_does_not_restyle_unchanged_rows(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params()
    p.refresh()
    row = p._rows["vmax_xy"]
    row.set_value(6)
    p.refresh()

    class StyleChanges(QtCore.QObject):
        count = 0

        def eventFilter(self, obj, event):
            if event.type() == QtCore.QEvent.StyleChange:
                self.count += 1
            return False

    changes = StyleChanges(row)
    row.installEventFilter(changes)
    for sample_id in range(10):
        state.snapshot = Snapshot(sample_id=sample_id, host_time_ms=0, state=State.IDLE)
        p.refresh()
    row.removeEventFilter(changes)
    assert changes.count == 0
    assert row.is_dirty(state.params)
    assert row.dirty_lbl.text()


def test_edit_marks_dirty_only_in_editor(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params()
    p.refresh()
    row = p._rows["vmax_xy"]
    row.set_value(6)
    assert row.is_dirty(state.params)
    assert not p._rows["amax_xy"].is_dirty(state.params)


def test_apply_sends_one_param_set(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    p.refresh()
    p._rows["vmax_xy"].set_value(6)
    p.refresh()                          # 模拟定时刷新：按钮使能随 dirty 状态更新
    p.btn_apply.click()
    assert fake_ctrl.requests[-1] == ("PARAM_SET",
                                      {"base_rev": 0, "assignments": {"vmax_xy": 6}})


def test_apply_blocks_invalid_load_chain(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    p.refresh()
    p._rows["load_low"].set_value(120)   # 破坏 low<recover_low≤target
    p.refresh()
    p.btn_apply.click()
    assert fake_ctrl.requests == []
    assert "无效" in p.status_lbl.text() or "校验" in p.status_lbl.text()


def test_apply_blocked_while_running(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.RUN)
    p.refresh()
    p._rows["control_hz"].set_value(50)  # stop 组键运行中不可用
    p.btn_apply.click()
    assert fake_ctrl.requests == []


def test_save_only_stopped_and_clean(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    state.snapshot = Snapshot(sample_id=1, host_time_ms=0.0, state=State.IDLE)
    p.refresh()
    assert p.btn_save.isEnabled()          # IDLE 且无未提交编辑
    p.btn_save.click()
    assert fake_ctrl.requests[-1] == ("PARAM_SAVE", {"revision": 0})
    # 有未提交编辑时保存不可用（须先应用确认 revision）
    p._rows["vmax_xy"].set_value(6)
    p.refresh()
    assert not p.btn_save.isEnabled()


def test_restore_defaults_only_edits(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params(vmax_xy=9)
    p.refresh()
    p._rows["vmax_xy"].set_value(6)
    p.btn_restore.click()
    assert p._rows["vmax_xy"].value() == PARAM_SPECS["vmax_xy"].default
    assert not p._rows["vmax_xy"].is_dirty(state.params)
    assert fake_ctrl.requests == []        # 只改编辑区，不发任何命令


def test_export_import_json_roundtrip(qtbot, state, fake_ctrl, monkeypatch, tmp_path):
    p = _panel(qtbot, state, fake_ctrl)
    state.params = _params(vmax_xy=7)
    p.refresh()
    p._rows["vmax_xy"].set_value(8)

    out = tmp_path / "params.json"
    monkeypatch.setattr(
        "rt_gui.parameters_panel.QtWidgets.QFileDialog.getSaveFileName",
        lambda *a, **k: (str(out), ""))
    p._on_export()
    data = json.loads(out.read_text(encoding="utf-8"))
    assert data["schema_version"] == 1
    assert data["values"]["vmax_xy"] == 7
    assert data["edited"]["vmax_xy"] == 8

    # 导入只填编辑区，不发送命令
    monkeypatch.setattr(
        "rt_gui.parameters_panel.QtWidgets.QFileDialog.getOpenFileName",
        lambda *a, **k: (str(out), ""))
    p._on_import()
    assert p._rows["vmax_xy"].value() == 8
    assert fake_ctrl.requests == []


def test_calibration_tolerances_are_exposed_as_stopped_parameters(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    p.refresh()
    for key, value in (("calibration_xy_mm", 3), ("calibration_yaw_deg", 8), ("calibration_settle_ms", 300)):
        assert PARAM_SPECS[key].rw == "stop"
        p._rows[key].set_value(value)
    p.refresh()
    p.btn_apply.click()
    assert fake_ctrl.requests[-1] == ("PARAM_SET", {"base_rev": 0, "assignments": {
        "calibration_xy_mm": 3, "calibration_yaw_deg": 8, "calibration_settle_ms": 300}})


def test_settling_budget_and_thresholds_can_be_submitted(qtbot, state, fake_ctrl):
    p = _panel(qtbot, state, fake_ctrl)
    state.connected = state.proto_ok = True
    state.params = _params()
    p.refresh()
    values = dict(calibration_wait_ms=3000, calibration_speed_limit=150, calibration_pos_counts=8)
    for key, value in values.items():
        p._rows[key].set_value(value)
    p.refresh()
    p.btn_apply.click()
    assert fake_ctrl.requests[-1] == ("PARAM_SET", {"base_rev": 0, "assignments": values})
