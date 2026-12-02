"""参数面板：分组编辑（运行中/停止时/只读派生）、编辑值 vs 设备生效值双状态、
一次 PARAM_SET 事务应用、显式保存到设备、导入/导出 JSON、恢复默认。"""

from __future__ import annotations

import json
import time
from typing import Any, Dict, List, Optional

from PySide6 import QtCore, QtWidgets

from . import __version__
from .models import (AppState, PARAM_SPECS, ParamSpec, State,
                     param_group_keys, validate_param_relations)

_DIRTY_STYLE = "background: #4a3f10; border-radius: 3px;"
_CLEAN_STYLE = ""


class _Row(QtWidgets.QWidget):
    def __init__(self, spec: ParamSpec, parent=None):
        super().__init__(parent)
        self.spec = spec
        self._loading = False
        self._baseline: Any = None   # 最近一次 refresh 捕获的设备生效值
        self._hold_baseline = False  # 单次跳过 refresh 的基线覆盖（恢复默认用）
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(2, 1, 2, 1)
        name = QtWidgets.QLabel(f"{spec.label} [{spec.key}]")
        name.setMinimumWidth(220)
        lay.addWidget(name)
        self.editors = self._make_editors(spec)
        for e in self.editors:
            lay.addWidget(e)
        self.applied_lbl = QtWidgets.QLabel("生效值：—")
        self.applied_lbl.setMinimumWidth(150)
        lay.addWidget(self.applied_lbl)
        self.dirty_lbl = QtWidgets.QLabel("")
        self.dirty_lbl.setObjectName("dirtyLabel")
        lay.addWidget(self.dirty_lbl)
        lay.addStretch(1)
        for e in self.editors:
            if isinstance(e, QtWidgets.QSpinBox) or isinstance(e, QtWidgets.QDoubleSpinBox):
                e.valueChanged.connect(self._on_change)
            elif isinstance(e, QtWidgets.QComboBox):
                e.currentIndexChanged.connect(self._on_change)
            elif isinstance(e, QtWidgets.QCheckBox):
                e.toggled.connect(self._on_change)

    # ------------------------------------------------------------------
    def _make_editors(self, spec: ParamSpec) -> List[QtWidgets.QWidget]:
        kind = spec.kind
        if kind == "flag":
            return [QtWidgets.QCheckBox("启用")]
        if kind == "choices":
            cb = QtWidgets.QComboBox()
            for c in spec.options or ():
                cb.addItem(str(c), c)
            return [cb]
        if kind in ("signs", "lengths"):
            boxes = []
            for _ in range(4):
                if kind == "signs":
                    cb = QtWidgets.QComboBox()
                    cb.addItem("+1", 1)
                    cb.addItem("-1", -1)
                    boxes.append(cb)
                else:
                    sb = QtWidgets.QDoubleSpinBox()
                    sb.setDecimals(6)
                    sb.setRange(0, 10000)
                    boxes.append(sb)
            return boxes
        if kind in ("uint", "int"):
            sb = QtWidgets.QSpinBox()
            lo = spec.vmin if spec.vmin is not None else (0 if kind == "uint" else -2**31)
            hi = spec.vmax if spec.vmax is not None else 2**31 - 1
            sb.setRange(int(lo), int(hi))
            return [sb]
        sb = QtWidgets.QDoubleSpinBox()
        sb.setRange(spec.vmin if spec.vmin is not None else -1e6,
                    spec.vmax if spec.vmax is not None else 1e6)
        sb.setDecimals(spec.decimals if spec.decimals is not None else 3)
        sb.setSingleStep(spec.step if spec.step is not None else 0.1)
        return [sb]

    def _on_change(self, *_) -> None:
        if not self._loading:
            self.update_from(self._row_refresh)

    # 由面板注入的回调，用于重算 dirty 状态
    _row_refresh = None

    # ------------------------------------------------------------------
    def set_value(self, v: Any) -> None:
        self._loading = True
        try:
            if self.spec.kind == "flag":
                self.editors[0].setChecked(bool(v))
            elif self.spec.kind == "choices":
                i = self.editors[0].findData(v)
                self.editors[0].setCurrentIndex(max(i, 0))
            elif self.spec.kind in ("signs", "lengths"):
                vals = list(v) if isinstance(v, (list, tuple)) else [0] * 4
                for box, val in zip(self.editors, vals):
                    if isinstance(box, QtWidgets.QComboBox):
                        j = box.findData(int(val))
                        box.setCurrentIndex(max(j, 0))
                    else:
                        box.setValue(float(val))
            elif self.spec.kind == "float":
                self.editors[0].setValue(float(v))
            else:
                self.editors[0].setValue(int(v))
        finally:
            self._loading = False

    def value(self) -> Any:
        if self.spec.kind == "flag":
            return self.editors[0].isChecked()
        if self.spec.kind == "choices":
            return self.editors[0].currentData()
        if self.spec.kind in ("signs", "lengths"):
            return [box.currentData() if isinstance(box, QtWidgets.QComboBox)
                    else box.value() for box in self.editors]
        if self.spec.kind == "float":
            return self.editors[0].value()
        return self.editors[0].value()

    @staticmethod
    def _fmt(v: Any) -> str:
        if isinstance(v, (list, tuple)):
            return "[" + ",".join(_Row._fmt(x) for x in v) + "]"
        if isinstance(v, float):
            return f"{v:.6g}"
        return str(v)

    def is_dirty(self, params) -> bool:
        if self._baseline is None:
            return False
        return self._fmt(self.value()) != self._fmt(self._baseline)

    def refresh(self, params) -> None:
        if params is None:
            self.applied_lbl.setText("生效值：—")
            self.dirty_lbl.setText("")
            if self.styleSheet() != _CLEAN_STYLE:
                self.setStyleSheet(_CLEAN_STYLE)
            self._baseline = None
            return
        if self._hold_baseline:
            self._hold_baseline = False
        else:
            self._baseline = params.get(self.spec.key)
        self.applied_lbl.setText(f"生效值：{self._fmt(self._baseline if self._baseline is not None else '—')}")
        dirty = self.is_dirty(params)
        self.dirty_lbl.setText("已修改（未提交）" if dirty else "")
        style = _DIRTY_STYLE if dirty else _CLEAN_STYLE
        # Reapplying the same sheet repolishes every child on each telemetry update.
        if self.styleSheet() != style:
            self.setStyleSheet(style)


class ParametersPanel(QtWidgets.QWidget):
    """依赖 ctrl 鸭子类型：request(kind,**kw) + changed Signal。"""

    def __init__(self, state: AppState, ctrl, parent=None):
        super().__init__(parent)
        self.state = state
        self.ctrl = ctrl
        self._rows: Dict[str, _Row] = {}
        self._ro_labels: Dict[str, QtWidgets.QLabel] = {}
        self._loaded_rev: Optional[int] = None   # 编辑区已同步的设备 revision

        root = QtWidgets.QVBoxLayout(self)

        # 头部：revision + 操作按钮
        head = QtWidgets.QHBoxLayout()
        self.rev_lbl = QtWidgets.QLabel("设备 revision：—")
        head.addWidget(self.rev_lbl)
        head.addStretch(1)
        self.btn_apply = QtWidgets.QPushButton("应用修改（PARAM_SET）")
        self.btn_save = QtWidgets.QPushButton("保存到设备（PARAM_SAVE）")
        self.btn_restore = QtWidgets.QPushButton("恢复默认（仅编辑区）")
        self.btn_import = QtWidgets.QPushButton("导入 JSON")
        self.btn_export = QtWidgets.QPushButton("导出 JSON")
        self.btn_apply.clicked.connect(self._on_apply)
        self.btn_save.clicked.connect(self._on_save)
        self.btn_restore.clicked.connect(self._on_restore_defaults)
        self.btn_import.clicked.connect(self._on_import)
        self.btn_export.clicked.connect(self._on_export)
        for b in (self.btn_apply, self.btn_save, self.btn_restore,
                  self.btn_import, self.btn_export):
            head.addWidget(b)
        root.addLayout(head)
        self.status_lbl = QtWidgets.QLabel("")
        self.status_lbl.setObjectName("paramStatus")
        self.status_lbl.setWordWrap(True)
        root.addWidget(self.status_lbl)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        inner = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(inner)

        self.g_hot = self._make_group("运行中可修改", param_group_keys("hot"), lay)
        self.g_stop = self._make_group("仅停止时可修改", param_group_keys("stop"), lay)
        self.g_ro = self._make_ro_group(lay)
        lay.addStretch(1)
        scroll.setWidget(inner)
        root.addWidget(scroll, 1)

        for r in self._rows.values():
            r._row_refresh = self.refresh
        self.ctrl.changed.connect(self.refresh)
        self.refresh()

    # ------------------------------------------------------------------
    def _make_group(self, title: str, keys: List[str],
                    parent: QtWidgets.QVBoxLayout) -> QtWidgets.QGroupBox:
        g = QtWidgets.QGroupBox(title)
        gl = QtWidgets.QVBoxLayout(g)
        for k in keys:
            spec = PARAM_SPECS.get(k)
            if spec is None:
                continue
            row = _Row(spec)
            if spec.help:
                row.setToolTip(spec.help)
            self._rows[k] = row
            gl.addWidget(row)
        parent.addWidget(g)
        return g

    def _make_ro_group(self, parent: QtWidgets.QVBoxLayout) -> QtWidgets.QGroupBox:
        g = QtWidgets.QGroupBox("只读与派生（显示，不可编辑）")
        gl = QtWidgets.QFormLayout(g)
        for k in ("workspace_side_mm", "mechanical_min", "mechanical_max",
                  "voltage_min", "voltage_max", "temperature_max",
                  "firmware_version", "step_running", "step_position"):
            lbl = QtWidgets.QLabel("—")
            self._ro_labels[k] = lbl
            gl.addRow(f"[{k}]", lbl)
        parent.addWidget(g)
        return g

    # ------------------------------------------------------------------
    def _on_apply(self) -> None:
        p = self.state.params
        if p is None or p.rev is None:
            self._status("尚未收到设备参数。", False)
            return
        if self.state.view_only:
            self._status("回放模式：不能修改参数。", False)
            return
        edits = {k: r.value() for k, r in self._rows.items() if r.is_dirty(p)}
        if not edits:
            self._status("没有未提交的修改。", False)
            return
        st = self.state.state()
        if st in {State.RUN, State.PAUSED}:
            stop_keys = [k for k in edits if PARAM_SPECS[k].rw == "stop"]
            if stop_keys:
                self._status("运行中不能修改停止键：" + "、".join(stop_keys), False)
                return
        merged = dict(p.values)
        merged.update(edits)
        errs = validate_param_relations(merged)
        if errs:
            self._status("校验失败：" + "；".join(errs), False)
            return
        self.ctrl.request("PARAM_SET", base_rev=p.rev, assignments=edits)
        self._status("已提交参数应用请求（单个 PARAM_SET 事务）…", True)

    def _on_save(self) -> None:
        p = self.state.params
        if p is None:
            self._status("尚未收到设备参数。", False)
            return
        self.ctrl.request("PARAM_SAVE", revision=p.rev)
        self._status("已请求保存到设备 Flash…", True)

    def _on_restore_defaults(self) -> None:
        for k, r in self._rows.items():
            if r.spec.default is not None:
                r.set_value(r.spec.default)
                r._baseline = r.spec.default   # 恢复默认视为撤销编辑：不再视为待提交
                r._hold_baseline = True        # refresh 不覆盖本次基线
        self.refresh()
        self._status("已把默认值填入编辑区（未应用）。", True)

    def _on_export(self) -> None:
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出参数 JSON", "rt_params.json", "JSON (*.json)")
        if not path:
            return
        p = self.state.params
        applied = dict(p.values) if p else {}
        edited = {k: r.value() for k, r in self._rows.items()
                  if p is None or r.is_dirty(p)}
        data = {"schema_version": 1, "app_version": __version__,
                "exported_unix": time.time(),
                "units_note": "速度 mm/s、°/s、counts/s；Load 原始幅值；comp_mm 为 mm",
                "values": {k: self._jsonable(v) for k, v in applied.items()},
                "edited": {k: self._jsonable(v) for k, v in edited.items()}}
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self._status(f"已导出：{path}", True)
        except OSError as e:
            self._status(f"导出失败：{e}", False)

    @staticmethod
    def _jsonable(v: Any) -> Any:
        if isinstance(v, (list, tuple)):
            return [ParametersPanel._jsonable(x) for x in v]
        return v

    def _on_import(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "导入参数 JSON", "", "JSON (*.json)")
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, json.JSONDecodeError) as e:
            self._status(f"导入失败：{e}", False)
            return
        vals = dict(data.get("values") or {})
        vals.update(data.get("edited") or {})   # 编辑区未提交值优先
        n = 0
        for k, r in self._rows.items():
            if k in vals:
                try:
                    r.set_value(vals[k])
                    n += 1
                except (TypeError, ValueError):
                    continue
        self.refresh()
        self._status(f"已导入 {n} 个参数到编辑区（未应用）。", True)

    def _status(self, text: str, ok: bool) -> None:
        self.status_lbl.setText(text)
        self.status_lbl.setStyleSheet(
            "color: #d9e8ff;" if ok else "color: #ff8c8c;")

    # ------------------------------------------------------------------
    def refresh(self) -> None:
        p = self.state.params
        self.rev_lbl.setText(
            f"设备 revision：{p.rev if p is not None and p.rev is not None else '—'}")
        # 首次收到参数：把编辑区初始化为设备生效值；revision 变化时同步未修改的行
        if p is not None and p.rev is not None:
            if self._loaded_rev is None:
                for k, r in self._rows.items():
                    v = p.get(k)
                    if v is not None:
                        r.set_value(v)
                self._loaded_rev = p.rev
            elif p.rev != self._loaded_rev:
                for k, r in self._rows.items():
                    if not r.is_dirty(p):
                        v = p.get(k)
                        if v is not None:
                            r.set_value(v)
                self._loaded_rev = p.rev
        for r in self._rows.values():
            r.refresh(p)
        snap = self.state.snapshot
        raw = p.raw if p else {}
        for k, lbl in self._ro_labels.items():
            if k in ("step_running", "step_position"):
                lbl.setText(str(getattr(snap, k, "—")) if snap else "—")
            else:
                lbl.setText(str(raw.get(k, "—")))

        live = (self.state.connected and self.state.proto_ok
                and not self.state.view_only)
        any_dirty = any(r.is_dirty(p) for r in self._rows.values())
        self.btn_apply.setEnabled(live and p is not None and any_dirty)
        st = self.state.state()
        run_like = st in {State.RUN, State.PAUSED}
        for k, r in self._rows.items():
            editable = (not self.state.view_only
                        and (r.spec.rw != "stop" or not run_like))
            for e in r.editors:
                e.setEnabled(editable)
        stopped = st in {State.IDLE, State.HOLD}
        self.btn_save.setEnabled(live and p is not None and not any_dirty and stopped)
        self.btn_save.setToolTip("" if not any_dirty else
                                 "有未提交的修改：先应用并确认 revision 已生效才能保存")
        self.btn_restore.setEnabled(not self.state.view_only)
        self.btn_import.setEnabled(not self.state.view_only)
        self.btn_export.setEnabled(p is not None)
