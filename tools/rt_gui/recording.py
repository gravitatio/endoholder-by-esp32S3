"""记录与回放：有界日志队列 + 独立落盘线程；CSV/JSON 导出；离线回放只驱动显示。

约束（计划 3.6 / G7）：
- 队列有界（QUEUE_MAX），满时丢弃并计数，绝不阻塞控制通信线程
- 磁盘写失败（满/权限）→ 停止记录并显示原因
- CSV 列名稳定、带单位；缺失值留空不补 0
- 回放时 transport 保持禁用（view_only），不发任何串口数据
"""

from __future__ import annotations

import csv
import json
import os
import queue
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from .models import Calibration, ParamsSnapshot, Snapshot
from . import __version__, protocol

QUEUE_MAX = 2000

STATE_COLUMNS = [
    "t_host_ms", "t_dev_us", "sample_id", "boot", "session", "state",
    "zero_valid", "cal_valid", "pose_valid", "rx_seq", "applied_seq",
    "q_target_x_mm", "q_target_y_mm", "q_target_yaw_deg",
    "q_ref_x_mm", "q_ref_y_mm", "q_ref_yaw_deg",
    "q_est_x_mm", "q_est_y_mm", "q_est_yaw_deg",
    "heartbeat_age_ms", "target_age_ms", "paused", "param_rev",
    "fault", "fault_latched", "reset_allowed", "load_pause", "pause_reason",
    "step_running", "step_position",
]

CABLE_COLUMNS = [
    "t_host_ms", "sample_id",
    "p1", "p2", "p3", "p4", "goal1", "goal2", "goal3", "goal4",
    "speed1", "speed2", "speed3", "speed4",
    "signed_load1", "signed_load2", "signed_load3", "signed_load4",
    "load1", "load2", "load3", "load4",
    "load_filtered1", "load_filtered2", "load_filtered3", "load_filtered4",
    "alpha1", "alpha2", "alpha3", "alpha4",
    "comp_mm1", "comp_mm2", "comp_mm3", "comp_mm4",
    "learn_state1", "learn_state2", "learn_state3", "learn_state4",
    "learn_allowed1", "learn_allowed2", "learn_allowed3", "learn_allowed4",
    "freeze_reason1", "freeze_reason2", "freeze_reason3", "freeze_reason4",
    "fresh_mask", "age_ms1", "age_ms2", "age_ms3", "age_ms4",
    "voltage1", "voltage2", "voltage3", "voltage4",
    "temp1", "temp2", "temp3", "temp4",
    "status1", "status2", "status3", "status4",
    "moving1", "moving2", "moving3", "moving4",
    "read_us", "calc_us", "write_us", "cycle_us", "max_cycle_us",
    "lateness_us", "deadline_miss", "estimator_us", "max_estimator_us",
    "telemetry_drop", "event_drop", "superseded",
]


def _pose_or_blank(p) -> tuple:
    if p is None or not p.valid:
        return ("", "", "")
    return (f"{p.x:.6g}", f"{p.y:.6g}", f"{p.yaw:.6g}")


def snapshot_state_row(snap: Snapshot) -> List[str]:
    q_t = _pose_or_blank(snap.q_target)
    q_r = _pose_or_blank(snap.q_ref)
    q_e = _pose_or_blank(snap.q_est)
    return [
        f"{snap.host_time_ms:.3f}", str(snap.t_us), str(snap.sample_id),
        str(snap.boot), str(snap.session), snap.state.value,
        str(int(snap.zero_valid)), str(int(snap.cal_valid)),
        str(int(snap.pose_valid)), str(snap.rx_seq), str(snap.applied_seq),
        q_t[0], q_t[1], q_t[2], q_r[0], q_r[1], q_r[2], q_e[0], q_e[1], q_e[2],
        str(snap.heartbeat_age_ms),
        ("" if snap.target_age_ms is None else str(snap.target_age_ms)),
        str(int(snap.paused)), str(snap.param_rev),
        snap.fault, str(int(snap.fault_latched)), str(int(snap.reset_allowed)),
        str(int(snap.load_pause)), snap.pause_reason,
        str(int(snap.step_running)), str(snap.step_position),
    ]


def snapshot_cable_row(snap: Snapshot) -> Optional[List[str]]:
    c = snap.cable
    if c is None:
        return None
    return [
        f"{snap.host_time_ms:.3f}", str(snap.sample_id),
        *[str(v) for v in c.p], *[str(v) for v in c.goal],
        *[str(v) for v in c.speed], *[str(v) for v in c.signed_load],
        *[str(v) for v in c.load], *[f"{v:.4g}" for v in c.load_filtered],
        *[f"{v:.4g}" for v in c.alpha], *[f"{v:.4g}" for v in c.comp_mm],
        *c.learn_state, *[str(int(v)) for v in c.learn_allowed],
        *c.freeze_reason, str(c.fresh_mask), *c.age_ms,
        *[str(v) for v in c.voltage], *[str(v) for v in c.temp],
        *[str(v) for v in c.status], *[str(v) for v in c.moving],
        str(c.read_us), str(c.calc_us), str(c.write_us), str(c.cycle_us),
        str(c.max_cycle_us), str(c.lateness_us), str(c.deadline_miss),
        str(c.estimator_us), str(c.max_estimator_us),
        str(c.telemetry_drop), str(c.event_drop), str(c.superseded),
    ]


@dataclass
class _Item:
    kind: str            # "state" | "event" | "note"
    payload: Any


class Recorder:
    """有界队列 + 独立写线程。所有方法非阻塞。"""

    def __init__(self, on_error: Optional[Callable[[str], None]] = None):
        self._q: "queue.Queue[Optional[_Item]]" = queue.Queue(maxsize=QUEUE_MAX)
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._dir: Optional[Path] = None
        self._state_f = None
        self._cable_f = None
        self._events_f = None
        self._state_w = None
        self._cable_w = None
        self.dropped = 0
        self.recording = False
        self.failed_reason: Optional[str] = None
        self.on_error = on_error
        self.t0_ms: Optional[float] = None

    # ------------------------------------------------------------------
    def start(self, base_dir: Path, meta: Dict[str, Any]) -> bool:
        """开始记录。失败（磁盘/权限）返回 False 并设置 failed_reason。"""
        if self.recording:
            return False
        stamp = time.strftime("%Y-%m-%d_%H%M%S")
        d = Path(base_dir) / stamp
        try:
            d.mkdir(parents=True, exist_ok=False)
            with open(d / "metadata.json", "w", encoding="utf-8") as f:
                json.dump({
                    "app_version": __version__,
                    "protocol_version": protocol.PROTO_VERSION,
                    "host_t0_ms": time.monotonic() * 1000.0,
                    "created_unix": time.time(),
                    **meta,
                }, f, ensure_ascii=False, indent=2)
            sf = open(d / "state.csv", "w", newline="", encoding="utf-8")
            cf = open(d / "cable.csv", "w", newline="", encoding="utf-8")
            ef = open(d / "events.jsonl", "w", encoding="utf-8")
        except OSError as e:
            self.failed_reason = f"无法创建记录目录/文件: {e}"
            if self.on_error:
                self.on_error(self.failed_reason)
            return False
        self._dir = d
        self._state_f, self._cable_f, self._events_f = sf, cf, ef
        self._state_w = csv.writer(sf)
        self._cable_w = csv.writer(cf)
        self._state_w.writerow(STATE_COLUMNS)
        self._cable_w.writerow(CABLE_COLUMNS)
        self.dropped = 0
        self.failed_reason = None
        self.t0_ms = time.monotonic() * 1000.0
        self.recording = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._writer_loop, daemon=True,
                                        name="rt-recorder")
        self._thread.start()
        return True

    def stop(self) -> Optional[Path]:
        if not self.recording:
            return self._dir
        self.recording = False
        try:
            self._q.put(None, timeout=1.0)  # 哨兵
        except queue.Full:
            pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        self._close_files()
        if self.dropped and self._events_f is not None:
            pass  # dropped 已随停止记录写入
        d = self._dir
        self._dir = None
        return d

    def abort(self, reason: str) -> None:
        self.failed_reason = reason
        if self.recording:
            self.enqueue_event("recorder", {"event": "ABORT", "reason": reason})
            self.stop()
        if self.on_error:
            self.on_error(reason)

    def enqueue_snapshot(self, snap: Snapshot) -> None:
        if not self.recording:
            return
        self._put(_Item("state", snap))

    def enqueue_event(self, kind: str, data: Dict[str, Any]) -> None:
        if not self.recording:
            return
        self._put(_Item("event", {"t_host_ms": time.monotonic() * 1000.0,
                                  "kind": kind, **data}))

    def _put(self, item: _Item) -> None:
        try:
            self._q.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    # ------------------------------------------------------------------
    def _writer_loop(self) -> None:
        try:
            while True:
                item = self._q.get()
                if item is None:
                    break
                if item.kind == "state":
                    snap: Snapshot = item.payload
                    self._state_w.writerow(snapshot_state_row(snap))
                    row = snapshot_cable_row(snap)
                    if row is not None:
                        self._cable_w.writerow(row)
                elif item.kind == "event":
                    self._events_f.write(json.dumps(item.payload, ensure_ascii=False) + "\n")
                    self._events_f.flush()
        except OSError as e:
            self.abort(f"磁盘写入失败: {e}")
        finally:
            self._close_files()

    def _close_files(self) -> None:
        for f in (self._state_f, self._cable_f, self._events_f):
            if f is not None:
                try:
                    f.close()
                except OSError:
                    pass
        self._state_f = self._cable_f = self._events_f = None

    # ------------------------------------------------------------------
    def write_calibration(self, cal: Calibration) -> None:
        """标定结果：小文件立即写（在 GUI 线程调用，不经过队列）。"""
        if self._dir is None:
            return
        try:
            with open(self._dir / "calibration.json", "w", encoding="utf-8") as f:
                json.dump({"cal_rev": cal.rev,
                           "axes": [asdict(a) for a in cal.axes]},
                          f, indent=2)
        except OSError:
            pass

    def write_params(self, params: ParamsSnapshot) -> None:
        if self._dir is None:
            return
        try:
            with open(self._dir / "params.json", "w", encoding="utf-8") as f:
                json.dump({"revision": params.rev,
                           "values": params.values}, f, indent=2)
        except OSError:
            pass


# ---------------------------------------------------------------------------
# 回放
# ---------------------------------------------------------------------------
class ReplayReader:
    """读取一个记录目录，按序产出元数据/参数/标定/快照/事件。transport 保持禁用。"""

    def __init__(self, path: Path):
        self.path = Path(path)
        if not self.path.is_dir():
            raise FileNotFoundError(f"记录目录不存在: {self.path}")
        self.metadata: Dict[str, Any] = {}
        self.params: Optional[ParamsSnapshot] = None
        self.calibration: Optional[Calibration] = None
        self._state_rows = self._read_csv(self.path / "state.csv")
        self._cable_rows = self._read_csv(self.path / "cable.csv") \
            if (self.path / "cable.csv").exists() else []
        self._events = self._read_jsonl(self.path / "events.jsonl")

    @staticmethod
    def _read_csv(path: Path) -> List[Dict[str, str]]:
        if not path.exists():
            return []
        with open(path, newline="", encoding="utf-8") as f:
            rows = list(csv.reader(f))
        if not rows:
            return []
        header = rows[0]
        return [dict(zip(header, row)) for row in rows[1:]]

    @staticmethod
    def _read_jsonl(path: Path) -> List[Dict[str, Any]]:
        if not path.exists():
            return []
        out = []
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except json.JSONDecodeError:
                        continue
        return out

    def load_meta(self) -> Dict[str, Any]:
        p = self.path / "metadata.json"
        if p.exists():
            with open(p, encoding="utf-8") as f:
                self.metadata = json.load(f)
        pp = self.path / "params.json"
        if pp.exists():
            with open(pp, encoding="utf-8") as f:
                data = json.load(f)
                vals = {k: v for k, v in data.get("values", {}).items()}
                self.params = ParamsSnapshot(rev=data.get("revision", 0), values=vals)
        cp = self.path / "calibration.json"
        if cp.exists():
            with open(cp, encoding="utf-8") as f:
                data = json.load(f)
                from .models import CalAxis
                self.calibration = Calibration(
                    rev=data.get("cal_rev", 0),
                    axes=tuple(CalAxis(**a) for a in data.get("axes", [])))
        return self.metadata

    def snapshot_count(self) -> int:
        return len(self._state_rows)

    def events(self) -> List[Dict[str, Any]]:
        return self._events

    def snapshot_at(self, i: int) -> Optional[Snapshot]:
        if not (0 <= i < len(self._state_rows)):
            return None
        r = self._state_rows[i]
        try:
            sid = int(r["sample_id"])
        except (KeyError, ValueError):
            return None
        from .protocol import StateLine
        fields = {k: v for k, v in r.items()
                  if k not in ("t_host_ms", "sample_id") and v != ""}
        for base in ("q_target", "q_ref", "q_est"):
            parts = [r.get(f"{base}_x_mm", ""), r.get(f"{base}_y_mm", ""),
                     r.get(f"{base}_yaw_deg", "")]
            if all(p != "" for p in parts):
                fields[base] = "/".join(parts)
        st = StateLine(sample_id=sid, fields=fields)
        from .models import state_from_line
        snap = state_from_line(st, float(r.get("t_host_ms") or 0))
        cable = self._cable_at(sid)
        if cable is not None:
            from dataclasses import replace
            snap = replace(snap, cable=cable)
        return snap

    def _cable_at(self, sample_id: int):
        """按 sample_id 从 cable.csv 反序列化 CableSample；无则 None。"""
        from .protocol import CableLine
        from .models import cable_from_line
        for cr in self._cable_rows:
            try:
                if int(cr.get("sample_id", -1)) != sample_id:
                    continue
            except (KeyError, ValueError):
                continue
            fields = {}
            # All firmware V2 arrays use slashes; voltage retains 0.1 V units.
            for base in ("p", "goal", "speed", "signed_load", "load",
                         "load_filtered", "alpha", "comp_mm", "voltage", "temp", "status", "moving"):
                vals = [cr.get(f"{base}{n}", "") for n in range(1, 5)]
                if any(v != "" for v in vals):
                    fields[base] = "/".join(vals)
            for base in ("learn_state", "learn_allowed", "freeze_reason",
                         "age_ms"):
                vals = [cr.get(f"{base}{n}", "") for n in range(1, 5)]
                if any(v != "" for v in vals):
                    fields[base] = "/".join(vals)
            for k in ("fresh_mask",
                      "read_us", "calc_us", "write_us", "cycle_us", "max_cycle_us",
                      "lateness_us", "deadline_miss", "estimator_us",
                      "max_estimator_us", "telemetry_drop", "event_drop",
                      "superseded"):
                v = cr.get(k, "")
                if v != "":
                    fields[k] = v
            if not fields:
                continue
            return cable_from_line(CableLine(sample_id=sample_id, fields=fields))
        return None
