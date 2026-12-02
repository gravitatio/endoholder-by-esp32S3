"""G7 记录与回放：有界队列、落盘线程、CSV/JSON、缺失不补 0、回放只读。"""

from __future__ import annotations

import csv
import json
from dataclasses import replace

from rt_gui.models import (
    CableSample,
    CalAxis,
    Calibration,
    ParamsSnapshot,
    Pose,
    Snapshot,
    State,
)
from rt_gui.recording import CABLE_COLUMNS, ReplayReader, Recorder, STATE_COLUMNS


def make_snap(sid: int, t_ms: float, cable: bool = False) -> Snapshot:
    snap = Snapshot(
        sample_id=sid,
        host_time_ms=t_ms,
        boot=7,
        session=3,
        t_us=123000 + sid,
        state=State.RUN,
        zero_valid=True,
        cal_valid=True,
        pose_valid=True,
        rx_seq=sid,
        applied_seq=sid - 1,
        q_target=Pose(1.5, 2.5, 0.5, True),
        q_ref=Pose(1.4, 2.4, 0.4, True),
        q_est=Pose(1.6, 2.6, 0.6, True),
        target_age_ms=120,
        param_rev=2,
        fault="NONE",
    )
    if cable:
        snap = replace(snap, cable=CableSample(
            sample_id=sid,
            p=(100, 200, 300, 400),
            load=(60, 61, 62, 63),
            load_filtered=(59.5, 60.5, 61.5, 62.5),
            alpha=(0.1, -0.2, 0.3, -0.4),
            learn_state=("TIGHTEN", "MONITOR", "MONITOR", "MONITOR"),
            learn_allowed=(True, False, False, False),
            freeze_reason=("NONE", "MOVING", "NONE", "NONE"),
            fresh_mask=0b1010,
            age_ms=("12", "34", "56", "78"),
            voltage=(120, 121, 122, 123),
            temp=(42, 43, 44, 45),
            status=(1, 0, 0, 0),
            moving=(1, 0, 0, 0),
            telemetry_drop=1,
            event_drop=2,
            superseded=3,
        ))
    return snap


def test_start_stop_creates_files(tmp_path):
    rec = Recorder()
    assert rec.start(tmp_path / "logs", {"device": "TEST", "boot": 7})
    assert rec.recording and rec._dir is not None
    d = rec.stop()
    assert d is not None and d.is_dir()
    for name in ("metadata.json", "state.csv", "cable.csv", "events.jsonl"):
        assert (d / name).exists()
    meta = json.loads((d / "metadata.json").read_text(encoding="utf-8"))
    assert meta["device"] == "TEST" and meta["boot"] == 7
    assert meta["protocol_version"] == 2
    with open(d / "state.csv", newline="", encoding="utf-8") as f:
        assert next(csv.reader(f)) == STATE_COLUMNS
    with open(d / "cable.csv", newline="", encoding="utf-8") as f:
        assert next(csv.reader(f)) == CABLE_COLUMNS


def test_roundtrip(tmp_path):
    rec = Recorder()
    assert rec.start(tmp_path / "logs", {"device": "TEST"})
    rec.enqueue_event("ack", {"seq": 1, "cmd": "ZERO", "action": "APPLIED"})
    rec.enqueue_snapshot(make_snap(1, 1000.0, cable=False))
    rec.enqueue_snapshot(make_snap(2, 1010.0, cable=True))
    rec.enqueue_event("fault", {"fault": "HARD_LOAD"})
    rec.write_params(ParamsSnapshot(rev=2, values={"vmax_xy": 5}))
    rec.write_calibration(Calibration(rev=1, axes=(
        CalAxis(axis=1, c0_mm=72.4, g_cal=2050, p_cal=2052, load=60.0, t_us=123000),
    )))
    d = rec.stop()

    r = ReplayReader(d)
    meta = r.load_meta()
    assert meta["device"] == "TEST"
    assert r.params is not None and r.params.rev == 2
    assert r.calibration is not None and r.calibration.get(1).c0_mm == 72.4
    assert r.snapshot_count() == 2
    assert len(r.events()) == 2

    s1 = r.snapshot_at(0)
    assert s1 is not None
    assert s1.sample_id == 1 and s1.cable is None
    assert s1.q_target.x == 1.5 and s1.state == State.RUN
    s2 = r.snapshot_at(1)
    assert s2 is not None and s2.cable is not None
    assert s2.cable.p == (100, 200, 300, 400)
    assert s2.cable.age_of(3) == 78 and s2.cable.fresh(1) is True
    assert r.snapshot_at(2) is None and r.snapshot_at(-1) is None


def test_missing_pose_not_filled_with_zero(tmp_path):
    """无效位姿留空（空字符串），不伪造补 0。"""
    rec = Recorder()
    assert rec.start(tmp_path / "logs", {})
    snap = Snapshot(sample_id=9, host_time_ms=1.0)  # q_* 均为 INVALID_POSE
    rec.enqueue_snapshot(snap)
    d = rec.stop()
    with open(d / "state.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert rows[0]["sample_id"] == "9"
    assert rows[0]["q_target_x_mm"] == "" and rows[0]["q_est_yaw_deg"] == ""
    # 有 cable 的行才出现在 cable.csv；本快照无 cable → 只有表头
    with open(d / "cable.csv", newline="", encoding="utf-8") as f:
        assert len(list(csv.reader(f))) == 1


def test_queue_drop_counted():
    """队列满时丢弃并计数（不启动写线程，确定性填充内部队列）。"""
    from rt_gui.recording import QUEUE_MAX, _Item
    rec = Recorder()
    rec.recording = True  # 直接标记运行中（测试专用：不启动写线程）
    for i in range(QUEUE_MAX):
        rec._q.put_nowait(_Item("note", i))
    assert rec._q.full()
    rec.enqueue_snapshot(make_snap(1, 1.0))
    assert rec.dropped == 1
    rec.recording = False
