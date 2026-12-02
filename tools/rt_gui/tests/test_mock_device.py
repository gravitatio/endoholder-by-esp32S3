"""G7/G1：模拟设备 vs 共享协议案例 + 场景行为。"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from rt_gui.mock_device import MockDevice
from rt_gui.protocol import LineSplitter, parse_line

FIXTURE = Path(__file__).resolve().parents[3] / "test" / "fixtures" / "rt_protocol_v2.jsonl"


def run(dev: MockDevice, lines, now_ms: float = 0.0):
    for ln in lines:
        dev.feed_line(ln)
    return dev.step(now_ms)


def feed_and_step(dev: MockDevice, line: str, now_ms: float = 0.0):
    dev.feed_line(line)
    return dev.step(now_ms)


class TestSharedCases:
    """逐条对齐 test/fixtures/rt_protocol_v2.jsonl。"""

    def _cases(self):
        return [json.loads(l) for l in FIXTURE.read_text().splitlines() if l.strip()]

    def test_simple_error_cases(self):
        dev = MockDevice()
        out = feed_and_step(dev, "INIT,1\n")
        assert out == ["ERR,1,INIT,UNKNOWN_COMMAND"]
        assert feed_and_step(dev, "TARGET,2,7,nan,0,0,250\n") == ["ERR,2,TARGET,INVALID_NUMBER"]
        assert feed_and_step(dev, "TARGET,3,7,0,0,0,0\n") == ["ERR,3,TARGET,INVALID_TTL"]
        assert feed_and_step(dev, "PARAM_SET,4,0,load_low=120,load_high=100\n") \
            == ["ERR,4,PARAM_SET,INVALID_CONFIG"]
        assert feed_and_step(dev, "PARAM_SET,5,0,mechanical_min=1/2/3/4\n") \
            == ["ERR,5,PARAM_SET,INVALID_CONFIG"]
        assert feed_and_step(dev, "TARGET,6,7,1e99,0,0,250\n") == ["ERR,6,TARGET,INVALID_NUMBER"]
        assert feed_and_step(dev, "ZERO,7,\n") == ["ERR,7,ZERO,PARSE"]
        assert feed_and_step(dev, "ZERO,4294967296\n") == ["ERR,0,ZERO,INVALID_NUMBER"]

    def test_fragmented_crlf(self):
        dev = MockDevice()
        dev.state = "RUN"
        dev.session = 7
        dev.zero_valid = dev.cal_valid = True
        splitter = LineSplitter(max_line=1024)
        lines = splitter.push(b"TAR") + splitter.push(b"GET,8,7,0,") \
            + splitter.push(b"0,0,250\r\n")
        assert run(dev, lines) == ["ACK,8,TARGET,RECEIVED"]

    def test_coalesced(self):
        dev = MockDevice()
        assert run(dev, ["INIT,9", "MOVE,10"]) == [
            "ERR,9,INIT,UNKNOWN_COMMAND", "ERR,10,MOVE,UNKNOWN_COMMAND"]

    def test_discard_overflow_recover(self):
        dev = MockDevice()
        long_line = "X" * 515
        out = run(dev, [long_line, "INIT,11"])
        assert out[0] == "ERR,0,?,LINE_TOO_LONG"
        assert out[1] == "ERR,11,INIT,UNKNOWN_COMMAND"

    def test_out_of_order_target(self):
        dev = MockDevice()
        dev.state = "RUN"
        dev.session = 7
        dev.applied_seq = 94
        dev.zero_valid = dev.cal_valid = True
        out = feed_and_step(dev, "TARGET,93,7,0,0,0,250\n")
        assert out == []                       # 倒序：静默，不覆盖
        assert dev.applied_seq == 94

    def test_late_after_stop(self):
        dev = MockDevice()
        dev.state = "RUN"
        dev.session = 7
        dev.zero_valid = dev.cal_valid = True
        out = run(dev, ["STOP,15", "TARGET,16,7,0,0,0,250"])
        assert dev.session == 0
        assert dev.applied_seq is None
        assert "ERR,16,TARGET,NOT_RUNNING" in out

    def test_start_retry_cached(self):
        dev = MockDevice()
        dev.zero_valid = True
        out = run(dev, ["START,17", "START,17"])
        assert dev._session_counter == 1     # 只创建一次会话
        assert sum(1 for l in out if l.startswith("ACK,17,START")) == 2

    def test_revision_race(self):
        dev = MockDevice()
        out = feed_and_step(dev, "PARAM_SET,18,0,vmax_xy=6\n")
        assert out == ["ACK,18,PARAM_SET,APPLIED,rev=1"]
        assert dev.rev == 1
        assert feed_and_step(dev, "PARAM_SET,19,0,vmax_xy=7\n") \
            == ["ERR,19,PARAM_SET,INVALID_CONFIG"]


def start_run(dev: MockDevice, t: float = 100.0) -> None:
    """START 并推进到 RUN（每步只允许一个阶段迁移：HOMING→CALIBRATING→RUN）。"""
    feed_and_step(dev, "START,1\n", 0.0)
    dev.step(50.0)
    dev.step(t)
    assert dev.state == "RUN"


class TestLifecycle:
    def test_start_runs_calibration_and_ready(self):
        dev = MockDevice(home_ms=50, cal_ms=50)
        out = feed_and_step(dev, "START,1\n", now_ms=0.0)
        assert out[0] == "ACK,1,START,ACCEPTED"
        assert "EVT,1,STARTING,session=1" in out
        assert "EVT,1,PHASE,name=HOMING" in out
        # 推进时间：HOMING → CALIBRATING → READY + CAL 行（阶段事件 seq=0）
        out = dev.step(60.0)
        assert "EVT,0,PHASE,name=CALIBRATING" in out
        out = dev.step(120.0)
        joined = "\n".join(out)
        assert "EVT,0,READY,session=1" in joined
        assert joined.count("CAL,0,rev=1,axis=") == 4
        assert dev.state == "RUN" and dev.session == 1

    def test_target_into_run_pause_recover(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        out = feed_and_step(dev, "TARGET,2,1,1.0,2.0,0.0,250\n", 100.0)
        assert out == ["ACK,2,TARGET,RECEIVED"]
        # 逐步推进并保持 HB：TARGET 断流 → PAUSED（保留 session/标定）
        for t in (150.0, 200.0, 250.0, 300.0, 350.0, 400.0):
            feed_and_step(dev, f"HB,{int(t)},1\n", t)
        assert dev.state == "PAUSED" and dev.session == 1
        # 重新发 TARGET 即恢复 RUN，无需 START
        out = feed_and_step(dev, "TARGET,3,1,1.0,2.0,0.0,250\n", 400.0)
        assert "ACK,3,TARGET,RECEIVED" in out
        assert dev.state == "RUN"

    def test_stop_from_run(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        out = feed_and_step(dev, "STOP,2\n", 100.0)
        assert "ACK,2,STOP,ACCEPTED" in out
        assert "EVT,2,STOPPED,reason=USER" in out
        assert dev.state == "HOLD" and dev.session == 0

    def test_hb_timeout_hold(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        feed_and_step(dev, "HB,2,1\n", 100.0)
        dev.step(400.0)                    # 超 heartbeat_ms=250 且无 TARGET
        assert dev.state == "HOLD" and dev.session == 0

    def test_hb_wrong_session(self):
        dev = MockDevice()
        assert feed_and_step(dev, "HB,1,7\n") == ["ERR,1,HB,NOT_RUNNING"]

    def test_torque_zero_invalidates(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        assert feed_and_step(dev, "ZERO,9\n") == ["ACK,9,ZERO,APPLIED"]
        start_run(dev)
        feed_and_step(dev, "STOP,3\n", 100.0)
        out = feed_and_step(dev, "TORQUE,4,0\n", 100.0)
        assert out == ["ACK,4,TORQUE,APPLIED"]
        assert not dev.zero_valid and not dev.cal_valid
        assert dev.session == 0

    def test_feed(self):
        # This test's feed timing must not depend on the default servo speed.
        dev = MockDevice(params={"vmax_count": 1000.0}, home_ms=20, cal_ms=20)
        start_run(dev)
        assert feed_and_step(dev, "FEED,2,100\n", 100.0) == ["ACK,2,FEED,ACCEPTED"]
        feed_and_step(dev, "HB,3,1\n", 150.0)
        out = dev.step(200.0)              # 1000 counts/s × 0.05s × 2 步 ≥ 100
        assert any(l.startswith("EVT,0,FEED_DONE") for l in out)

    def test_feed_busy_in_run(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        feed_and_step(dev, "FEED,2,100\n", 100.0)
        assert feed_and_step(dev, "FEED,3,100\n", 100.0) == ["ERR,3,FEED,BUSY"]

    def test_param_get(self):
        dev = MockDevice()
        out = feed_and_step(dev, "PARAM_GET,1\n")
        joined = "\n".join(out)
        assert joined.startswith("PARAM,1,rev=0,")
        assert "vmax_xy=30" in joined and "load_target=60" in joined
        assert out[-1] == "END,1"

    def test_cal_get_not_calibrated(self):
        dev = MockDevice()
        assert feed_and_step(dev, "CAL_GET,1\n") == ["ERR,1,CAL_GET,NOT_CALIBRATED"]

    def test_param_set_and_save(self):
        dev = MockDevice()
        assert feed_and_step(dev, "PARAM_SET,1,0,vmax_xy=6\n") \
            == ["ACK,1,PARAM_SET,APPLIED,rev=1"]
        assert dev.params["vmax_xy"] == 6
        # 保存需停止态；当前 IDLE ✓
        assert feed_and_step(dev, "PARAM_SAVE,2,1\n") == ["ACK,2,PARAM_SAVE,APPLIED,rev=1"]

    def test_param_set_stop_key_while_run(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        assert feed_and_step(dev, "PARAM_SET,2,0,control_hz=200\n", 100.0) \
            == ["ERR,2,PARAM_SET,NOT_RUNNING"]

    def test_debug_passthrough(self):
        dev = MockDevice()
        out = feed_and_step(dev, "DEBUG,1\n")
        assert "ACK,1,DEBUG,ACCEPTED" in out and "EVT,1,DEBUG_READY" in out
        assert feed_and_step(dev, "M1 G0\n") == []       # 原始透传被吞掉
        out = feed_and_step(dev, "+++\n")
        assert out == ["EVT,0,DEBUG_EXITED"]
        assert dev.debug is False

    def test_fault_scenario(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        dev.inject_fault.append({"at_ms": 150.0, "fault": "HARD_LOAD", "axis": 1,
                                 "duration_ms": 0})
        start_run(dev)
        dev.step(160.0)
        assert dev.fault == "HARD_LOAD" and dev.state == "FAULT"
        assert feed_and_step(dev, "RESET,2\n", 160.0) == ["ERR,2,RESET,FAULT_LATCHED"]
        dev.fault_active = False
        assert feed_and_step(dev, "RESET,3\n", 160.0) == ["ACK,3,RESET,APPLIED"]
        assert dev.fault == "NONE" and dev.state == "IDLE"

    def test_boot_reset(self):
        dev = MockDevice(home_ms=20, cal_ms=20)
        start_run(dev)
        old_boot = dev.boot
        dev.boot_reset_at_ms = 150.0
        dev.step(160.0)
        assert dev.boot != old_boot and dev.session == 0 and dev.state == "IDLE"
