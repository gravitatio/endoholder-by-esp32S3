"""G3/G6：会话状态机（假时钟 + 假出箱，纯逻辑、可单步）。"""
from __future__ import annotations

import pytest

from rt_gui import protocol
from rt_gui.models import Pose, WorkspaceLimits
from rt_gui.session import Session


class Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


class Outbox:
    def __init__(self):
        self.normal = []
        self.target = None
        self.hb = None
        self.stop = None
        self.debug = []
        self._stop_cleared_target = 0

    def push_normal(self, data):
        self.normal.append(data)
        return True

    def set_target(self, data):
        self.target = data

    def clear_target(self):
        self.target = None

    def set_hb(self, data):
        self.hb = data

    def clear_hb(self):
        self.hb = None

    def push_stop(self, data):
        self.stop = data
        self.target = None
        self._stop_cleared_target += 1

    def push_debug(self, data):
        self.debug.append(data)
        return True


class Harness:
    def __init__(self, t=0.0, target_hz=20, hb_hz=10):
        self.clock = Clock(t)
        self.box = Outbox()
        self.events = []
        self.sess = Session(self.box, lambda k, p: self.events.append((k, p)),
                            clock=self.clock, target_hz=target_hz, hb_hz=hb_hz)
        self.sess.on_connected()

    def kinds(self):
        return [k for k, _ in self.events]

    def feed(self, line):
        self.sess.on_line(line)

    def tick(self, dt_ms=50.0):
        self.clock.t += dt_ms / 1000.0
        self.sess.tick()

    def info(self, boot=1, session=0, state="IDLE", proto=2, seq=40,
             cap="TARGET|CAL_GET|PARAM|DEBUG|FEED|TORQUE|HB|STOP"):
        self.feed(f"INFO,{seq},proto={proto},boot={boot},session={session},"
                  f"state={state},cap={cap}")


@pytest.fixture()
def h() -> Harness:
    return Harness()


class TestConnect:
    def test_hello_sent(self, h):
        assert h.box.normal == [protocol.encode_hello(1)]


class TestInfo:
    def test_param_cal_refresh(self, h):
        h.info()
        assert h.box.normal == [protocol.encode_hello(1), protocol.encode_param_get(2)]
        h.feed("PARAM,2,rev=1,load_target=60")
        h.feed("END,2")
        assert h.box.normal[-2:] == [protocol.encode_param_get(2), protocol.encode_cal_get(3)]

    def test_proto_mismatch_blocks(self, h):
        h.info(proto=1)
        assert ("proto_mismatch", 1) in h.events
        # 不匹配期间：不轮询参数、不发目标/心跳
        assert h.box.normal == [protocol.encode_hello(1)]
        h.tick()
        assert h.box.target is None and h.box.hb is None

    def test_boot_change_resets(self, h):
        h.info(boot=1)
        h.feed("EVT,50,STARTING,session=7")
        assert h.sess.device_session == 7
        h.sess.set_target(1.0, 0.0, 0.0)
        h.info(boot=2)  # 换 boot
        assert h.sess.device_session is None
        assert h.sess.pending_target is None
        assert h.box.target is None and h.box.hb is None
        assert "reboot" in h.kinds()


class TestSessionAdopt:
    def test_prepared_start_ready_without_phase_seeds_current_pose(self, h):
        h.info()
        h.feed("STATE,1,boot=1,session=0,state=HOLD,q_ref=0/0/0,param_rev=0,fault=NONE")
        h.feed("EVT,51,STARTING,session=9")
        h.feed("EVT,51,READY,session=9")
        assert h.sess.ready
        assert h.sess.pending_target is None
        h.feed("STATE,2,boot=1,session=9,state=RUN,q_ref=0/0/90,param_rev=0,fault=NONE")
        assert h.sess.pending_target.yaw == 90
        assert "phase" not in h.kinds()

    @pytest.mark.parametrize("fault", ["BUS_CONFIG", "WRITE_FAILED", "MODEL"])
    def test_recoverable_fault_preserves_valid_zero_hint(self, h, fault):
        h.info()
        h.feed(f"STATE,1,boot=1,session=0,state=FAULT,zero_valid=1,cal_valid=1,param_rev=0,fault={fault}")
        record = [value for kind, value in h.events if kind == "fault"][-1]
        assert not record.needs_rezero

    @pytest.mark.parametrize("fault", ["COUNT_JUMP", "BUS_CONFIG", "HARD_LOAD"])
    def test_missing_zero_is_reported_from_actual_device_state(self, h, fault):
        h.info()
        h.feed(f"STATE,1,boot=1,session=0,state=FAULT,zero_valid=0,cal_valid=0,param_rev=0,fault={fault}")
        record = [value for kind, value in h.events if kind == "fault"][-1]
        assert record.needs_rezero

    def test_starting_ready(self, h):
        h.info()
        h.feed("EVT,51,STARTING,session=7")
        assert h.sess.device_session == 7
        assert not h.sess.ready
        h.feed("EVT,51,READY,session=7")
        assert h.sess.ready

    def test_ready_lost_recovered_by_state(self, h):
        # READY 事件丢失：STATUS 遥测里 RUN+session 恢复，不重启标定
        h.info()
        h.feed("EVT,51,STARTING,session=9")
        h.feed("STATE,1,boot=1,session=9,state=RUN,q_ref=0/0/0,param_rev=0,fault=NONE")
        assert h.sess.ready and h.sess.device_session == 9
        assert "starting" not in h.kinds()[h.kinds().index("snapshot"):]  # 未重发 START

    def test_mark_ready_seeds_target_from_q_ref(self, h):
        h.info()
        h.feed("STATE,1,boot=1,session=9,state=RUN,q_ref=3.5/-2.0/0.0,param_rev=0,fault=NONE")
        assert h.sess.pending_target is not None
        assert (h.sess.pending_target.x, h.sess.pending_target.y) == (3.5, -2.0)


class TestTargetFlow:
    def _run(self, h, session=9, q_ref="0/0/0"):
        h.info(session=session, state="RUN")
        h.feed(f"STATE,1,boot=1,session={session},state=RUN,q_ref={q_ref},"
               f"param_rev=0,fault=NONE,heartbeat_age_ms=0,target_age_ms=250")
        h.sess.set_target_enabled(True)

    def test_latest_only_at_rate(self, h):
        self._run(h)
        h.sess.set_target(1.0, 1.0, 0.0)
        h.tick(50)
        parts = h.box.target.decode("ascii").split(",")
        assert parts[0] == "TARGET" and parts[3] == "1.000" and parts[4] == "1.000"
        first = h.box.target
        for i in range(19):
            h.feed(f"STATE,{i + 2},boot=1,session=9,state=RUN,param_rev=0,"
                   f"fault=NONE,heartbeat_age_ms=0,target_age_ms=250")
            h.tick(50)  # 1s 内每 50ms 一次 tick，20Hz 只发 20 个
        assert h.box.target != first and h.box.target is not None
        assert h.sess.target_sent == 20

    def test_not_sent_when_disabled(self, h):
        self._run(h)
        h.sess.set_target_enabled(False)
        h.sess.set_target(2.0, 0.0, 0.0)
        h.tick(50)
        assert h.box.target is None
        assert h.box.stop is None  # 关闭发送≠发送 STOP

    def test_stale_stops_target_and_sends_stop(self, h):
        self._run(h)
        h.sess.set_target(1.0, 0.0, 0.0)
        h.tick(50)
        assert h.box.target is not None
        # 快进 600ms 无新快照 → stale
        h.clock.t += 0.6
        h.sess.tick()
        assert ("stale", True) in h.events
        assert h.box.target is None
        assert h.box.stop is not None  # STOP 优先尝试
        # 2s 后重试 STOP
        h.box.stop = None
        h.clock.t += 2.0
        h.sess.tick()
        assert h.box.stop is not None

    def test_stale_recovers(self, h):
        self._run(h)
        h.clock.t += 0.6
        h.sess.tick()
        assert h.sess._stale
        h.feed("STATE,2,boot=1,session=9,state=RUN,param_rev=0,fault=NONE,"
               "heartbeat_age_ms=0,target_age_ms=250")
        h.tick(50)
        assert not h.sess._stale and h.box.target is not None

    def test_paused_still_targets(self, h):
        h.info(session=9)
        h.feed("STATE,1,boot=1,session=9,state=PAUSED,paused=1,param_rev=0,q_ref=0/0/0,fault=NONE")
        h.sess.set_target_enabled(True)
        h.sess.set_target(0.5, 0.0, 0.0)
        h.tick(50)
        assert h.box.target is not None  # PAUSED 可恢复目标

    def test_target_rejected_out_of_workspace(self, h):
        self._run(h)
        h.sess.set_target(99.0, 99.0, 0.0)
        h.tick(50)
        assert h.box.target is None
        assert "target_rejected" in h.kinds()

    def test_hold_clears_target(self, h):
        self._run(h)
        h.sess.set_target(1.0, 0.0, 0.0)
        h.tick(50)
        assert h.box.target is not None
        h.feed("STATE,3,boot=1,session=0,state=HOLD,param_rev=0,fault=NONE")
        h.tick(50)
        assert h.box.target is None and h.box.hb is None

    def test_err_not_running_invalidates(self, h):
        self._run(h)
        h.feed("ERR,90,TARGET,NOT_RUNNING")
        assert h.sess.device_session is None
        assert h.sess.ready is False
        assert "session_invalid" in h.kinds()


class TestHeartbeat:
    def test_starting_sends_heartbeat_before_first_active_state(self, h):
        h.info()
        h.feed("STATE,10,boot=1,session=0,state=IDLE,param_rev=0,fault=NONE")
        h.feed("EVT,51,STARTING,session=7")
        h.tick(20)
        assert h.box.hb is not None
        assert h.box.hb.decode().strip().split(",")[2] == "7"
        assert not h.sess.ready
        assert h.box.target is None

    @pytest.mark.parametrize("phase", ["HOMING", "CALIBRATING"])
    def test_starting_lost_recovers_heartbeat_during_startup(self, h, phase):
        h.info()
        h.feed(f"STATE,10,boot=1,session=7,state={phase},param_rev=0,fault=NONE")
        h.tick(20)
        assert h.box.hb is not None
        assert h.box.hb.decode().strip().split(",")[2] == "7"
        assert not h.sess.ready
        assert h.box.target is None

    def test_hb_only_live(self, h):
        h.info()
        h.tick(50)
        assert h.box.hb is None
        h.feed("EVT,51,STARTING,session=7")
        h.feed("STATE,1,boot=1,session=7,state=RUN,param_rev=0,fault=NONE,"
               "heartbeat_age_ms=0,target_age_ms=250")
        h.tick(50)
        assert h.box.hb is not None
        assert h.sess.hb_sent == 1


class TestRequests:
    def test_zero_start_torque_feed(self, h):
        h.info()
        assert h.sess.request("ZERO")
        assert h.sess.request("START")
        assert h.sess.request("TORQUE", on=True)
        assert h.sess.request("FEED", steps=-10)
        cmds = [b.split(b",")[0] for b in h.box.normal]
        assert cmds == [b"HELLO", b"PARAM_GET",
                        b"ZERO", b"START", b"TORQUE", b"FEED"]

    def test_stop_immediate_and_local(self, h):
        h.info()
        h.feed("EVT,51,STARTING,session=7")
        h.sess.set_target(1.0, 0.0, 0.0)
        assert h.sess.request("STOP")
        assert h.box.stop == protocol.encode_stop(3)   # HELLO/PARAM_GET 之后
        assert h.sess.device_session is None and h.sess.ready is False
        assert not h.sess.target_enabled

    def test_retry_once_then_timeout(self, h):
        h.info()
        h.sess.request("STATUS")
        before = list(h.box.normal)
        h.tick(1100)   # 超时 → 同 seq 同内容重试一次
        retried = [b for b in h.box.normal if b not in before]
        assert len(retried) == 1
        assert "retry" in h.kinds()
        h.tick(1100)   # 二次超时 → 放弃
        assert any(k == "request_timeout" for k, _ in h.events)

    def test_param_set_encoded(self, h):
        h.info()
        assert h.sess.request("PARAM_SET", base_rev=0, assignments=[("vmax_xy", 6.0)])
        assert protocol.encode_param_set(3, 0, [("vmax_xy", 6.0)]) in h.box.normal


class TestParamCal:
    def test_params_aggregated(self, h):
        h.info()
        h.feed("PARAM,2,rev=1,vmax_xy=5.0")
        h.feed("PARAM,2,rev=1,load_target=60")
        h.feed("END,2")
        kinds = h.kinds()
        assert kinds.count("params") == 1

    def test_cal_aggregated(self, h):
        h.info()
        h.feed("CAL,3,rev=1,axis=1,c0_mm=1.0,g_cal=2072,p_cal=2050,load=60,t_us=1")
        h.feed("END,3")
        kinds = h.kinds()
        assert kinds.count("calibration") == 1
