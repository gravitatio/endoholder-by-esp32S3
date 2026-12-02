"""会话层：seq/boot/session 管理、握手、离散请求、超时重试、心跳与目标流。

纯逻辑，无 Qt / 无串口依赖。由通信线程单线程调用（transport.CommsThread）。
页面只通过线程安全意图队列提交意图，通过事件回调接收快照。
测试用假时钟单步驱动。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

from . import protocol
from .models import (
    Calibration, CableSample, DeviceInfo, FaultRecord, FAULT_NEEDS_REZERO,
    ParamsSnapshot, Pose, INVALID_POSE, Snapshot, SnapStitcher, State,
    TARGET_ACCEPT_STATES, WorkspaceLimits, now_ms,
)
from .protocol import (
    CalLine, CableLine, EndLine, Info, ParamLine, StateLine,
    encode_cal_get, encode_debug, encode_feed, encode_hello, encode_hb,
    encode_param_get, encode_param_save, encode_param_set, encode_reset,
    encode_start, encode_status, encode_stop, encode_target, encode_torque,
    encode_zero, parse_line, newer_seq,
)
from .target_source import ManualSource, TargetRunner

LIVE_STATES = frozenset({State.HOMING, State.CALIBRATING, State.RUN, State.PAUSED})

# 各请求超时（ms）与是否允许“同 seq 同内容”重试一次
REQ_TIMEOUTS = {
    "HELLO": 1000, "ZERO": 1000, "START": 1000, "STOP": 1000,
    "STATUS": 1000, "RESET": 1000, "TORQUE": 1000, "FEED": 1000,
    "PARAM_GET": 1500, "CAL_GET": 1500, "PARAM_SET": 1000,
    "PARAM_SAVE": 1500, "DEBUG": 1000,
}
NO_RETRY = frozenset({"STOP", "PARAM_SAVE", "DEBUG"})

STATUS_POLL_MS = 2000
STALE_LIMIT_MS = 500.0
STALE_STOP_RETRY_MS = 2000
REJECT_RATE_LIMIT_MS = 1000


@dataclass
class PendingReq:
    kind: str
    payload: bytes
    deadline_ms: float
    retried: bool = False


class OutboxLike:
    """transport.Outbox 的鸭子类型接口。"""
    def push_normal(self, data: bytes) -> bool: ...  # False = 队列满
    def set_target(self, data: bytes) -> None: ...
    def clear_target(self) -> None: ...
    def set_hb(self, data: bytes) -> None: ...
    def clear_hb(self) -> None: ...
    def push_stop(self, data: bytes) -> None: ...
    def push_debug(self, data: bytes) -> bool: ...


class Session:
    """通信线程拥有的设备会话逻辑。事件通过 emit(kind, payload) 回调发出。"""

    def __init__(self, outbox: OutboxLike, emit: Callable[[str, Any], None],
                 clock=time.monotonic, target_hz: int = 20, hb_hz: int = 10):
        self._outbox = outbox
        self._emit = emit
        self._clock = clock
        self.target_hz = target_hz
        self.hb_hz = hb_hz

        self.seq = 0
        self.connected = False
        self.debug_mode = False
        self.proto_ok = True

        self.boot: Optional[int] = None
        self.device_session: Optional[int] = None
        self.state: Optional[State] = None
        self.caps: frozenset = frozenset()
        self.ready = False
        self._target_needs_seed = True
        self._cal_after_params = False

        self.params: Optional[ParamsSnapshot] = None
        self.calibration: Optional[Calibration] = None
        self.sticher: Optional[SnapStitcher] = None
        self.last_snapshot: Optional[Snapshot] = None
        self.last_fault: Optional[str] = None

        self._pending: Dict[int, PendingReq] = {}
        self._param_get_pending: Dict[int, List[ParamLine]] = {}
        self._cal_get_pending: Dict[int, List[CalLine]] = {}

        # 定时器（ms，单调钟）
        self._next_status_ms = 0.0
        self._next_hb_ms = 0.0
        self._next_target_ms = 0.0
        self._stale = False
        self._stale_stop_last_ms = 0.0
        self._last_reject_emit_ms = -REJECT_RATE_LIMIT_MS  # 首次拒绝立即上报

        # 目标
        self.target_enabled = False
        self.pending_target: Optional[Pose] = None
        self.runner = TargetRunner()
        self.runner.set_manual(ManualSource())

        # 速率统计
        self.target_sent = 0
        self.hb_sent = 0
        self.target_rejected_count = 0

    # ------------------------------------------------------------------ 事件
    def _ev(self, kind: str, payload: Any = None) -> None:
        try:
            self._emit(kind, payload)
        except Exception:  # 事件回调异常不得杀死通信线程
            pass

    # ------------------------------------------------------------------ 连接
    def on_connected(self) -> None:
        self.seq = 0
        self.boot = None
        self.device_session = None
        self.state = None
        self.caps = frozenset()
        self.ready = False
        self._target_needs_seed = True
        self._cal_after_params = False
        self.proto_ok = True
        self.debug_mode = False
        self.connected = True
        self._pending.clear()
        self._param_get_pending.clear()
        self._cal_get_pending.clear()
        self.last_snapshot = None
        self.last_fault = None
        self.sticher = SnapStitcher(self._now())
        self._stale = False
        self._outbox.clear_target()
        self._outbox.clear_hb()
        self.target_enabled = False
        self.pending_target = None
        self._send_hello()

    def on_disconnected(self, reason: str = "") -> None:
        self.connected = False
        self.debug_mode = False
        self.target_enabled = False
        self.pending_target = None
        self._outbox.clear_target()
        self._outbox.clear_hb()
        self._pending.clear()
        self._ev("disconnected", reason)

    def _now(self) -> float:
        return self._clock() * 1000.0

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        return self.seq

    def _send_normal(self, kind: str, payload: bytes, timeout_ms: int) -> bool:
        # seq 由 payload 自带（encode_xxx 已消费）；从 "CMD,<seq>,..." 中还原用于挂账。
        # 注意：绝不能再调 _next_seq()，否则每次请求双份消耗 seq 且挂账错位，
        # 导致 ACK 永远无法结清、所有请求 1s 后虚假重试。
        try:
            seq = int(payload.decode("ascii").split(",", 2)[1])
        except (IndexError, ValueError):
            self._ev("param_encode_error", kind)
            return False
        if not self._outbox.push_normal(payload):
            self._ev("busy", kind)
            return False
        self._pending[seq] = PendingReq(kind, payload,
                                        deadline_ms=self._now() + timeout_ms)
        return True

    def _send_hello(self) -> None:
        self._send_normal("HELLO", encode_hello(self._next_seq()), REQ_TIMEOUTS["HELLO"])

    # ------------------------------------------------------------------ 收帧
    def on_line(self, text: str) -> None:
        if text.strip() in {"ERR,UNKNOWN", "RCM-ENDOHOLDER READY (STANDBY)", "OK,ZERO,PRESET"}:
            if self.proto_ok:
                self.proto_ok = False
                self._pending.clear()
                self._handle_local_stop()
                self._ev("proto_mismatch", "legacy")
            return
        msg = parse_line(text)
        if msg is None:
            self._ev("parse_drop", text[:128])
            return
        k = msg.kind
        if k == "RAW":
            self._ev("raw", msg.text)
        elif k == "ACK":
            self._on_ack(msg)
        elif k == "ERR":
            self._on_err(msg)
        elif k == "EVT":
            self._on_evt(msg)
        elif k == "INFO":
            self._on_info(msg)
        elif k == "PARAM":
            self._on_param(msg)
        elif k == "CAL":
            self._on_cal(msg)
        elif k == "END":
            self._on_end(msg)
        elif k == "STATE":
            self._on_state(msg)
        elif k == "CABLE":
            self._on_cable(msg)

    def _resolve_pending(self, seq: int, result: str, payload: Any = None) -> None:
        req = self._pending.pop(seq, None)
        if req is not None:
            self._ev("request_done", {"kind": req.kind, "seq": seq,
                                      "result": result, "payload": payload})

    def _on_ack(self, m: protocol.Ack) -> None:
        req = self._pending.get(m.seq)
        if req is not None and req.kind == m.cmd:
            if m.cmd == "TORQUE" and m.action == "APPLIED":
                self._ev("torque", req.payload.rstrip().endswith(b",1"))
            elif m.cmd == "START" and m.action == "ACCEPTED":
                self._ev("torque", True)
        self._ev("ack", m)
        self._resolve_pending(m.seq, "ACK", m)
        if m.cmd == "STOP" and m.action == "ACCEPTED":
            self._handle_local_stop()

    def _on_err(self, m: protocol.Err) -> None:
        self._ev("err", m)
        self._resolve_pending(m.seq, "ERR", m)
        if m.cmd in ("TARGET", "HB") and m.code in ("NOT_RUNNING", "NOT_READY", "OUT_OF_RANGE"):
            if m.code == "NOT_RUNNING":
                # 设备已作废会话（HOLD/重启）→ 本地停目标与心跳
                self.device_session = None
                self.ready = False
                self._outbox.clear_target()
                self._outbox.clear_hb()
                self._ev("session_invalid", m.code)
            elif m.code == "NOT_READY":
                self._outbox.clear_target()  # 未 READY：不发 TARGET，等 READY/RUN

    def _on_evt(self, m: protocol.Evt) -> None:
        self._ev("evt", m)
        name = m.name
        if name == "STARTING":
            self.pending_target = None
            self._target_needs_seed = True
            self.stop_target_source()
            sess = protocol.parse_u32(m.fields.get("session", ""))
            if sess is not None:
                self.device_session = sess
                self.ready = False
                # STARTING is already proof of an active session. Do not wait
                # for the next (lower-priority) STATE before sending its HB.
                self.state = State.HOMING
                self._next_hb_ms = self._now()
            self._ev("starting", sess)
        elif name == "PHASE":
            self._ev("phase", m.fields.get("name", ""))
        elif name == "READY":
            sess = protocol.parse_u32(m.fields.get("session", ""))
            if sess is not None:
                self.device_session = sess
            self._mark_ready()
            self._ev("ready", sess)
        elif name == "STOPPED":
            self._handle_local_stop()
            self._ev("stopped", m.fields.get("reason", ""))
        elif name == "DEBUG_READY":
            self._handle_local_stop()
            self._pending.clear()
            self.debug_mode = True
            self._outbox.clear_target()
            self._outbox.clear_hb()
            self._ev("debug_ready")
        elif name == "DEBUG_EXITED":
            self.debug_mode = False
            self._ev("debug_exited")

    def _mark_ready(self) -> None:
        self.ready = True
        snap = self.last_snapshot
        # READY 可能早于新会话 STATE，不能用上次会话的位置初始化。
        if (self._target_needs_seed and snap is not None
                and snap.session == self.device_session
                and snap.state in TARGET_ACCEPT_STATES and snap.q_ref.valid):
            self.pending_target = snap.q_ref
            self.runner.set_pose(snap.q_ref)
            self._target_needs_seed = False
            self._ev("target_seeded", snap.q_ref)

    def _handle_local_stop(self) -> None:
        self.device_session = None
        self.ready = False
        self.pending_target = None
        self._target_needs_seed = True
        self._outbox.clear_target()
        self._outbox.clear_hb()
        self.stop_target_source()

    def _on_info(self, m: Info) -> None:
        reboot = self.boot is not None and m.boot != self.boot
        if reboot:
            self._reset_for_boot()
        self.boot = m.boot
        self.device_session = m.session or self.device_session
        if m.state:
            self.state = State(m.state) if m.state in State.__members__ else None
        self.caps = m.caps
        self.proto_ok = (m.proto == protocol.PROTO_VERSION)
        self._resolve_pending(m.seq, "ACK", m)
        self._ev("info", DeviceInfo(proto=m.proto, boot=m.boot, session=m.session,
                                    state=self.state or State.IDLE,
                                    caps=m.caps, extra=m.extra))
        if not self.proto_ok:
            self._ev("proto_mismatch", m.proto)
            return
        if reboot:
            self._ev("reboot", m.boot)
        self._refresh_params_and_cal()

    def _reset_for_boot(self) -> None:
        """boot 变化：清除本地会话/未完成请求/目标发送。"""
        self.device_session = None
        self.ready = False
        self._target_needs_seed = True
        self._cal_after_params = False
        self._pending.clear()
        self._param_get_pending.clear()
        self._cal_get_pending.clear()
        self.pending_target = None
        self._outbox.clear_target()
        self._outbox.clear_hb()
        self.target_enabled = False
        self._stale = False

    def _refresh_params_and_cal(self) -> None:
        """连上后自动读取参数与标定（只读不写，不自动重发 ZERO/START/TARGET）。"""
        if self.proto_ok and not self.debug_mode:
            # 固件只有一个多行导出任务；等 PARAM 的 END 后再读取 CAL。
            self._cal_after_params = "CAL_GET" in self.caps
            self.request("PARAM_GET")

    def _on_param(self, m: ParamLine) -> None:
        self._param_get_pending.setdefault(m.seq, []).append(m)

    def _on_cal(self, m: CalLine) -> None:
        lines = self._cal_get_pending.setdefault(m.seq, [])
        # READY 后的自动标定报告没有 END；四路齐全即可发布。
        lines[:] = [line for line in lines if line.rev == m.rev and line.axis != m.axis]
        lines.append(m)
        if {line.axis for line in lines} == {1, 2, 3, 4}:
            self.calibration = Calibration.from_lines(lines)
            self._ev("calibration", self.calibration)
            self._cal_get_pending.pop(m.seq)
            self._resolve_pending(m.seq, "ACK", self.calibration)

    def _on_end(self, m: EndLine) -> None:
        plines = self._param_get_pending.pop(m.seq, None)
        if plines is not None:
            snap = ParamsSnapshot.from_lines(plines)
            self.params = snap
            self._ev("params", snap)
            self._resolve_pending(m.seq, "ACK", snap)
            if self._cal_after_params:
                self._cal_after_params = False
                self.request("CAL_GET")
            return
        clines = self._cal_get_pending.pop(m.seq, None)
        if clines is not None:
            cal = Calibration.from_lines(clines)
            self.calibration = cal
            self._ev("calibration", cal)
            self._resolve_pending(m.seq, "ACK", cal)
            return
        # END 不属于任何等待中的多行响应 → 忽略

    def _on_state(self, m: StateLine) -> None:
        if self.sticher is None:
            self.sticher = SnapStitcher(self._now())
        self.sticher.set_now(self._now())
        snap = self.sticher.feed_state(m)
        if snap is not None:
            self._apply_snapshot(snap)

    def _on_cable(self, m: CableLine) -> None:
        if self.sticher is None:
            self.sticher = SnapStitcher(self._now())
        self.sticher.set_now(self._now())
        snap = self.sticher.feed_cable(m)
        if snap is not None:
            self._apply_snapshot(snap)

    def _apply_snapshot(self, snap: Snapshot) -> None:
        first_snapshot = self.last_snapshot is None
        self.last_snapshot = snap
        if snap.boot and self.boot is not None and snap.boot != self.boot:
            self._reset_for_boot()
            self.boot = snap.boot
            self._ev("reboot", snap.boot)
        self.state = snap.state
        if snap.state not in LIVE_STATES and (self.ready or self.device_session is not None):
            self._handle_local_stop()
        if snap.session and snap.state in LIVE_STATES:
            if self.device_session is None:
                # STARTING/READY 事件丢失：用遥测恢复会话，不重启标定
                self.device_session = snap.session
                self._next_hb_ms = self._now()
            if snap.state in TARGET_ACCEPT_STATES:
                self._mark_ready()
        if snap.fault != "NONE" and snap.fault != self.last_fault:
            rec = FaultRecord(fault=snap.fault, host_time_ms=snap.host_time_ms,
                              needs_rezero=snap.fault in FAULT_NEEDS_REZERO,
                              snapshot=snap)
            self.last_fault = snap.fault
            self._ev("fault", rec)
        if snap.fault == "NONE":
            self.last_fault = None
        if snap.param_rev and self.params is not None and snap.param_rev != self.params.rev:
            # 设备端参数被修改（例如 PARAM_SET 生效）→ 自动重读
            if "PARAM_GET" not in {r.kind for r in self._pending.values()}:
                self._send_normal("PARAM_GET", encode_param_get(self._next_seq()),
                                  REQ_TIMEOUTS["PARAM_GET"])
        self._ev("snapshot", snap)

    # ------------------------------------------------------------------ tick
    def tick(self) -> None:
        if not self.connected or self.debug_mode:
            return
        now = self._now()
        self._tick_pending(now)
        if self.debug_mode or not self.proto_ok:
            return
        self._tick_stale(now)
        if now >= self._next_status_ms:
            self._next_status_ms = now + STATUS_POLL_MS
            self._send_normal("STATUS", encode_status(self._next_seq()),
                              REQ_TIMEOUTS["STATUS"])
        live = self.device_session is not None and self.state in LIVE_STATES
        if live:
            if now >= self._next_hb_ms:
                self._next_hb_ms = now + 1000.0 / max(1, self.hb_hz)
                self._outbox.set_hb(encode_hb(self._next_seq(), self.device_session))
                self.hb_sent += 1
        else:
            self._outbox.clear_hb()
        self._tick_target(now, live)

    def _tick_pending(self, now: float) -> None:
        for seq in list(self._pending.keys()):
            req = self._pending[seq]
            if now < req.deadline_ms:
                continue
            if not req.retried and req.kind not in NO_RETRY:
                req.retried = True
                req.deadline_ms = now + REQ_TIMEOUTS.get(req.kind, 1000)
                if not self._outbox.push_normal(req.payload):
                    self._ev("busy", req.kind)
                self._ev("retry", {"kind": req.kind, "seq": seq})
            else:
                del self._pending[seq]
                self._ev("request_timeout", {"kind": req.kind, "seq": seq})

    def _tick_stale(self, now: float) -> bool:
        """状态过期：停目标；周期性尝试 STOP（STOP 独立优先级）。"""
        if self.last_snapshot is None:
            return False
        stale = self.last_snapshot.is_stale(now, STALE_LIMIT_MS)
        if stale and not self._stale:
            self._stale = True
            self._outbox.clear_target()
            self._ev("stale", True)
            self._stale_stop_last_ms = now
            self._outbox.push_stop(encode_stop(self._next_seq()))
            self._ev("stale_stop_attempt", now)
        elif not stale and self._stale:
            self._stale = False
            self._ev("stale", False)
        if self._stale:
            if now - self._stale_stop_last_ms >= STALE_STOP_RETRY_MS:
                self._stale_stop_last_ms = now
                self._outbox.push_stop(encode_stop(self._next_seq()))
                self._ev("stale_stop_attempt", now)
        return self._stale

    def _tick_target(self, now: float, live: bool) -> None:
        sendable = (self.target_enabled and live and not self._stale and not self._target_needs_seed
                    and self.state in TARGET_ACCEPT_STATES)
        if not sendable:
            if (not self.target_enabled or self._stale
                    or self.state not in TARGET_ACCEPT_STATES):
                self._outbox.clear_target()
            return
        if now < self._next_target_ms:
            return
        interval = 1000.0 / max(1, self.target_hz)
        if now - self._next_target_ms > 2 * interval:
            self._next_target_ms = now + interval  # 滞后重同步，不突发补发
        else:
            self._next_target_ms += interval
        limits = self.params.limits() if self.params else WorkspaceLimits()
        if self.runner.active:
            dt = interval
            pose = self.runner.next(now, dt, limits)
        else:
            pose = self.pending_target
        if pose is None or not pose.finite():
            return
        if not limits.contains(pose.x, pose.y, pose.yaw):
            self.target_rejected_count += 1
            if now - self._last_reject_emit_ms >= REJECT_RATE_LIMIT_MS:
                self._last_reject_emit_ms = now
                self._ev("target_rejected", pose)
            return
        payload = encode_target(self._next_seq(), self.device_session,
                                pose.x, pose.y, pose.yaw, ttl_ms=250)
        self._outbox.set_target(payload)
        self.target_sent += 1

    # ------------------------------------------------------------------ 意图
    def request(self, kind: str, **kw: Any) -> bool:
        """GUI 意图（通信线程内执行）。返回是否已入队。"""
        if not self.connected:
            return False
        if not self.proto_ok:
            return False
        if self.debug_mode and kind not in ("DEBUG_EXIT", "DEBUG_RAW"):
            return False
        if not self.debug_mode and kind in ("DEBUG_EXIT", "DEBUG_RAW"):
            return False
        if kind == "ZERO":
            return self._send_normal("ZERO", encode_zero(self._next_seq()), REQ_TIMEOUTS["ZERO"])
        if kind == "START":
            return self._send_normal("START", encode_start(self._next_seq()), REQ_TIMEOUTS["START"])
        if kind == "STOP":
            self._do_stop()
            return True
        if kind == "STATUS":
            return self._send_normal("STATUS", encode_status(self._next_seq()), REQ_TIMEOUTS["STATUS"])
        if kind == "RESET":
            return self._send_normal("RESET", encode_reset(self._next_seq()), REQ_TIMEOUTS["RESET"])
        if kind == "TORQUE":
            return self._send_normal("TORQUE", encode_torque(self._next_seq(), bool(kw["on"])),
                                     REQ_TIMEOUTS["TORQUE"])
        if kind == "FEED":
            return self._send_normal("FEED", encode_feed(self._next_seq(), int(kw["steps"])),
                                     REQ_TIMEOUTS["FEED"])
        if kind == "PARAM_GET":
            return self._send_normal("PARAM_GET", encode_param_get(self._next_seq()),
                                     REQ_TIMEOUTS["PARAM_GET"])
        if kind == "CAL_GET":
            return self._send_normal("CAL_GET", encode_cal_get(self._next_seq()),
                                     REQ_TIMEOUTS["CAL_GET"])
        if kind == "PARAM_SET":
            base_rev = int(kw["base_rev"])
            assignments = kw["assignments"]
            try:
                payload = encode_param_set(self._next_seq(), base_rev, assignments)
            except ValueError as e:
                self._ev("param_encode_error", str(e))
                return False
            return self._send_normal("PARAM_SET", payload, REQ_TIMEOUTS["PARAM_SET"])
        if kind == "PARAM_SAVE":
            return self._send_normal("PARAM_SAVE",
                                     encode_param_save(self._next_seq(), int(kw["revision"])),
                                     REQ_TIMEOUTS["PARAM_SAVE"])
        if kind == "DEBUG":
            return self._send_normal("DEBUG", encode_debug(self._next_seq()), REQ_TIMEOUTS["DEBUG"])
        if kind == "DEBUG_EXIT":
            return self._outbox.push_debug(b"+++\n")
        if kind == "DEBUG_RAW":
            data = kw["data"]
            if isinstance(data, str):
                data = data.encode("ascii", "ignore")
            return self._outbox.push_debug(bytes(data))
        self._ev("unknown_request", kind)
        return False

    def _do_stop(self) -> None:
        """STOP：独立最高优先级；丢弃本地待发 TARGET；本地立即作废会话。"""
        self._outbox.push_stop(encode_stop(self._next_seq()))
        self._handle_local_stop()

    def set_target(self, x: float, y: float, yaw: float) -> None:
        p = Pose(x=float(x), y=float(y), yaw=float(yaw))
        if not p.finite():
            return
        self.pending_target = p  # 仅保留最新
        self.runner.set_pose(p)

    def clear_target(self) -> None:
        self.pending_target = None
        self._outbox.clear_target()

    def set_target_enabled(self, on: bool) -> None:
        """关“实时发送”不发 STOP（避免重新标定）；设备会进 PAUSED。"""
        self.target_enabled = bool(on)
        if not on:
            self._outbox.clear_target()
        self._ev("target_enabled", self.target_enabled)

    def set_target_hz(self, hz: int) -> None:
        self.target_hz = max(1, min(50, int(hz)))
        self._next_target_ms = self._now()

    def set_hb_hz(self, hz: int) -> None:
        self.hb_hz = max(1, min(50, int(hz)))

    def set_target_source(self, name: str, origin: Optional[Pose] = None,
                          limits: Optional[WorkspaceLimits] = None) -> None:
        origin = origin or self.pending_target or INVALID_POSE
        if not origin.valid:
            if self.last_snapshot is not None and self.last_snapshot.q_ref.valid:
                origin = self.last_snapshot.q_ref
            else:
                origin = Pose(0, 0, 0)
        lim = limits or (self.params.limits() if self.params else WorkspaceLimits())
        ok = self.runner.set_source(name, origin, lim, self._now())
        self._ev("target_source", {"name": name, "active": ok})

    def stop_target_source(self) -> None:
        """停止目标源 = 只停止发送 TARGET。"""
        self.runner.stop()
        self.set_target_enabled(False)
        self._ev("target_source", {"name": self.runner.source_name, "active": False})
