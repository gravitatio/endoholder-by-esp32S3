"""模拟设备：协议V2设备侧状态机（纯逻辑，无 Qt / 无串口依赖）。

用途：
- python -m rt_gui.main --mock 时的对端（进程内 MockLink 对接）
- 自动化测试（共享案例、时序、故障注入、事件丢失、revision race、boot 复位）

所有 UI 处于 mock 模式时必须显示“模拟设备”标识（由 AppState.mock 驱动）。
行为镜像 docs/realtime_protocol_v2.md 第 8 节与固件计划 3.3 权限表。
"""

from __future__ import annotations

import math
import random
import time
from typing import Dict, List, Optional, Tuple

from . import protocol
from .protocol import (I32_MIN, LineSplitter, RX_MAX_BYTES, TX_MAX_BYTES,
                       U32_MAX, newer_seq)
from .models import HALF_DIAGONAL_MM, PARAM_SPECS, validate_param_relations

CAP_STR = "TARGET|CAL_GET|PARAM|DEBUG|FEED|TORQUE|HB|STOP"

# 固件默认参数（include/rt/types.h Params）
DEFAULT_PARAMS: Dict[str, object] = {
    "vmax_xy": 30.0, "amax_xy": 10.0, "vmax_yaw": 60.0, "amax_yaw": 20.0,
    "vmax_count": 6826.0, "amax_count": 2000.0,
    "home_vmax_xy": 2.0, "home_vmax_yaw": 5.0, "home_vmax_count": 500.0,
    "load_low": 20.0, "load_target": 60.0, "load_high": 500.0,
    "recover_low": 40.0, "recover_high": 80.0,
    "tension_low": 50.0, "tension_high": 70.0,
    "tension_recover_low": 55.0, "tension_recover_high": 65.0,
    "filter_tau_ms": 100.0, "confirm_ms": 200.0, "settle_ms": 100.0,
    "alpha_min": -4.0, "alpha_max": 6.0, "comp_step_frac": 0.1,
    "comp_rate_counts": 10.0, "comp_max_counts": 350.0,
    "control_hz": 100.0, "estimator_hz": 20.0, "learn_hz": 20.0,
    "telemetry_hz": 10.0, "learn_while_moving": False,
    "run_radius_mm": 30.0, "run_yaw_limit_deg": 180.0,
    "model_R": 68.9, "model_r": 16.0, "model_h": 95.75, "model_L": 117.0,
    "yaw_radius": 7.0, "winch_radius": 9.0,
    "length_sign": [-1, -1, -1, -1], "Lfixed": [0, 0, 0, 0],
    "hard_load": 550.0, "instant_load": 600.0, "hard_confirm_ms": 30.0,
    "feedback_age_ms": 30.0, "heartbeat_ms": 250.0, "target_ttl_ms": 250.0,
    "calibration_wait_ms": 2000.0, "calibration_speed_limit": 100.0, "calibration_pos_counts": 4.0,
    "calibration_xy_mm": 5.0, "calibration_yaw_deg": 10.0, "calibration_settle_ms": 250.0,
    "calibration_timeout_ms": 60000.0, "recovery_timeout_ms": 55000.0,
}

GEOMETRY_KEYS = frozenset({
    "model_R", "model_r", "model_h", "model_L", "yaw_radius", "winch_radius",
    "length_sign", "Lfixed",
})

LIVE_STATES = frozenset({"HOMING", "CALIBRATING", "RUN", "PAUSED"})
TARGET_STATES = frozenset({"RUN", "PAUSED"})
STOPPED_STATES = frozenset({"IDLE", "HOLD", "FAULT"})

K_COUNTS_PER_MM = 72.433


def _fmt_p(p: float) -> str:
    return f"{p:.9g}"


class MockDevice:
    """协议设备状态机。step(now_ms) 推进时间并产出待发帧。"""

    def __init__(self, seed: int = 1, params: Optional[Dict] = None,
                 home_ms: float = 800.0, cal_ms: float = 1500.0):
        self.rng = random.Random(seed)
        self.params: Dict[str, object] = dict(DEFAULT_PARAMS)
        if params:
            self.params.update(params)
        self.home_ms = home_ms
        self.cal_ms = cal_ms

        self.rev = 0
        self._boot_seq = 0
        self.boot = self._next_boot()
        self.state = "IDLE"
        self.session = 0
        self._session_counter = 0
        self.zero_valid = False
        self.cal_valid = False
        self.cal_rev = 0
        self.torque_on = False
        self.fault = "NONE"
        self.fault_active = False
        self.fault_latched = False
        self.fault_until_ms: Optional[float] = None

        self.sample_id = 0
        self._now_ms = 0.0
        self._last_step_ms: Optional[float] = None
        self._last_telemetry_ms: Optional[float] = None

        self.hb_age = 0.0
        self.target_age = 0.0
        self.applied_target: Optional[Tuple[float, float, float]] = None
        self.applied_seq: Optional[int] = None
        self.rx_seq: Optional[int] = None

        self.q_ref = [0.0, 0.0, 0.0]
        self.q_est = [0.0, 0.0, 0.0]
        self.pose_valid = False
        self._p0 = [0, 0, 0, 0]
        self.load_f = [self.params["load_target"]] * 4
        self.alpha = [0.0] * 4
        self.comp_mm = [0.0] * 4

        self.phase: Optional[str] = None
        self.phase_deadline_ms: Optional[float] = None

        self.feed: Optional[Dict] = None  # {'steps': int|None(连续), 'pos': int}
        self.debug = False

        # 应答缓存：seq → (cmd, payload_hash, [lines])，最近 16 条
        self.reply_cache: Dict[int, Tuple[str, int, List[str]]] = {}
        self._cache_order: List[int] = []

        # 场景开关
        self.inject_fault: List[Dict] = []          # {at_ms, fault, axis, duration_ms}
        self.drop_ready_events = 0                  # >0: 丢弃 EVT READY（CAL 行照发）
        self.rev_race = False                       # PARAM_GET 应答后偷偷 bump rev
        self.boot_reset_at_ms: Optional[float] = None
        self.save_fail = False                      # PARAM_SAVE → SAVE_FAILED
        self.cal_timeout = False                    # 标定阶段直接 CAL_TIMEOUT 故障

        self._out: List[str] = []

    # ------------------------------------------------------------------
    def _next_boot(self) -> int:
        self._boot_seq += 1
        return self.rng.randrange(1, 0xFFFFFFF0)

    def _emit(self, line: str) -> None:
        self._out.append(line)

    def _cache(self, seq: int, cmd: str, payload_note: str, lines: List[str]) -> None:
        self.reply_cache[seq] = (cmd, hash(payload_note), list(lines))
        self._cache_order.append(seq)
        while len(self._cache_order) > 16:
            old = self._cache_order.pop(0)
            self.reply_cache.pop(old, None)

    def _cached_reply(self, seq: int, cmd: str, payload_note: str) -> bool:
        """同 seq 同内容 → 重放原结果；同 seq 不同内容 → SEQ_CONFLICT。"""
        cached = self.reply_cache.get(seq)
        if cached is None:
            return False
        ccmd, chash, lines = cached
        if ccmd == cmd and chash == hash(payload_note):
            for ln in lines:
                self._emit(ln)
        else:
            self._emit(f"ERR,{seq},{cmd},SEQ_CONFLICT")
        return True

    # ------------------------------------------------------------------ 入口
    def feed_line(self, line: str) -> None:
        line = line.rstrip("\r\n")
        if not line:
            return
        if len(line.encode("ascii")) > RX_MAX_BYTES:
            self._emit("ERR,0,?,LINE_TOO_LONG")
            return
        self._dispatch(line)

    def step(self, now_ms: float) -> List[str]:
        """推进设备时钟，返回本步产生的所有输出行（含 feed_line 积累的应答）。"""
        self._now_ms = now_ms
        if self._last_step_ms is None:
            self._last_step_ms = now_ms
        dt = min(max(now_ms - self._last_step_ms, 0.0), 500.0)
        self._last_step_ms = now_ms

        self._scenarios(now_ms)
        self._timers(now_ms, dt)
        self._simulate(dt)
        self._telemetry(now_ms)
        out = self._out
        self._out = []
        return out

    # ------------------------------------------------------------------ 场景
    def _scenarios(self, now_ms: float) -> None:
        if self.boot_reset_at_ms is not None and now_ms >= self.boot_reset_at_ms:
            self.boot_reset_at_ms = None
            self.boot = self._next_boot()
            self.session = 0
            self.state = "IDLE"
            self.zero_valid = False
            self.cal_valid = False
            self.fault = "NONE"
            self.fault_active = self.fault_latched = False
            self.applied_target = None
            self.pose_valid = False
            self.phase = None
            self.feed = None
        for inj in list(self.inject_fault):
            if now_ms >= inj["at_ms"]:
                self.inject_fault.remove(inj)
                self._enter_fault(inj["fault"], duration_ms=inj.get("duration_ms", 0))

    def _enter_fault(self, fault: str, duration_ms: float = 0) -> None:
        if self.fault != "NONE":
            return
        self.fault = fault
        self.fault_active = True
        self.fault_latched = True
        self.fault_until_ms = self._now_ms + duration_ms if duration_ms > 0 else None
        self.state = "FAULT"
        self.session = 0
        if self.feed is not None:
            self.feed = None
            self._emit("EVT,0,FEED_ABORTED")

    def _timers(self, now_ms: float, dt: float) -> None:
        # 标定流程推进
        if self.phase == "HOMING" and now_ms >= (self.phase_deadline_ms or 0):
            self.phase = "CALIBRATING"
            self.phase_deadline_ms = now_ms + self.cal_ms
            self._emit(f"EVT,0,PHASE,name=CALIBRATING")
        elif self.phase == "CALIBRATING" and now_ms >= (self.phase_deadline_ms or 0):
            self._finish_calibration()
        # 故障超时
        if self.fault_active and self.fault_until_ms is not None \
                and now_ms >= self.fault_until_ms:
            self.fault_active = False
            self.fault_until_ms = None
        # 心跳/目标超时
        if self.state in LIVE_STATES and self.session:
            self.hb_age += dt
            if self.hb_age > float(self.params["heartbeat_ms"]):
                self.session = 0
                self.state = "HOLD"
                self.hb_age = 0.0
                self.applied_target = None
                self.feed = None
        if self.state == "RUN" and self.applied_target is not None:
            self.target_age += dt
            if self.target_age > float(self.params["target_ttl_ms"]):
                self.state = "PAUSED"   # 保留 session/标定
        # 连续 FEED 推进
        if self.feed is not None:
            steps = self.feed["steps"]
            rate = float(self.params["vmax_count"])
            self.feed["pos"] += int(rate * dt / 1000.0)
            if steps is not None and steps > 0 and self.feed["pos"] >= steps:
                done = steps
                self.feed = None
                self._emit(f"EVT,0,FEED_DONE,steps={done}")

    def _finish_calibration(self) -> None:
        self.phase = None
        self.phase_deadline_ms = None
        if self.cal_timeout:
            self._enter_fault("CAL_TIMEOUT")
            return
        self.cal_valid = True
        self.cal_rev += 1
        self.state = "RUN"
        t_us = int(self._now_ms * 1000)
        c0 = 72.4
        for axis in (1, 2, 3, 4):
            g = 2050 + self.rng.randrange(-20, 20)
            p = g + self.rng.randrange(-6, 6)
            self._emit(f"CAL,0,rev={self.cal_rev},axis={axis},c0_mm={c0:.3f},"
                       f"g_cal={g},p_cal={p},load={self.params['load_target']:.9g},"
                       f"t_us={t_us}")
        self._emit(f"END,0")
        if self.drop_ready_events > 0:
            self.drop_ready_events -= 1   # READY 事件丢失（CAL 行已发，STATUS 可恢复）
        else:
            self._emit(f"EVT,0,READY,session={self.session}")

    # ------------------------------------------------------------------ 仿真
    def _simulate(self, dt: float) -> None:
        vmax = float(self.params["vmax_xy"])
        if self.applied_target is not None and vmax > 0:
            tx, ty, tyaw = self.applied_target
            step = vmax * dt / 1000.0
            dx, dy = tx - self.q_ref[0], ty - self.q_ref[1]
            dist = math.hypot(dx, dy)
            if dist > 1e-6:
                k = min(step / dist, 1.0)
                self.q_ref[0] += dx * k
                self.q_ref[1] += dy * k
            dyaw = tyaw - self.q_ref[2]
            step_yaw = float(self.params["vmax_yaw"]) * dt / 1000.0
            self.q_ref[2] += max(-step_yaw, min(step_yaw, dyaw))
            self.pose_valid = self.zero_valid and self.cal_valid
        for i in range(3):
            self.q_est[i] = self.q_ref[i] + self.rng.uniform(-0.02, 0.02)
        # 四路 Load 演化
        target = float(self.params["load_target"])
        for i in range(4):
            base = target
            ph = i * math.pi / 2
            raw = base + 0.3 * base * math.sin(2 * math.pi * (self._now_ms / 4000.0) + ph) \
                + self.rng.uniform(-4, 4)
            raw = max(0.0, min(1023.0, raw))
            tau = max(float(self.params["filter_tau_ms"]), 1.0)
            self.load_f[i] += (raw - self.load_f[i]) * min(dt / tau, 1.0)
            # 学习：向 load_target 收敛的简化 α 更新
            err = target - self.load_f[i]
            if abs(err) > 5 and self.state in ("RUN", "PAUSED"):
                amin = float(self.params["alpha_min"])
                amax = float(self.params["alpha_max"])
                self.alpha[i] = max(amin, min(amax,
                    self.alpha[i] + 0.0005 * err * dt / 1000.0))
            self.comp_mm[i] = 72.4 * self.alpha[i]
        # 计数仿真
        for i in range(4):
            ang = 2 * math.pi * i / 4
            self._p0[i] = int(2048
                + (self.q_ref[0] * math.cos(ang) + self.q_ref[1] * math.sin(ang))
                * K_COUNTS_PER_MM * 0.3
                + self.rng.uniform(-1, 1))

    # ------------------------------------------------------------------ 遥测
    def _telemetry(self, now_ms: float) -> None:
        hz = float(self.params["telemetry_hz"])
        interval = 1000.0 / hz if hz > 0 else 100.0
        if self._last_telemetry_ms is None:
            self._last_telemetry_ms = now_ms
        emitted = 0
        while now_ms - self._last_telemetry_ms >= interval and emitted < 4:
            self._last_telemetry_ms += interval
            emitted += 1
            self.sample_id += 1
            self._emit(self._state_line())
            self._emit(self._cable_line())

    def _state_line(self) -> str:
        q_t = (f"{self.applied_target[0]:.5g}/{self.applied_target[1]:.5g}/"
               f"{self.applied_target[2]:.5g}") if self.applied_target is not None else "?"
        q_r = f"{self.q_ref[0]:.5g}/{self.q_ref[1]:.5g}/{self.q_ref[2]:.5g}"
        q_e = f"{self.q_est[0]:.5g}/{self.q_est[1]:.5g}/{self.q_est[2]:.5g}"
        if self.state in TARGET_STATES and self.applied_target is not None:
            ta = str(int(self.target_age))
        else:
            ta = "?"
        paused = "1" if self.state == "PAUSED" else "0"
        reset_ok = "1" if (self.state == "FAULT" and not self.fault_active) else "0"
        load_pause = "0"
        reason = "NONE"
        step_run = "1" if self.feed is not None else "0"
        step_pos = self.feed["pos"] if self.feed is not None else 0
        return (f"STATE,{self.sample_id},boot={self.boot},session={self.session},"
                f"t_us={int(self._now_ms * 1000)},state={self.state},"
                f"zero_valid={1 if self.zero_valid else 0},"
                f"cal_valid={1 if self.cal_valid else 0},"
                f"pose_valid={1 if self.pose_valid else 0},"
                f"rx_seq={self.rx_seq if self.rx_seq is not None else 0},"
                f"applied_seq={self.applied_seq if self.applied_seq is not None else 0},"
                f"q_target={q_t},q_ref={q_r},q_est={q_e},"
                f"heartbeat_age_ms={int(self.hb_age)},target_age_ms={ta},"
                f"paused={paused},param_rev={self.rev},"
                f"fault={self.fault},fault_latched={1 if self.fault_latched else 0},"
                f"reset_allowed={reset_ok},load_pause={load_pause},"
                f"pause_reason={reason},step_running={step_run},step_position={step_pos}")

    def _cable_line(self) -> str:
        p = "/".join(str(v) for v in self._p0)
        goal = "/".join(str(v + self.rng.randrange(-2, 3)) for v in self._p0)
        speed = "/".join(str(self.rng.randrange(0, 5)) for _ in range(4))
        sl = "/".join(str(int(self.load_f[i]))
                      for i in range(4))
        load = "/".join(str(abs(int(self.load_f[i])))
                        for i in range(4))
        lf = "/".join(f"{self.load_f[i]:.4g}" for i in range(4))
        alpha = "/".join(f"{self.alpha[i]:.4g}" for i in range(4))
        comp = "/".join(f"{self.comp_mm[i]:.4g}" for i in range(4))
        learn = "/".join("MONITOR" for _ in range(4))
        allowed = "/".join("1" for _ in range(4))
        freeze = "/".join("NONE" for _ in range(4))
        t = self.rng.randrange(350, 700)
        return (f"CABLE,{self.sample_id},p={p},goal={goal},speed={speed},"
                f"signed_load={sl},load={load},load_filtered={lf},alpha={alpha},"
                f"comp_mm={comp},learn_state={learn},learn_allowed={allowed},"
                f"freeze_reason={freeze},fresh_mask=15,age_ms=0/0/0/0,"
                f"voltage=120/120/120/120,temp=40/40/40/40,status=0/0/0/0,moving=0/0/0/0,"
                f"read_us={t},calc_us={t},write_us={t},cycle_us={t},max_cycle_us={t},"
                f"lateness_us=0,deadline_miss=0,estimator_us={t},max_estimator_us={t},"
                f"telemetry_drop=0,event_drop=0,superseded=0")

    # ------------------------------------------------------------------ 命令
    def _dispatch(self, line: str) -> None:
        # 透传模式优先于一切解析：除 "+++" 外不解释、不回复
        if self.debug:
            if line.strip() == "+++":
                self.debug = False
                self.state = "IDLE"
                self.zero_valid = False
                self.cal_valid = False
                self.session = 0
                self._emit("EVT,0,DEBUG_EXITED")
            return
        tokens = line.split(",")
        cmd = tokens[0]
        args = tokens[1:]
        seq_raw = args[0] if args else ""
        seq = protocol.parse_u32(seq_raw)
        if seq is None:
            name = cmd if cmd and all(c.isalnum() or c == "_" for c in cmd) else "?"
            self._emit(f"ERR,0,{name},INVALID_NUMBER")
            return
        rest = args[1:]
        handler = getattr(self, f"_cmd_{cmd}", None)
        if handler is None:
            self._emit(f"ERR,{seq},{cmd},UNKNOWN_COMMAND")
            return
        handler(seq, rest)

    def _need_args(self, seq: int, cmd: str, rest: List[str], n: int) -> Optional[List[str]]:
        if len(rest) != n:
            self._emit(f"ERR,{seq},{cmd},PARSE")
            return None
        return rest

    def _cmd_HELLO(self, seq: int, rest: List[str]) -> None:
        self._emit(f"INFO,{seq},proto=2,boot={self.boot},session={self.session},"
                   f"state={self.state},cap={CAP_STR}")

    def _cmd_ZERO(self, seq: int, rest: List[str]) -> None:
        if rest:
            self._emit(f"ERR,{seq},ZERO,PARSE")
            return
        note = f"ZERO,{seq}"
        if self._cached_reply(seq, "ZERO", note):
            return
        if self.state not in ("IDLE", "HOLD"):
            self._emit(f"ERR,{seq},ZERO,NOT_RUNNING")
            self._cache(seq, "ZERO", note, [f"ERR,{seq},ZERO,NOT_RUNNING"])
            return
        if self.fault_latched:
            self._emit(f"ERR,{seq},ZERO,FAULT_LATCHED")
            self._cache(seq, "ZERO", note, [f"ERR,{seq},ZERO,FAULT_LATCHED"])
            return
        self.zero_valid = True
        self.cal_valid = False
        self._emit(f"ACK,{seq},ZERO,APPLIED")
        self._cache(seq, "ZERO", note, [f"ACK,{seq},ZERO,APPLIED"])

    def _cmd_START(self, seq: int, rest: List[str]) -> None:
        note = f"START,{seq}"
        if self._cached_reply(seq, "START", note):
            return
        if self.state not in ("IDLE", "HOLD"):
            self._emit(f"ERR,{seq},START,NOT_RUNNING")
            self._cache(seq, "START", note, [f"ERR,{seq},START,NOT_RUNNING"])
            return
        if self.fault_latched:
            self._emit(f"ERR,{seq},START,FAULT_LATCHED")
            self._cache(seq, "START", note, [f"ERR,{seq},START,FAULT_LATCHED"])
            return
        self._session_counter += 1
        self.session = self._session_counter
        self.state = "HOMING"
        self.phase = "HOMING"
        self.phase_deadline_ms = self._now_ms + self.home_ms
        self.hb_age = 0.0
        self.target_age = 0.0
        lines = [f"ACK,{seq},START,ACCEPTED",
                 f"EVT,{seq},STARTING,session={self.session}",
                 f"EVT,{seq},PHASE,name=HOMING"]
        for ln in lines:
            self._emit(ln)
        self._cache(seq, "START", note, [lines[0]])

    def _cmd_TARGET(self, seq: int, rest: List[str]) -> None:
        if len(rest) != 5:
            self._emit(f"ERR,{seq},TARGET,PARSE")
            return
        sess = protocol.parse_u32(rest[0])
        x = protocol.parse_f32(rest[1])
        y = protocol.parse_f32(rest[2])
        yaw = protocol.parse_f32(rest[3])
        ttl = protocol.parse_u32(rest[4])
        if None in (sess, x, y, yaw, ttl):
            self._emit(f"ERR,{seq},TARGET,INVALID_NUMBER")
            return
        if not (protocol.MIN_TTL_MS <= ttl <= protocol.MAX_TTL_MS):
            self._emit(f"ERR,{seq},TARGET,INVALID_TTL")
            return
        if self.state not in TARGET_STATES:
            code = "NOT_READY" if self.state in ("HOMING", "CALIBRATING") else "NOT_RUNNING"
            self._emit(f"ERR,{seq},TARGET,{code}")
            return
        if sess != self.session or self.session == 0:
            self._emit(f"ERR,{seq},TARGET,NOT_RUNNING")
            return
        rr = float(self.params["run_radius_mm"])
        ryl = float(self.params["run_yaw_limit_deg"])
        if (math.hypot(x, y) > rr + 1e-9
                or abs(x) + abs(y) > HALF_DIAGONAL_MM + 1e-9
                or abs(yaw) > ryl + 1e-9):
            self._emit(f"ERR,{seq},TARGET,OUT_OF_RANGE")
            return
        self.rx_seq = seq
        if self.applied_seq is None or newer_seq(seq, self.applied_seq):
            self.applied_seq = seq
            self.applied_target = (x, y, yaw)
            self.target_age = 0.0
            if self.state == "PAUSED":
                self.state = "RUN"
            self._emit(f"ACK,{seq},TARGET,RECEIVED")

    def _cmd_HB(self, seq: int, rest: List[str]) -> None:
        if len(rest) != 1:
            self._emit(f"ERR,{seq},HB,PARSE")
            return
        sess = protocol.parse_u32(rest[0])
        if sess is None or sess != self.session or self.state not in LIVE_STATES:
            self._emit(f"ERR,{seq},HB,NOT_RUNNING")
            return
        self.hb_age = 0.0  # 心跳：不回 ACK

    def _cmd_STOP(self, seq: int, rest: List[str]) -> None:
        # STOP 绕过应答缓存：安全语义要求 STOP 总是立即执行，即使 seq 与
        # 上一次 GUI 会话缓存的历史命令冲突（GUI 重连后 seq 从 1 重新开始）。
        # 不写入缓存，重复 STOP 每次都真正执行。
        if self.feed is not None:
            self.feed = None
            self._emit("EVT,0,FEED_ABORTED")
        self.session = 0
        self.state = "HOLD"
        self.applied_target = None
        self._emit(f"ACK,{seq},STOP,ACCEPTED")
        self._emit(f"EVT,{seq},STOPPED,reason=USER")

    def _cmd_STATUS(self, seq: int, rest: List[str]) -> None:
        note = f"STATUS,{seq}"
        if self._cached_reply(seq, "STATUS", note):
            return
        self._emit(f"ACK,{seq},STATUS,APPLIED")
        self.sample_id += 1
        self._emit(self._state_line())
        self._emit(self._cable_line())
        self._cache(seq, "STATUS", note, [f"ACK,{seq},STATUS,APPLIED"])

    def _cmd_RESET(self, seq: int, rest: List[str]) -> None:
        note = f"RESET,{seq}"
        if self._cached_reply(seq, "RESET", note):
            return
        if self.state != "FAULT":
            self._emit(f"ERR,{seq},RESET,NOT_RUNNING")
            self._cache(seq, "RESET", note, [f"ERR,{seq},RESET,NOT_RUNNING"])
            return
        if self.fault_active:
            self._emit(f"ERR,{seq},RESET,FAULT_LATCHED")
            self._cache(seq, "RESET", note, [f"ERR,{seq},RESET,FAULT_LATCHED"])
            return
        self.fault = "NONE"
        self.fault_latched = False
        self.state = "IDLE"
        self._emit(f"ACK,{seq},RESET,APPLIED")
        self._cache(seq, "RESET", note, [f"ACK,{seq},RESET,APPLIED"])

    def _cmd_TORQUE(self, seq: int, rest: List[str]) -> None:
        note = f"TORQUE,{seq}"
        if self._cached_reply(seq, "TORQUE", note):
            return
        if self.state not in STOPPED_STATES:
            self._emit(f"ERR,{seq},TORQUE,NOT_RUNNING")
            self._cache(seq, "TORQUE", note, [f"ERR,{seq},TORQUE,NOT_RUNNING"])
            return
        if len(rest) != 1 or rest[0] not in ("0", "1"):
            self._emit(f"ERR,{seq},TORQUE,OUT_OF_RANGE")
            self._cache(seq, "TORQUE", note, [f"ERR,{seq},TORQUE,OUT_OF_RANGE"])
            return
        self.torque_on = rest[0] == "1"
        if not self.torque_on:
            self.zero_valid = False
            self.cal_valid = False
            self.session = 0
        self._emit(f"ACK,{seq},TORQUE,APPLIED")
        self._cache(seq, "TORQUE", note, [f"ACK,{seq},TORQUE,APPLIED"])

    def _cmd_FEED(self, seq: int, rest: List[str]) -> None:
        note = f"FEED,{seq}"
        if self._cached_reply(seq, "FEED", note):
            return
        if self.state not in TARGET_STATES:
            self._emit(f"ERR,{seq},FEED,NOT_RUNNING")
            self._cache(seq, "FEED", note, [f"ERR,{seq},FEED,NOT_RUNNING"])
            return
        if self.feed is not None:
            self._emit(f"ERR,{seq},FEED,BUSY")
            self._cache(seq, "FEED", note, [f"ERR,{seq},FEED,BUSY"])
            return
        if len(rest) != 1:
            self._emit(f"ERR,{seq},FEED,PARSE")
            return
        steps = protocol.parse_i32(rest[0])
        if steps is None or steps == I32_MIN:
            self._emit(f"ERR,{seq},FEED,OUT_OF_RANGE")
            self._cache(seq, "FEED", note, [f"ERR,{seq},FEED,OUT_OF_RANGE"])
            return
        self.feed = {"steps": steps if steps > 0 else None, "pos": 0}
        self._emit(f"ACK,{seq},FEED,ACCEPTED")
        self._cache(seq, "FEED", note, [f"ACK,{seq},FEED,ACCEPTED"])

    def _cmd_PARAM_GET(self, seq: int, rest: List[str]) -> None:
        note = f"PARAM_GET,{seq}"
        if self._cached_reply(seq, "PARAM_GET", note):
            return
        lines = self._param_lines(seq)
        for ln in lines:
            self._emit(ln)
        self._cache(seq, "PARAM_GET", note, lines)
        if self.rev_race:
            self.rev += 1  # 模拟应答后设备侧并发修改

    def _param_lines(self, seq: int) -> List[str]:
        parts = [f"PARAM,{seq},rev={self.rev}"]
        for k, v in self.params.items():
            spec = PARAM_SPECS.get(k)
            if spec and spec.kind in ("signs", "lengths"):
                parts.append(f"{k}={'/'.join(str(x) for x in v)}")
            elif spec and spec.kind == "flag":
                parts.append(f"{k}={1 if v else 0}")
            elif isinstance(v, float):
                parts.append(f"{k}={_fmt_p(v)}")
            else:
                parts.append(f"{k}={v}")
        if self.zero_valid:
            parts.append("mechanical_min=1024/1024/1024/1024")
            parts.append("mechanical_max=28672/28672/28672/28672")
        else:
            parts.append("mechanical_min=?")
            parts.append("mechanical_max=?")
        parts.append("workspace_side_mm=85")
        parts.append("voltage_min=60")
        parts.append("voltage_max=140")
        parts.append("temperature_max=70")
        parts.append("firmware_version=2")
        lines = [",".join(parts[:40])]  # 简化：单行（真实设备可能多行，解析器已支持）
        if len(parts) > 40:
            lines.append(f"PARAM,{seq},rev={self.rev}," + ",".join(parts[40:]))
        lines.append(f"END,{seq}")
        return lines

    def _cmd_CAL_GET(self, seq: int, rest: List[str]) -> None:
        note = f"CAL_GET,{seq}"
        if self._cached_reply(seq, "CAL_GET", note):
            return
        if not self.cal_valid:
            self._emit(f"ERR,{seq},CAL_GET,NOT_CALIBRATED")
            self._cache(seq, "CAL_GET", note, [f"ERR,{seq},CAL_GET,NOT_CALIBRATED"])
            return
        lines = []
        t_us = int(self._now_ms * 1000)
        for axis in (1, 2, 3, 4):
            lines.append(f"CAL,{seq},rev={self.cal_rev},axis={axis},c0_mm=72.400,"
                         f"g_cal=2050,p_cal=2052,load={_fmt_p(self.params['load_target'])},"
                         f"t_us={t_us}")
        lines.append(f"END,{seq}")
        for ln in lines:
            self._emit(ln)
        self._cache(seq, "CAL_GET", note, lines)

    def _cmd_PARAM_SET(self, seq: int, rest: List[str]) -> None:
        note = f"PARAM_SET,{seq}"
        if self._cached_reply(seq, "PARAM_SET", note):
            return
        if not rest:
            self._emit(f"ERR,{seq},PARAM_SET,PARSE")
            return
        base_rev = protocol.parse_u32(rest[0])
        if base_rev is None or base_rev != self.rev:
            self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
            self._cache(seq, "PARAM_SET", note, [f"ERR,{seq},PARAM_SET,INVALID_CONFIG"])
            return
        assignments: Dict[str, object] = {}
        for tok in rest[1:]:
            if "=" not in tok:
                self._emit(f"ERR,{seq},PARAM_SET,PARSE")
                return
            k, _, v = tok.partition("=")
            spec = PARAM_SPECS.get(k)
            if spec is None or spec.rw in ("derived", "readonly"):
                self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
                self._cache(seq, "PARAM_SET", note, [f"ERR,{seq},PARAM_SET,INVALID_CONFIG"])
                return
            if spec.rw == "stop" and self.state in TARGET_STATES:
                self._emit(f"ERR,{seq},PARAM_SET,NOT_RUNNING")
                self._cache(seq, "PARAM_SET", note, [f"ERR,{seq},PARAM_SET,NOT_RUNNING"])
                return
            if spec.kind in ("signs", "lengths"):
                parts = v.split(",")
                vals = [protocol.parse_i32(p) for p in parts]
                if len(parts) != 4 or any(x is None for x in vals):
                    self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
                    self._cache(seq, "PARAM_SET", note,
                                [f"ERR,{seq},PARAM_SET,INVALID_CONFIG"])
                    return
                assignments[k] = vals
            elif spec.kind == "flag":
                if v.strip() not in ("0", "1"):
                    self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
                    return
                assignments[k] = v.strip() == "1"
            else:
                val = protocol.parse_f32(v)
                if val is None:
                    self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
                    self._cache(seq, "PARAM_SET", note,
                                [f"ERR,{seq},PARAM_SET,INVALID_CONFIG"])
                    return
                if spec.kind == "uint" and (val < 0 or val != int(val)):
                    self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
                    return
                assignments[k] = val
        merged = dict(self.params)
        merged.update(assignments)
        errs = validate_param_relations(merged)
        if errs:
            self._emit(f"ERR,{seq},PARAM_SET,INVALID_CONFIG")
            self._cache(seq, "PARAM_SET", note, [f"ERR,{seq},PARAM_SET,INVALID_CONFIG"])
            return
        # 收紧工作区且当前位姿在外 → CURRENT_POSE_OUTSIDE
        for k in ("run_radius_mm", "run_yaw_limit_deg"):
            if k in assignments:
                old = float(self.params[k])
                new = float(assignments[k])
                if new < old and self.pose_valid:
                    x, y, yaw = self.q_ref
                    if k == "run_radius_mm" and math.hypot(x, y) > new + 1e-9:
                        self._emit(f"ERR,{seq},PARAM_SET,CURRENT_POSE_OUTSIDE")
                        self._cache(seq, "PARAM_SET", note,
                                    [f"ERR,{seq},PARAM_SET,CURRENT_POSE_OUTSIDE"])
                        return
                    if k == "run_yaw_limit_deg" and abs(yaw) > new + 1e-9:
                        self._emit(f"ERR,{seq},PARAM_SET,CURRENT_POSE_OUTSIDE")
                        self._cache(seq, "PARAM_SET", note,
                                    [f"ERR,{seq},PARAM_SET,CURRENT_POSE_OUTSIDE"])
                        return
        self.params.update(assignments)
        self.rev += 1
        if GEOMETRY_KEYS & set(assignments):
            self.zero_valid = False
            self.cal_valid = False
        self._emit(f"ACK,{seq},PARAM_SET,APPLIED,rev={self.rev}")
        self._cache(seq, "PARAM_SET", note, [f"ACK,{seq},PARAM_SET,APPLIED,rev={self.rev}"])

    def _cmd_PARAM_SAVE(self, seq: int, rest: List[str]) -> None:
        note = f"PARAM_SAVE,{seq}"
        if self._cached_reply(seq, "PARAM_SAVE", note):
            return
        if self.state not in ("IDLE", "HOLD"):
            self._emit(f"ERR,{seq},PARAM_SAVE,NOT_RUNNING")
            self._cache(seq, "PARAM_SAVE", note, [f"ERR,{seq},PARAM_SAVE,NOT_RUNNING"])
            return
        if self.save_fail:
            self._emit(f"ERR,{seq},PARAM_SAVE,SAVE_FAILED")
            self._cache(seq, "PARAM_SAVE", note, [f"ERR,{seq},PARAM_SAVE,SAVE_FAILED"])
            return
        self._emit(f"ACK,{seq},PARAM_SAVE,APPLIED,rev={self.rev}")
        self._cache(seq, "PARAM_SAVE", note, [f"ACK,{seq},PARAM_SAVE,APPLIED,rev={self.rev}"])

    def _cmd_DEBUG(self, seq: int, rest: List[str]) -> None:
        note = f"DEBUG,{seq}"
        if self._cached_reply(seq, "DEBUG", note):
            return
        if self.state not in ("IDLE", "HOLD"):
            self._emit(f"ERR,{seq},DEBUG,NOT_RUNNING")
            self._cache(seq, "DEBUG", note, [f"ERR,{seq},DEBUG,NOT_RUNNING"])
            return
        self.debug = True
        self.state = "DEBUG"
        self._emit(f"ACK,{seq},DEBUG,ACCEPTED")
        self._emit(f"EVT,{seq},DEBUG_READY")
        self._cache(seq, "DEBUG", note, [f"ACK,{seq},DEBUG,ACCEPTED"])


class MockLink:
    """GUI 与 MockDevice 的进程内对接：FakePort 的 pump 驱动整个世界。"""

    def __init__(self, device: Optional[MockDevice] = None, clock=time.monotonic):
        self.device = device or MockDevice()
        self.clock = clock
        from .transport import FakePort  # 延迟导入：保持 mock_device 无 Qt 依赖
        self.port = FakePort(name="MOCK")
        self._splitter = LineSplitter(max_line=TX_MAX_BYTES)  # 放宽：>512 的行由设备侧判定 LINE_TOO_LONG
        self.port.pump = self._pump
        self.fed: List[str] = []       # 诊断：喂给设备的每一行
        self.stepped: int = 0          # 诊断：step 调用次数

    def _pump(self) -> None:
        self.pump_once(self.clock() * 1000.0)

    def pump_once(self, now_ms: float) -> List[str]:
        while self.port.tx_log:
            data = self.port.tx_log.pop(0)
            for line in self._splitter.push(data):
                self.fed.append(line)
                self.device.feed_line(line)
        out = self.device.step(now_ms)
        self.stepped += 1
        for line in out:
            self.port.inject_rx(line.encode("ascii") + b"\n")
        return out
