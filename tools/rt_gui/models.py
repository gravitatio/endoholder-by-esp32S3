"""模型层：不可变状态快照、参数规格与校验、故障与数据有效性。

无 Qt 依赖。快照均为 frozen dataclass，跨线程安全。
AppState 是 GUI 线程拥有的视图模型（可变，仅 GUI 线程访问），页面绑定它。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace
from enum import Enum
from typing import Any, Dict, Iterable, List, Optional, Tuple

from . import protocol
from .protocol import CalLine, CableLine, ParamLine, StateLine

# ---------------------------------------------------------------------------
# 枚举与闭集
# ---------------------------------------------------------------------------
class State(str, Enum):
    IDLE = "IDLE"
    HOMING = "HOMING"
    CALIBRATING = "CALIBRATING"
    RUN = "RUN"
    PAUSED = "PAUSED"
    STOPPING = "STOPPING"
    HOLD = "HOLD"
    FAULT = "FAULT"
    DEBUG = "DEBUG"


_STATE_BY_NAME = {s.value: s for s in State}


def parse_state(s: str) -> Optional[State]:
    return _STATE_BY_NAME.get(s)


# 状态 → 显示名（中文）
STATE_LABELS = {
    State.IDLE: "空闲",
    State.HOMING: "回零中",
    State.CALIBRATING: "标定中",
    State.RUN: "运行",
    State.PAUSED: "已暂停（目标超时）",
    State.STOPPING: "停止中",
    State.HOLD: "保持",
    State.FAULT: "故障",
    State.DEBUG: "调试透传",
}

FAULT_NAMES = frozenset({
    "FEEDBACK_LOST", "HARD_LOAD", "DEVICE", "COUNT_JUMP", "COUNT_LIMIT",
    "TRACKING", "MODEL", "POSE_ERROR", "COMP_LIMIT", "RECALIBRATE",
    "CAL_TIMEOUT", "CAL_STEPS", "CAL_TRAVEL", "CAL_POSE", "CAL_SETTLE",
    "LOAD_RECOVERY_TIMEOUT", "DEADLINE", "ESTOP", "BUS_CONFIG", "WRITE_FAILED",
})

FAULT_LABELS = {
    "FEEDBACK_LOST": "反馈丢失",
    "HARD_LOAD": "硬性高载",
    "DEVICE": "设备异常",
    "COUNT_JUMP": "计数跳变",
    "COUNT_LIMIT": "计数超限",
    "TRACKING": "跟踪超差",
    "MODEL": "模型超差",
    "POSE_ERROR": "位姿超差",
    "COMP_LIMIT": "补偿超限",
    "RECALIBRATE": "需要重新标定",
    "CAL_TIMEOUT": "标定超时",
    "CAL_STEPS": "标定步数不足",
    "CAL_TRAVEL": "标定行程不足",
    "CAL_POSE": "标定位姿超差",
    "CAL_SETTLE": "标定未稳定",
    "LOAD_RECOVERY_TIMEOUT": "恢复调节超时",
    "DEADLINE": "实时截止错过",
    "ESTOP": "急停",
    "BUS_CONFIG": "总线配置异常",
    "WRITE_FAILED": "写入失败",
}

ACK_ACTIONS = frozenset({"RECEIVED", "ACCEPTED", "APPLIED", "STOPPED", "REJECTED"})

ERR_CODES = frozenset({
    "UNKNOWN_COMMAND", "PARSE", "INVALID_NUMBER", "INVALID_TTL", "INVALID_CONFIG",
    "OUT_OF_RANGE", "NOT_READY", "NOT_RUNNING", "NOT_CALIBRATED", "SEQ_CONFLICT",
    "BUSY", "LINE_TOO_LONG", "NO_FEEDBACK", "SAVE_FAILED", "CURRENT_POSE_OUTSIDE",
    "FAULT_LATCHED", "LIMIT",
})

# 哪些故障解除后需要重新 ZERO / 标定（显示在故障栏）
FAULT_NEEDS_REZERO = frozenset({"COUNT_JUMP", "BUS_CONFIG", "WRITE_FAILED", "MODEL"})

# TARGET/HB 有效状态（设备接受）
_LIVE_STATES = frozenset({State.HOMING, State.CALIBRATING, State.RUN, State.PAUSED})
TARGET_ACCEPT_STATES = frozenset({State.RUN, State.PAUSED})


# ---------------------------------------------------------------------------
# 位姿与工作区
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    valid: bool = True

    def finite(self) -> bool:
        return all(math.isfinite(v) for v in (self.x, self.y, self.yaw))


INVALID_POSE = Pose(valid=False)


def parse_pose_field(s: str) -> Pose:
    """解析 q_target/q_ref/q_est 字段："1.2/3.4/5.6" 或 "?"。"""
    if s.strip() == "?":
        return INVALID_POSE
    parts = s.split("/")
    if len(parts) != 3:
        return INVALID_POSE
    vals = [protocol.parse_f32(p) for p in parts]
    if any(v is None for v in vals):
        return INVALID_POSE
    return Pose(x=vals[0], y=vals[1], yaw=vals[2], valid=True)


# 菱形工作区半对角线（firmware: MOVE_WORKSPACE_HALF_DIAGONAL_MM）
HALF_DIAGONAL_MM = 60.104
WORKSPACE_SIDE_MM = 85.0


@dataclass(frozen=True)
class WorkspaceLimits:
    """设备当前工作区约束（来自设备参数，不写死）。"""
    run_radius_mm: float = 30.0
    run_yaw_limit_deg: float = 180.0
    half_diag_mm: float = HALF_DIAGONAL_MM

    def contains(self, x: float, y: float, yaw: float) -> bool:
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return False
        if math.hypot(x, y) > self.run_radius_mm + 1e-9:
            return False
        if abs(x) + abs(y) > self.half_diag_mm + 1e-9:
            return False
        if abs(yaw) > self.run_yaw_limit_deg + 1e-9:
            return False
        return True

    def clamp_xy(self, x: float, y: float) -> Tuple[float, float]:
        """径向夹到 run_radius 圆内（拖动目标点用）。"""
        r = math.hypot(x, y)
        if r <= self.run_radius_mm or r <= 0:
            return x, y
        k = self.run_radius_mm / r
        return x * k, y * k


# ---------------------------------------------------------------------------
# 参数规格（编辑/显示元数据 + 固件校验镜像）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ParamSpec:
    key: str
    rw: str                     # "hot" | "stop" | "derived" | "readonly"
    label: str
    unit: str = ""
    kind: str = "float"         # float | uint | int | flag | signs | lengths
    default: Any = None
    vmin: float = -1e9
    vmax: float = 1e9
    step: float = 1.0
    decimals: int = 3
    help: str = ""
    options: Tuple[Any, ...] = ()   # kind == "choices" 时的合法取值


def _f(key, label, unit, default, vmin, vmax, step, decimals, help_=""):
    return ParamSpec(key, "hot", label, unit, "float", default, vmin, vmax, step, decimals, help_)


def _u(key, label, unit, default, vmin, vmax, help_=""):
    return ParamSpec(key, "hot", label, unit, "uint", default, vmin, vmax, 1, 0, help_)


def _stop(spec: ParamSpec) -> ParamSpec:
    return replace(spec, rw="stop")


PARAM_SPECS: Dict[str, ParamSpec] = {}
_PARAM_ORDER: List[str] = []


def _reg(spec: ParamSpec) -> None:
    PARAM_SPECS[spec.key] = spec
    _PARAM_ORDER.append(spec.key)


# ---- 运行中可修改（热参数）----
_reg(_f("vmax_xy", "XY 最大速度", "mm/s", 30, 0.1, 300, 0.1, 1))
_reg(_f("amax_xy", "XY 最大加速度", "mm/s²", 10, 0.1, 1000, 0.5, 1))
_reg(_f("vmax_yaw", "偏航最大速度", "°/s", 60, 0.1, 360, 0.1, 1))
_reg(_f("amax_yaw", "偏航最大加速度", "°/s²", 20, 0.1, 2000, 0.5, 1))
_reg(_u("vmax_count", "收绳最大速度（默认约 100 rpm）", "counts/s", 6826, 1, 100000,
        "4096 counts/rev：100 rpm ≈ 6826.67 counts/s；取 6826。平台速度仍受 XY、偏航及加速度限制"))
_reg(_u("amax_count", "收绳最大加速度", "counts/s²", 2000, 1, 1000000))
_reg(_u("load_low", "旧低载阈值", "Load", 20, 0, 1023, "旧固件运行阈值；新固件使用运行收紧阈值"))
_reg(_u("load_target", "目标负载", "Load", 60, 0, 1023))
_reg(_u("load_high", "高载暂停阈值", "Load", 500, 0, 1023))
_reg(_u("recover_low", "标定恢复下限", "Load", 40, 0, 1023))
_reg(_u("recover_high", "标定恢复上限", "Load", 80, 0, 1023))
_reg(_u("tension_low", "运行收紧阈值", "Load", 50, 0, 1023))
_reg(_u("tension_high", "运行放松阈值", "Load", 70, 0, 1023))
_reg(_u("tension_recover_low", "运行恢复下限", "Load", 55, 0, 1023))
_reg(_u("tension_recover_high", "运行恢复上限", "Load", 65, 0, 1023))
_reg(_u("filter_tau_ms", "滤波时间常数", "ms", 100, 0, 5000))
_reg(_u("confirm_ms", "超限确认时间", "ms", 200, 0, 5000))
_reg(_u("settle_ms", "稳定判定时间", "ms", 100, 0, 5000))
_reg(_f("alpha_min", "补偿 α 下限", "", -4.0, -10, 0, 0.01, 2))
_reg(_f("alpha_max", "补偿 α 上限", "", 6.0, 0, 10, 0.01, 2))
_reg(_f("comp_step_frac", "补偿单步比例", "/s", 0.1, 0.01, 1.0, 0.01, 2))
_reg(_u("comp_rate_counts", "补偿速率上限", "counts/s", 10, 0, 30719))
_reg(_u("comp_max_counts", "补偿最大累计", "counts", 350, 0, 30719))
_reg(ParamSpec("telemetry_hz", "hot", "遥测频率", "Hz", "choices", 10, None, None, None, 0, "允许 10 或 20", (10, 20)))
_reg(ParamSpec("learn_while_moving", "hot", "运动中学习", "", "flag", False, None, None, None, 0, "允许运动中更新 α"))

# ---- 停止时修改 ----
_reg(_stop(ParamSpec("control_hz", "stop", "控制频率", "Hz", "choices", 100, None, None, None, 0, "允许 50/100/200；200 默认被固件拒绝", (50, 100, 200))))
_reg(_stop(ParamSpec("estimator_hz", "stop", "估计器频率", "Hz", "choices", 20, None, None, None, 0, "须 ≤ 控制频率", (10, 20, 50, 100))))
_reg(_stop(ParamSpec("learn_hz", "stop", "学习频率", "Hz", "choices", 20, None, None, None, 0, "须 ≤ 控制频率", (10, 20, 50, 100))))
_reg(_stop(_f("run_radius_mm", "运行半径", "mm", 30, 0.5, 52, 0.5, 1, "圆工作区半径，须 ≤ 几何极限")))
_reg(_stop(_f("run_yaw_limit_deg", "偏航限位", "°", 180, 0, 270, 5, 0)))
_reg(_stop(_f("model_R", "模型 R", "mm", 68.9, 1, 300, 0.1, 1)))
_reg(_stop(_f("model_r", "模型 r", "mm", 16, 1, 300, 0.1, 1)))
_reg(_stop(_f("model_h", "模型 h", "mm", 95.75, 1, 500, 0.1, 2)))
_reg(_stop(_f("model_L", "模型 L", "mm", 117, 1, 500, 0.1, 1)))
_reg(_stop(_f("yaw_radius", "偏航半径", "mm", 7, 0.5, 100, 0.1, 1)))
_reg(_stop(_f("winch_radius", "绞盘半径", "mm", 9, 0.5, 100, 0.1, 1)))
_reg(_stop(ParamSpec("length_sign", "stop", "长度符号[4]", "", "signs", None, None, None, None, 0, "四路 -1/+1")))
_reg(_stop(ParamSpec("Lfixed", "stop", "固定绳长[4]", "mm", "lengths", None, None, None, None, 0, "四路长度；0=自由")))
_reg(_stop(_u("hard_load", "硬性高载阈值", "Load", 550, 0, 1023)))
_reg(_stop(_u("instant_load", "瞬时超载阈值", "Load", 600, 0, 1023)))
_reg(_stop(_u("hard_confirm_ms", "硬高载确认", "ms", 30, 0, 5000)))
_reg(_stop(_u("feedback_age_ms", "反馈超时", "ms", 30, 0, 2000)))
_reg(_stop(_u("heartbeat_ms", "心跳超时", "ms", 250, 50, 2000, "设备侧判定 HOLD 的超时")))
_reg(_stop(_u("target_ttl_ms", "目标 TTL", "ms", 250, 50, 2000, "断流进 PAUSED 的超时")))
_reg(_stop(_f("home_vmax_xy", "回零 XY 速度", "mm/s", 2, 0.1, 100, 0.1, 1)))
_reg(_stop(_f("home_vmax_yaw", "回零偏航速度", "°/s", 5, 0.1, 200, 0.1, 1)))
_reg(_stop(_u("home_vmax_count", "回零收绳速度", "counts/s", 500, 1, 100000)))
_reg(_stop(_u("calibration_timeout_ms", "标定超时", "ms", 60000, 1000, 120000)))
_reg(_stop(_u("recovery_timeout_ms", "恢复调节超时", "ms", 55000, 1000, 300000)))

_reg(_stop(_f("calibration_xy_mm", "标定 XY 容差", "mm", 5, 0.1, 20, 0.1, 1, "编码器推算位姿的每轴容差；松绳时不等于真实位姿")))
_reg(_stop(_f("calibration_yaw_deg", "标定偏航容差", "°", 10, 0.1, 45, 0.5, 1)))
_reg(_stop(_u("calibration_settle_ms", "标定停稳等待", "ms", 250, 50, 2000, "等待后采集 100 ms 平均 Load 再决定收放")))

_reg(_stop(_u("calibration_wait_ms", "标定停稳超时", "ms", 2000, 250, 10000, "单步插值结束后开始计时，需不小于稳定判定时间")))
_reg(_stop(_u("calibration_speed_limit", "标定静止速度上限", "寄存器单位", 100, 0, 1000, "四路速度幅值均不超过此值；只影响启动标定")))
_reg(_stop(_u("calibration_pos_counts", "标定位置抖动容差", "counts", 4, 1, 100, "相对本次静止计时起点的位置允许偏差；只影响启动标定")))

# ---- 派生/只读（只显示）----
_reg(ParamSpec("mechanical_min", "derived", "机械最小计数[4]", "counts", "lengths", None, None, None, None, 0,
               "ZERO 无效时为 ?"))
_reg(ParamSpec("mechanical_max", "derived", "机械最大计数[4]", "counts", "lengths", None, None, None, None, 0,
               "ZERO 无效时为 ?"))
_reg(ParamSpec("workspace_side_mm", "readonly", "工作区边长", "mm", "float", WORKSPACE_SIDE_MM, None, None, None, 2))
_reg(ParamSpec("voltage_min", "readonly", "最小电压", "0.1 V", "float", None, None, None, None, 2))
_reg(ParamSpec("voltage_max", "readonly", "最大电压", "0.1 V", "float", None, None, None, None, 2))
_reg(ParamSpec("temperature_max", "readonly", "最高温度", "°C", "float", None, None, None, None, 1))
_reg(ParamSpec("firmware_version", "readonly", "固件协议版本", "", "uint", 2, None, None, None, 0))


def param_group_keys(rw: str) -> List[str]:
    return [k for k in _PARAM_ORDER if PARAM_SPECS[k].rw == rw]


# ---------------------------------------------------------------------------
# 参数快照 + 固件校验镜像
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ParamsSnapshot:
    rev: Optional[int] = None      # None = 尚未收到设备参数
    values: Dict[str, Any] = field(default_factory=dict)
    raw: Dict[str, str] = field(default_factory=dict)

    def get(self, key: str, default: Any = None) -> Any:
        return self.values.get(key, default)

    @staticmethod
    def parse_value(key: str, s: str) -> Any:
        spec = PARAM_SPECS.get(key)
        kind = spec.kind if spec else "float"
        if kind == "flag":
            return s.strip() in ("1", "true", "True")
        if kind == "uint":
            v = protocol.parse_u32(s)
            return v if v is not None else s
        if kind == "int":
            v = protocol.parse_i32(s)
            return v if v is not None else s
        if kind in ("signs", "lengths"):
            out: List[Any] = []
            for part in s.replace(",", "/").split("/"):
                part = part.strip()
                if part == "?":
                    out.append("?")
                    continue
                v = protocol.parse_i32(part) if kind == "signs" else protocol.parse_f32(part)
                out.append(v if v is not None else part)
            return out
        if kind in ("choices",):
            v = protocol.parse_u32(s)
            return v if v is not None else s
        v = protocol.parse_f32(s)
        return v if v is not None else s

    @classmethod
    def from_lines(cls, lines: Iterable[ParamLine]) -> "ParamsSnapshot":
        snap = cls()
        for ln in lines:
            values = {k: cls.parse_value(k, v) for k, v in ln.values.items()}
            snap = cls(rev=ln.rev, values={**snap.values, **values},
                       raw={**snap.raw, **ln.values})
        return snap

    def limits(self) -> WorkspaceLimits:
        r = self.get("run_radius_mm")
        yl = self.get("run_yaw_limit_deg")
        defaults = WorkspaceLimits()
        return WorkspaceLimits(
            run_radius_mm=float(r) if isinstance(r, (int, float)) else defaults.run_radius_mm,
            run_yaw_limit_deg=float(yl) if isinstance(yl, (int, float)) else defaults.run_yaw_limit_deg,
        )


def validate_param_relations(values: Dict[str, Any]) -> List[str]:
    """GUI 本地预检（镜像固件 validateParams 的可行子集）；返回错误描述列表。

    固件仍是最终权威；这里只用于提前提示用户。缺省参数不校验。
    """
    errs: List[str] = []

    def g(key, default=None):
        v = values.get(key)
        return v if isinstance(v, (int, float)) and not isinstance(v, bool) else default

    ll, lt, lh = g("load_low"), g("load_target"), g("load_high")
    rl, rh = g("recover_low"), g("recover_high")
    hl, il = g("hard_load"), g("instant_load")
    if None not in (ll, lt, lh) and not (0 <= ll < lt < lh):
        errs.append(f"负载阈值需满足 0 ≤ load_low < load_target < load_high（当前 {ll}/{lt}/{lh}）")
    if None not in (rl, lt, rh) and not (rl <= lt <= rh):
        errs.append(f"恢复带需满足 recover_low ≤ load_target ≤ recover_high（当前 {rl}/{lt}/{rh}）")
    if None not in (ll, rl) and not (ll < rl):
        errs.append(f"需满足 load_low < recover_low（当前 {ll}/{rl}）")
    if None not in (rh, lh) and not (rh < lh):
        errs.append(f"需满足 recover_high < load_high（当前 {rh}/{lh}）")
    if None not in (lh, hl, il) and not (lh < hl <= il <= 1023):
        errs.append(f"需满足 load_high < hard_load ≤ instant_load ≤ 1023（当前 {lh}/{hl}/{il}）")
    tl, th = g("tension_low"), g("tension_high")
    trl, trh = g("tension_recover_low"), g("tension_recover_high")
    if None not in (tl, trl, lt, trh, th, lh) and not (0 <= tl < trl <= lt <= trh < th <= lh):
        errs.append("运行张紧需满足 0 ≤ 收紧阈值 < 运行恢复下限 ≤ 目标负载 ≤ 运行恢复上限 < 放松阈值 ≤ 高载暂停阈值")
    for key in ("load_low", "load_target", "load_high", "recover_low", "recover_high",
                "hard_load", "instant_load", "filter_tau_ms", "confirm_ms", "settle_ms",
                "comp_rate_counts", "comp_max_counts", "hard_confirm_ms", "feedback_age_ms",
                "heartbeat_ms", "target_ttl_ms", "calibration_timeout_ms", "recovery_timeout_ms",
                "home_vmax_count"):
        v = g(key)
        if v is not None and (v < 0 or v > 1023 if "load" in key or "instant" in key else v < 0):
            errs.append(f"{key} 超出允许范围（当前 {v}）")
    amin, amax = g("alpha_min"), g("alpha_max")
    if amin is not None and amin >= 0:
        errs.append("alpha_min 必须 < 0")
    if amax is not None and amax < 1:
        errs.append("alpha_max 必须 ≥ 1")
    csf = g("comp_step_frac")
    if csf is not None and not (0 < csf <= 1):
        errs.append("comp_step_frac 必须在 (0, 1]")
    cmc = g("comp_max_counts")
    if cmc is not None and not (0 <= cmc <= 30719):
        errs.append("comp_max_counts 必须在 [0, 30719]")
    chz = values.get("control_hz")
    if isinstance(chz, (int, float)) and chz not in (50, 100, 200):
        errs.append("control_hz 只允许 50/100/200")
    thz = values.get("telemetry_hz")
    if isinstance(thz, (int, float)) and thz not in (10, 20):
        errs.append("telemetry_hz 只允许 10/20")
    for hz_key, ch in (("estimator_hz", chz), ("learn_hz", chz)):
        v = values.get(hz_key)
        if isinstance(v, (int, float)) and isinstance(ch, (int, float)) and v > ch:
            errs.append(f"{hz_key} 不能超过 control_hz（当前 {v} > {ch}）")
    ttl = g("target_ttl_ms")
    if ttl is not None and not (50 <= ttl <= 2000):
        errs.append("target_ttl_ms 必须在 [50, 2000]")
    rr = g("run_radius_mm")
    if rr is not None and not (0 < rr <= 52):
        errs.append("run_radius_mm 必须 ≤ 几何极限（约 52 mm）")
    ryl = g("run_yaw_limit_deg")
    if ryl is not None and not (0 <= ryl <= 270):
        errs.append("run_yaw_limit_deg 必须在 [0, 270]")
    for key, upper in (("calibration_xy_mm", 20), ("calibration_yaw_deg", 45)):
        v = g(key)
        if v is not None and not (0 < v <= upper):
            errs.append(f"{key} 必须在 (0, {upper}]")
    cal_settle = g("calibration_settle_ms")
    if cal_settle is not None and not (50 <= cal_settle <= 2000):
        errs.append("calibration_settle_ms 必须在 [50, 2000]")
    cal_timeout = g("calibration_timeout_ms")
    if None not in (cal_settle, cal_timeout) and cal_timeout < 2 * (cal_settle + 500):
        errs.append("标定超时须至少为 2 × (标定停稳等待 + 500 ms)")
    for key, lower, upper in (("calibration_wait_ms", 250, 10000),
                              ("calibration_speed_limit", 0, 1000),
                              ("calibration_pos_counts", 1, 100)):
        v = g(key)
        if v is not None and not (lower <= v <= upper):
            errs.append(f"{key} 必须在 [{lower}, {upper}]")
    cal_wait = g("calibration_wait_ms")
    for key in ("settle_ms", "calibration_settle_ms"):
        dwell = g(key)
        if None not in (cal_wait, dwell) and cal_wait < dwell:
            errs.append(f"标定停稳超时不能小于 {key}")
    return errs


# ---------------------------------------------------------------------------
# 设备信息
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class DeviceInfo:
    proto: int = 0
    boot: int = 0
    session: int = 0
    state: State = State.IDLE
    caps: frozenset = frozenset()
    extra: Dict[str, str] = field(default_factory=dict)

    def has(self, cap: str) -> bool:
        return cap in self.caps


# ---------------------------------------------------------------------------
# 标定结果
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class CalAxis:
    axis: int
    c0_mm: float
    g_cal: int
    p_cal: int
    load: float
    t_us: int


@dataclass(frozen=True)
class Calibration:
    rev: int = 0
    axes: Tuple[CalAxis, ...] = ()

    @classmethod
    def from_lines(cls, lines: Iterable[CalLine]) -> "Calibration":
        axes = tuple(CalAxis(axis=ln.axis, c0_mm=ln.c0_mm, g_cal=ln.g_cal, p_cal=ln.p_cal,
                             load=ln.load, t_us=ln.t_us)
                     for ln in lines)
        rev = max((ln.rev for ln in lines), default=0)
        return cls(rev=rev, axes=axes)

    def get(self, axis: int) -> Optional[CalAxis]:
        for a in self.axes:
            if a.axis == axis:
                return a
        return None


# ---------------------------------------------------------------------------
# CABLE 样本（单路视图）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class CableSample:
    sample_id: int
    p: Tuple[int, int, int, int] = (0, 0, 0, 0)
    goal: Tuple[int, int, int, int] = (0, 0, 0, 0)
    speed: Tuple[int, int, int, int] = (0, 0, 0, 0)
    signed_load: Tuple[int, int, int, int] = (0, 0, 0, 0)
    load: Tuple[int, int, int, int] = (0, 0, 0, 0)
    load_filtered: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    alpha: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    comp_mm: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    learn_state: Tuple[str, str, str, str] = ("", "", "", "")
    learn_allowed: Tuple[bool, bool, bool, bool] = (False, False, False, False)
    freeze_reason: Tuple[str, str, str, str] = ("", "", "", "")
    fresh_mask: int = 0
    age_ms: Tuple[str, str, str, str] = ("?", "?", "?", "?")
    voltage: Tuple[int, int, int, int] = (0, 0, 0, 0)  # 0.1 V, as on the wire
    temp: Tuple[int, int, int, int] = (0, 0, 0, 0)
    status: Tuple[int, int, int, int] = (0, 0, 0, 0)
    moving: Tuple[int, int, int, int] = (0, 0, 0, 0)
    read_us: int = 0
    calc_us: int = 0
    write_us: int = 0
    cycle_us: int = 0
    max_cycle_us: int = 0
    lateness_us: int = 0
    deadline_miss: int = 0
    estimator_us: int = 0
    max_estimator_us: int = 0
    telemetry_drop: int = 0
    event_drop: int = 0
    superseded: int = 0

    def fresh(self, ch: int) -> bool:
        return bool(self.fresh_mask & (1 << ch))

    def age_of(self, ch: int) -> Optional[int]:
        s = self.age_ms[ch] if 0 <= ch < 4 else "?"
        return protocol.parse_u32(s) if s != "?" else None


def _ints4(fields: Dict[str, str], key: str, default=(0, 0, 0, 0)) -> Tuple[int, ...]:
    s = fields.get(key, "")
    parts = [protocol.parse_i32(p) for p in s.replace(",", "/").split("/")] if s else []
    if len(parts) != 4 or any(v is None for v in parts):
        return default
    return tuple(parts)  # type: ignore


def _floats4(fields: Dict[str, str], key: str, default=(0.0, 0.0, 0.0, 0.0)) -> Tuple[float, ...]:
    s = fields.get(key, "")
    parts = [protocol.parse_f32(p) for p in s.replace(",", "/").split("/")] if s else []
    if len(parts) != 4 or any(v is None for v in parts):
        return default
    return tuple(parts)  # type: ignore


def _strs4(fields: Dict[str, str], key: str, default=("", "", "", "")) -> Tuple[str, ...]:
    s = fields.get(key, "")
    parts = [p.strip() for p in s.split("/")]
    if len(parts) != 4:
        return default
    return tuple(parts)


def _u(fields: Dict[str, str], key: str, default: int) -> int:
    v = protocol.parse_u32(fields.get(key, ""))
    return default if v is None else v


def _f(fields: Dict[str, str], key: str, default: float) -> float:
    v = protocol.parse_f32(fields.get(key, ""))
    return default if v is None else v


def cable_from_line(ln: CableLine) -> CableSample:
    f = ln.fields
    return CableSample(
        sample_id=ln.sample_id,
        p=_ints4(f, "p"),
        goal=_ints4(f, "goal"),
        speed=_ints4(f, "speed"),
        signed_load=_ints4(f, "signed_load"),
        load=_ints4(f, "load"),
        load_filtered=_floats4(f, "load_filtered"),
        alpha=_floats4(f, "alpha"),
        comp_mm=_floats4(f, "comp_mm"),
        learn_state=_strs4(f, "learn_state"),
        learn_allowed=tuple(p.strip() in ("1", "true") for p in f.get("learn_allowed", "").split("/"))
        if len(f.get("learn_allowed", "").split("/")) == 4 else (False, False, False, False),
        freeze_reason=_strs4(f, "freeze_reason"),
        fresh_mask=_u(f, "fresh_mask", 0),
        age_ms=_strs4(f, "age_ms", ("?", "?", "?", "?")),
        voltage=_ints4(f, "voltage"),
        temp=_ints4(f, "temp"),
        status=_ints4(f, "status"),
        moving=_ints4(f, "moving"),
        read_us=_u(f, "read_us", 0),
        calc_us=_u(f, "calc_us", 0),
        write_us=_u(f, "write_us", 0),
        cycle_us=_u(f, "cycle_us", 0),
        max_cycle_us=_u(f, "max_cycle_us", 0),
        lateness_us=_u(f, "lateness_us", 0),
        deadline_miss=_u(f, "deadline_miss", 0),
        estimator_us=_u(f, "estimator_us", 0),
        max_estimator_us=_u(f, "max_estimator_us", 0),
        telemetry_drop=_u(f, "telemetry_drop", 0),
        event_drop=_u(f, "event_drop", 0),
        superseded=_u(f, "superseded", 0),
    )


# ---------------------------------------------------------------------------
# 合并快照（STATE + CABLE 同 sample_id 关联，不拼不同时间帧）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Snapshot:
    sample_id: int
    host_time_ms: float
    boot: int = 0
    session: int = 0
    t_us: int = 0
    state: State = State.IDLE
    zero_valid: bool = False
    cal_valid: bool = False
    pose_valid: bool = False
    rx_seq: int = 0
    applied_seq: int = 0
    q_target: Pose = INVALID_POSE
    q_ref: Pose = INVALID_POSE
    q_est: Pose = INVALID_POSE
    heartbeat_age_ms: int = 0
    target_age_ms: Optional[int] = None   # None 表示 "?"
    paused: bool = False
    param_rev: int = 0
    fault: str = "NONE"
    fault_latched: bool = False
    reset_allowed: bool = False
    load_pause: bool = False
    pause_reason: str = "NONE"
    step_running: bool = False
    step_position: int = 0
    cable: Optional[CableSample] = None

    def is_stale(self, now_ms: float, limit_ms: float = 500.0) -> bool:
        return now_ms - self.host_time_ms > limit_ms


def state_from_line(ln: StateLine, host_time_ms: float) -> Snapshot:
    f = ln.fields
    q_t = parse_pose_field(f.get("q_target", "?"))
    q_r = parse_pose_field(f.get("q_ref", "?"))
    q_e = parse_pose_field(f.get("q_est", "?"))
    ta = f.get("target_age_ms", "?")
    target_age = None if ta.strip() == "?" else protocol.parse_u32(ta)
    return Snapshot(
        sample_id=ln.sample_id,
        host_time_ms=host_time_ms,
        boot=_u(f, "boot", 0),
        session=_u(f, "session", 0),
        t_us=protocol.parse_u64(f.get("t_us", "0")) or 0,
        state=parse_state(f.get("state", "")) or State.IDLE,
        zero_valid=f.get("zero_valid", "0").strip() in ("1", "true"),
        cal_valid=f.get("cal_valid", "0").strip() in ("1", "true"),
        pose_valid=f.get("pose_valid", "0").strip() in ("1", "true"),
        rx_seq=_u(f, "rx_seq", 0),
        applied_seq=_u(f, "applied_seq", 0),
        q_target=q_t, q_ref=q_r, q_est=q_e,
        heartbeat_age_ms=_u(f, "heartbeat_age_ms", 0),
        target_age_ms=target_age,
        paused=f.get("paused", "0").strip() in ("1", "true"),
        param_rev=_u(f, "param_rev", 0),
        fault=f.get("fault", "NONE"),
        fault_latched=f.get("fault_latched", "0").strip() in ("1", "true"),
        reset_allowed=f.get("reset_allowed", "0").strip() in ("1", "true"),
        load_pause=f.get("load_pause", "0").strip() in ("1", "true"),
        pause_reason=f.get("pause_reason", "NONE"),
        step_running=f.get("step_running", "0").strip() in ("1", "true"),
        step_position=protocol.parse_i32(f.get("step_position", "0")) or 0,
    )


class SnapStitcher:
    """STATE 与 CABLE 按 sample_id 配对；CABLE 过期（落后超过 MAX_LAG 个样本）丢弃。"""

    MAX_LAG = 3

    def __init__(self, now_ms: float):
        self._last_state: Optional[Snapshot] = None
        self._last_cable: Optional[CableSample] = None
        self._now = now_ms

    @property
    def now_ms(self) -> float:
        return self._now

    def set_now(self, now_ms: float) -> None:
        self._now = now_ms

    def feed_state(self, ln: StateLine) -> Optional[Snapshot]:
        snap = state_from_line(ln, self._now)
        cable = None
        if (self._last_cable is not None
                and self._last_cable.sample_id == snap.sample_id):
            cable = self._last_cable
        elif (self._last_cable is not None
                and snap.sample_id - self._last_cable.sample_id > self.MAX_LAG):
            self._last_cable = None
        self._last_state = replace(snap, cable=cable)
        return self._last_state

    def feed_cable(self, ln: CableLine) -> Optional[Snapshot]:
        self._last_cable = cable_from_line(ln)
        if self._last_state is None:
            return None
        if self._last_state.sample_id == self._last_cable.sample_id:
            merged = replace(self._last_state, cable=self._last_cable)
            self._last_state = merged
            return merged
        return None

    def pending(self) -> Optional[Snapshot]:
        return self._last_state


# ---------------------------------------------------------------------------
# 故障记录
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FaultRecord:
    fault: str
    host_time_ms: float
    needs_rezero: bool
    snapshot: Optional[Snapshot] = None

    @property
    def label(self) -> str:
        return FAULT_LABELS.get(self.fault, self.fault)


# ---------------------------------------------------------------------------
# AppState：GUI 线程视图模型（仅 GUI 线程读写）
# ---------------------------------------------------------------------------
@dataclass
class AppState:
    phase: Optional[str] = None
    # 连接
    connected: bool = False
    connecting: bool = False
    mock: bool = False
    view_only: bool = False        # 回放/协议不匹配
    port_name: str = ""
    last_disconnect_reason: str = ""
    connection_issue: str = ""
    recording_directory: str = ""  # 保留最近的记录目录，停止后仍可查看

    def connection_label(self) -> str:
        if not self.connected:
            return "连接中…" if self.connecting else "未连接"
        if not self.proto_ok:
            return "协议不匹配"
        if self.snapshot is None:
            return "串口已打开，等待设备状态"
        return STATE_LABELS.get(self.snapshot.state, self.snapshot.state.value)

    # 设备
    info: Optional[DeviceInfo] = None
    params: ParamsSnapshot = field(default_factory=ParamsSnapshot)
    calibration: Calibration = field(default_factory=Calibration)
    snapshot: Optional[Snapshot] = None
    fault_records: List[FaultRecord] = field(default_factory=list)
    debug_mode: bool = False
    stale: bool = False
    busy: bool = False             # 普通命令队列满
    proto_ok: bool = True

    # 统计
    rx_bytes: int = 0
    tx_bytes: int = 0
    rx_rate: float = 0.0
    tx_rate: float = 0.0
    dropped_lines: int = 0
    stats: Dict[str, Any] = field(default_factory=dict)  # 通信线程上报的实时统计

    # 用户意图镜像
    target_send_enabled: bool = False
    pending_target: Optional[Pose] = None   # 最新目标（仅保留最新）
    target_source: str = "manual"           # manual | sweep | circle
    target_source_active: bool = False
    torque_on: Optional[bool] = None        # None=未知
    ready: bool = False                     # START 完成（READY 或 STATE=RUN）

    # 事件
    events: List[Tuple[float, str, str]] = field(default_factory=list)  # (host_ms, kind, text)

    def add_event(self, kind: str, text: str) -> None:
        self.events.append((time.monotonic(), kind, text))
        if len(self.events) > 2000:
            del self.events[: len(self.events) - 2000]

    def state(self) -> Optional[State]:
        return self.snapshot.state if self.snapshot else None

    def limits(self) -> WorkspaceLimits:
        if self.params is not None:
            return self.params.limits()
        return WorkspaceLimits()  # 尚未收到设备参数：用默认试验工作区画引导线

    def current_fault(self) -> Optional[FaultRecord]:
        return self.fault_records[-1] if self.fault_records else None

    def session(self) -> Optional[int]:
        if self.snapshot is not None and self.snapshot.session:
            return self.snapshot.session
        if self.info is not None and self.info.session:
            return self.info.session
        return None


def now_ms() -> float:
    return time.monotonic() * 1000.0
