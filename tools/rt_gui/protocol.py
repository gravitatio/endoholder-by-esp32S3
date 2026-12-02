"""协议V2纯编解码与分帧（无 Qt / 无串口依赖）。

依据：docs/realtime_protocol_v2.md 第8节（唯一权威）
共享案例：../../test/fixtures/rt_protocol_v2.jsonl

设计约束：
- 编码函数只做校验 + 字节生成，不保存任何状态。
- 解析函数只做结构解析 + 必需字段校验，返回不可变数据类；
  语义解释（状态机、参数含义）属于 models.py / session.py。
- 数值解析必须完整消费且有限：拒绝 NaN/Inf/溢出/尾随垃圾。
- 必需字段缺失 → 整帧无效（parse_line 返回 None）。
- 未知消息种类 → RawLine（保留原文，供日志与向前兼容）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Union

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------
PROTO_VERSION = 2

RX_MAX_BYTES = 512   # 设备接收上限：整行（含终止符）超长 → LINE_TOO_LONG
TX_MAX_BYTES = 1024  # 设备发送上限：GUI 侧同样按此丢弃超长行

MIN_TTL_MS = 50
MAX_TTL_MS = 2000

U32_MAX = 0xFFFFFFFF
I32_MIN = -2147483648
I32_MAX = 2147483647

_IDENT_RE_STR = r"[A-Za-z_][A-Za-z0-9_]*"


# ---------------------------------------------------------------------------
# 基础校验
# ---------------------------------------------------------------------------
def valid_u32(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= U32_MAX


def valid_i32(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool) and I32_MIN <= v <= I32_MAX


def valid_finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def newer_seq(a: int, b: int) -> bool:
    """模 2^32 半区间比较：d = a - b; d != 0 且 d < 0x80000000 则 a 更新。"""
    d = (a - b) & U32_MAX
    return d != 0 and d < 0x80000000


def _fmt_f(v: float) -> str:
    return f"{float(v):.9g}"


def _check_key(k: str) -> None:
    import re
    if not re.fullmatch(_IDENT_RE_STR, k):
        raise ValueError(f"非法参数键: {k!r}")


# ---------------------------------------------------------------------------
# 编码：命令帧（返回 ASCII bytes，含 \n 终止）
# ---------------------------------------------------------------------------
def _cmd(name: str, seq: int, *fields: str) -> bytes:
    if not valid_u32(seq):
        raise ValueError(f"{name} seq 非法: {seq!r}")
    body = ",".join((name, str(seq)) + tuple(fields))
    return (body + "\n").encode("ascii")


def encode_hello(seq: int) -> bytes:
    return _cmd("HELLO", seq)


def encode_zero(seq: int) -> bytes:
    return _cmd("ZERO", seq)


def encode_start(seq: int) -> bytes:
    return _cmd("START", seq)


def encode_stop(seq: int) -> bytes:
    return _cmd("STOP", seq)


def encode_status(seq: int) -> bytes:
    return _cmd("STATUS", seq)


def encode_reset(seq: int) -> bytes:
    return _cmd("RESET", seq)


def encode_debug(seq: int) -> bytes:
    return _cmd("DEBUG", seq)


def encode_torque(seq: int, on: bool) -> bytes:
    if not isinstance(on, (bool, int)) or on not in (0, 1):
        raise ValueError(f"TORQUE 参数非法: {on!r}")
    return _cmd("TORQUE", seq, "1" if on else "0")


def encode_feed(seq: int, steps: int) -> bytes:
    if not valid_i32(steps):
        raise ValueError(f"FEED steps 非法: {steps!r}")
    return _cmd("FEED", seq, str(steps))


def encode_hb(seq: int, session: int) -> bytes:
    if not valid_u32(session):
        raise ValueError(f"HB session 非法: {session!r}")
    return _cmd("HB", seq, str(session))


def encode_param_get(seq: int) -> bytes:
    return _cmd("PARAM_GET", seq)


def encode_cal_get(seq: int) -> bytes:
    return _cmd("CAL_GET", seq)


def encode_param_save(seq: int, revision: int) -> bytes:
    if not valid_u32(revision):
        raise ValueError(f"PARAM_SAVE revision 非法: {revision!r}")
    return _cmd("PARAM_SAVE", seq, str(revision))


def _value_to_str(v) -> str:
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, (list, tuple)):
        return "/".join(_value_to_str(x) for x in v)
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            raise ValueError(f"参数值非有限: {v!r}")
        return _fmt_f(v)
    if isinstance(v, str):
        # 允许直接传入已格式化的值（如 "1/2/3/4"）
        return v
    raise ValueError(f"参数值类型不支持: {type(v).__name__}")


def encode_param_set(seq: int, base_rev: int, assignments: Union[Dict, List[Tuple[str, object]]]) -> bytes:
    if not valid_u32(base_rev):
        raise ValueError(f"PARAM_SET base_rev 非法: {base_rev!r}")
    items = list(assignments.items()) if isinstance(assignments, dict) else list(assignments)
    if not items:
        raise ValueError("PARAM_SET 空参数集")
    parts = ["PARAM_SET", str(seq), str(base_rev)]
    for k, v in items:
        _check_key(str(k))
        parts.append(f"{k}={_value_to_str(v)}")
    return (",".join(parts) + "\n").encode("ascii")


def encode_target(seq: int, session: int, x: float, y: float, yaw: float, ttl_ms: int = 250) -> bytes:
    """G1 编码基准：encode_target(9, 7, 1, 2, 3) == b"TARGET,9,7,1.000,2.000,3.000,250\\n"."""
    if not valid_u32(seq):
        raise ValueError(f"TARGET seq 非法: {seq!r}")
    if not valid_u32(session):
        raise ValueError(f"TARGET session 非法: {session!r}")
    for name, v in (("x", x), ("y", y), ("yaw", yaw)):
        if not valid_finite(v):
            raise ValueError(f"TARGET {name} 非有限: {v!r}")
    if isinstance(ttl_ms, bool) or not isinstance(ttl_ms, int) or not (MIN_TTL_MS <= ttl_ms <= MAX_TTL_MS):
        raise ValueError(f"TARGET ttl_ms 非法: {ttl_ms!r}")
    body = f"TARGET,{seq},{session},{float(x):.3f},{float(y):.3f},{float(yaw):.3f},{ttl_ms}"
    return (body + "\n").encode("ascii")


# ---------------------------------------------------------------------------
# 解析：消息数据类
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Ack:
    kind: str = "ACK"
    seq: int = 0
    cmd: str = ""
    action: str = ""
    extra: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class Err:
    kind: str = "ERR"
    seq: int = 0
    cmd: str = ""
    code: str = ""
    extra: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class Evt:
    kind: str = "EVT"
    seq: int = 0
    name: str = ""
    fields: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class Info:
    kind: str = "INFO"
    seq: int = 0
    proto: int = 0
    boot: int = 0
    session: int = 0
    state: str = ""
    caps: frozenset = frozenset()
    extra: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class ParamLine:
    kind: str = "PARAM"
    seq: int = 0
    rev: int = 0
    values: Dict[str, str] = field(default_factory=dict)  # 原始字符串值，模型层再定型


@dataclass(frozen=True)
class CalLine:
    kind: str = "CAL"
    seq: int = 0
    rev: int = 0
    axis: int = 0
    c0_mm: float = 0.0
    g_cal: int = 0
    p_cal: int = 0
    load: float = 0.0
    t_us: int = 0
    extra: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class EndLine:
    kind: str = "END"
    seq: int = 0


@dataclass(frozen=True)
class StateLine:
    kind: str = "STATE"
    sample_id: int = 0
    fields: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class CableLine:
    kind: str = "CABLE"
    sample_id: int = 0
    fields: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class RawLine:
    """未知消息种类（向前兼容）：保留原文。"""
    kind: str = "RAW"
    text: str = ""


# ---------------------------------------------------------------------------
# 解析工具
# ---------------------------------------------------------------------------
def _split_assignments(tokens: List[str]) -> Dict[str, str]:
    """key=value 序列，值可含逗号（数组延续）：
    无 '=' 的 token 追加到前一个值。首 token 必须含 '='。"""
    out: Dict[str, str] = {}
    last_key: Optional[str] = None
    for tok in tokens:
        if "=" in tok:
            k, _, v = tok.partition("=")
            out[k] = v
            last_key = k
        elif last_key is not None:
            out[last_key] += "," + tok
        else:
            return {}  # 前导 token 无 '=' → 结构非法，交由调用方按缺失处理
    return out


def parse_u64(s: str) -> Optional[int]:
    s = s.strip()
    if not s or not s.isascii() or not s.isdigit() or len(s) > 20:
        return None
    value = int(s)
    return value if value <= 0xFFFFFFFFFFFFFFFF else None


def parse_u32(s: str) -> Optional[int]:
    s = s.strip()
    if not s or not s.isdigit():
        return None
    v = int(s)
    return v if v <= U32_MAX else None


def parse_i32(s: str) -> Optional[int]:
    s = s.strip()
    try:
        v = int(s, 10)
    except ValueError:
        return None
    return v if I32_MIN <= v <= I32_MAX else None


def parse_f32(s: str) -> Optional[float]:
    """有限浮点；拒绝 nan/inf/空；拒绝 float32 溢出（与固件 strtof+ERANGE 一致，如 1e99）。"""
    s = s.strip()
    if not s:
        return None
    try:
        v = float(s)
    except ValueError:
        return None
    return v if (math.isfinite(v) and abs(v) <= 3.4028235e38) else None


def _need(tokens: List[str], n: int) -> bool:
    return len(tokens) >= n


# ---------------------------------------------------------------------------
# parse_line：一行 → 消息对象；结构非法 → None
# ---------------------------------------------------------------------------
def parse_line(line: str) -> Optional[Union[Ack, Err, Evt, Info, ParamLine, CalLine,
                                           EndLine, StateLine, CableLine, RawLine]]:
    line = line.rstrip("\r\n")
    if not line:
        return None
    tokens = line.split(",")
    kind = tokens[0]
    tk = tokens[1:]

    if kind == "ACK":
        if not _need(tk, 3):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        return Ack(seq=seq, cmd=tk[1], action=tk[2], extra=_split_assignments(tk[3:]))

    if kind == "ERR":
        if not _need(tk, 3):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        return Err(seq=seq, cmd=tk[1], code=tk[2], extra=_split_assignments(tk[3:]))

    if kind == "EVT":
        if not _need(tk, 2):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        fields = _split_assignments(tk[2:])
        if len(tk) >= 3 and fields == {}:
            return None  # name 之后有垃圾字段
        return Evt(seq=seq, name=tk[1], fields=fields)

    if kind == "INFO":
        if not _need(tk, 6):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        fields = _split_assignments(tk[1:])
        proto = parse_u32(fields.get("proto", ""))
        boot = parse_u32(fields.get("boot", ""))
        session = parse_u32(fields.get("session", ""))
        state = fields.get("state", "")
        cap = fields.get("cap", "")
        if proto is None or boot is None or session is None or not state:
            return None
        caps = frozenset(c for c in cap.split("|") if c)
        extra = {k: v for k, v in fields.items()
                 if k not in ("proto", "boot", "session", "state", "cap")}
        return Info(seq=seq, proto=proto, boot=boot, session=session,
                    state=state, caps=caps, extra=extra)

    if kind == "PARAM":
        if not _need(tk, 2):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        rev = parse_u32(tk[1][4:] if tk[1].startswith("rev=") else tk[1])
        if rev is None:
            return None
        values = _split_assignments(tk[2:])
        if not values:
            return None
        return ParamLine(seq=seq, rev=rev, values=values)

    if kind == "CAL":
        if not _need(tk, 7):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        fields = _split_assignments(tk[1:])
        rev = parse_u32(fields.get("rev", ""))
        axis = parse_u32(fields.get("axis", ""))
        c0 = parse_f32(fields.get("c0_mm", ""))
        g = parse_i32(fields.get("g_cal", ""))
        p = parse_i32(fields.get("p_cal", ""))
        load = parse_f32(fields.get("load", ""))
        t = parse_u64(fields.get("t_us", ""))
        if None in (rev, axis, c0, g, p, load, t):
            return None
        extra = {k: v for k, v in fields.items()
                 if k not in ("rev", "axis", "c0_mm", "g_cal", "p_cal", "load", "t_us")}
        return CalLine(seq=seq, rev=rev, axis=axis, c0_mm=c0, g_cal=g, p_cal=p,
                       load=load, t_us=t, extra=extra)

    if kind == "END":
        if not _need(tk, 1):
            return None
        seq = parse_u32(tk[0])
        if seq is None:
            return None
        return EndLine(seq=seq)

    if kind == "STATE":
        if not _need(tk, 1):
            return None
        sid = parse_u32(tk[0])
        if sid is None:
            return None
        return StateLine(sample_id=sid, fields=_split_assignments(tk[1:]))

    if kind == "CABLE":
        if not _need(tk, 1):
            return None
        sid = parse_u32(tk[0])
        if sid is None:
            return None
        return CableLine(sample_id=sid, fields=_split_assignments(tk[1:]))

    # 未知种类：保留原文（向前兼容；GUI 不因此丢弃日志）
    return RawLine(text=line)


# ---------------------------------------------------------------------------
# 分帧：字节流 → 完整行
# ---------------------------------------------------------------------------
class LineSplitter:
    """按 \\n 分帧，容忍 \\r\\n；超长行（> max_line）丢弃并回调 on_overflow。"""

    def __init__(self, max_line: int = TX_MAX_BYTES, on_overflow=None):
        self.max_line = max_line
        self.on_overflow = on_overflow
        self._buf = bytearray()
        self.overflow = False

    def push(self, data: bytes) -> List[str]:
        """返回本次可产出的完整行（不含行终止符）。"""
        lines: List[str] = []
        if data:
            self._buf.extend(data)
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                if len(self._buf) > self.max_line and not self.overflow:
                    # 尚未见到终止符的超长行：丢弃当前缓冲，等待下一个 \n
                    n = len(self._buf)
                    self.overflow = True
                    self._buf.clear()
                    if self.on_overflow:
                        self.on_overflow(n)
                break
            raw = bytes(self._buf[:idx])
            del self._buf[: idx + 1]
            self.overflow = False
            if raw.endswith(b"\r"):
                raw = raw[:-1]
            if len(raw) > self.max_line:
                if self.on_overflow:
                    self.on_overflow(len(raw))
                continue
            try:
                lines.append(raw.decode("ascii"))
            except UnicodeDecodeError:
                # 非 ASCII 帧：协议只允许 ASCII，丢弃整行
                continue
        return lines
