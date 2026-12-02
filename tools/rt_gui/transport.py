"""串口传输层：唯一串口拥有者、分帧、有界队列与优先级、目标覆盖、通信线程。

依赖方向：transport 不导入任何页面；session 通过 OutboxLike 鸭子类型使用 Outbox。
跨线程：页面只 post_intent（线程安全队列）；事件经 Qt 信号（队列连接）回 GUI 线程。
"""

from __future__ import annotations

import time
import re
from collections import deque
from typing import Callable, Deque, Dict, List, Optional, Tuple

from PySide6.QtCore import QThread, Signal

from . import protocol
from .protocol import LineSplitter, TX_MAX_BYTES
from .session import OutboxLike, Session

BAUD = 115200          # 与固件 USB_BAUD 一致
READ_TIMEOUT_S = 0.02  # 有界读超时 ≤ 20ms
WRITE_TIMEOUT_S = 0.1  # 有界写超时
STATS_INTERVAL_MS = 500


# ---------------------------------------------------------------------------
# 错误
# ---------------------------------------------------------------------------
class PortError(Exception):
    pass


class PortBusyError(PortError):
    """端口被占用。"""


class PortGoneError(PortError):
    """运行中端口消失/断开。"""


# ---------------------------------------------------------------------------
# 端口抽象
# ---------------------------------------------------------------------------
class PortLike:
    name: str = ""

    def open(self) -> None: ...
    def close(self) -> None: ...
    def read(self, n: int = 4096) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    @property
    def is_open(self) -> bool: ...


class SerialPort(PortLike):
    """pyserial 实现。打开失败区分“占用”与其它错误。"""

    def __init__(self, name: str, baud: int = BAUD):
        self.name = name
        self.baud = baud
        self._s = None

    def open(self) -> None:
        import serial
        try:
            self._s = serial.Serial(self.name, self.baud, timeout=READ_TIMEOUT_S,
                                    write_timeout=WRITE_TIMEOUT_S)
        except serial.SerialException as e:
            msg = str(e)
            if any(k in msg for k in ("Access is denied", "PermissionError",
                                      "busy", "denied", "占用")):
                raise PortBusyError(f"串口 {self.name} 被占用或不可访问: {msg}") from e
            raise PortError(f"打开串口 {self.name} 失败: {msg}") from e
        except OSError as e:
            raise PortError(f"打开串口 {self.name} 失败: {e}") from e

    def close(self) -> None:
        if self._s is not None:
            try:
                self._s.close()
            except Exception:
                pass
            self._s = None

    def read(self, n: int = 4096) -> bytes:
        if self._s is None:
            return b""
        # serial.SerialException 继承自 OSError，由上层统一按链路异常处理
        return self._s.read(n)

    def write(self, data: bytes) -> int:
        if self._s is None:
            raise PortGoneError("端口未打开")
        try:
            return self._s.write(data)
        except serial.SerialTimeoutException as e:
            raise PortGoneError("写入超时（链路异常）") from e
        except serial.SerialException as e:
            raise PortGoneError(f"写入失败: {e}") from e

    @property
    def is_open(self) -> bool:
        return self._s is not None and self._s.is_open


class FakePort(PortLike):
    """测试/模拟用端口：inject_rx 模拟设备输入；write 记录到 tx_log；可注入错误。"""

    def __init__(self, name: str = "FAKE"):
        self.name = name
        self._rx = bytearray()
        self.tx_log: List[bytes] = []
        self.pump: Optional[Callable[[], None]] = None
        self.open_error: Optional[Exception] = None
        self.write_error: Optional[Exception] = None
        self.closed = False
        self._open = False
        self.read_calls = 0
        # 模拟真实串口的读取节拍：read 无数据时阻塞 read_delay 秒。
        # 不设节拍会让 MockLink 的泵以每秒十几万次空转（真实串口 read 有
        # 20ms 超时阻塞），在整套测试的高负载下引发 Qt 跨线程排队投递饿死。
        self.read_delay: float = 0.02

    def open(self) -> None:
        if self.open_error is not None:
            raise self.open_error
        self._open = True

    def close(self) -> None:
        self.closed = True
        self._open = False

    def inject_rx(self, data: bytes) -> None:
        self._rx.extend(data)

    def read(self, n: int = 4096) -> bytes:
        if self.pump is not None:
            self.pump()
        self.read_calls += 1
        if not self._rx and self.read_delay > 0:
            time.sleep(self.read_delay)
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def write(self, data: bytes) -> int:
        if not self._open:
            raise PortGoneError("端口未打开")
        if self.write_error is not None:
            raise self.write_error
        self.tx_log.append(bytes(data))
        return len(data)

    @property
    def is_open(self) -> bool:
        return self._open


# ---------------------------------------------------------------------------
# 出站队列：优先级与有界性
# ---------------------------------------------------------------------------
class Outbox(OutboxLike):
    """写优先级：STOP > 普通命令(FIFO) > HB > TARGET(单槽覆盖)。

    - 普通命令队列上限 16，满则拒绝（GUI 显示 BUSY）
    - TARGET 单槽，新目标覆盖旧目标（仅保留最新）
    - HB 单槽，新覆盖旧
    - STOP 独立槽，push 时同时丢弃本地待发 TARGET
    - DEBUG 透传独立小队列（8），不进入普通队列
    """

    NORMAL_MAX = 16
    DEBUG_MAX = 8

    def __init__(self):
        self._normal: Deque[bytes] = deque(maxlen=self.NORMAL_MAX)
        self._target: Optional[bytes] = None
        self._hb: Optional[bytes] = None
        self._stop: Optional[bytes] = None
        self._debug: Deque[bytes] = deque(maxlen=self.DEBUG_MAX)
        self.dropped_normal = 0
        self.dropped_debug = 0
        self.target_overwrites = 0

    def push_normal(self, data: bytes) -> bool:
        if len(self._normal) >= self.NORMAL_MAX:
            self.dropped_normal += 1
            return False
        self._normal.append(data)
        return True

    def set_target(self, data: bytes) -> None:
        if self._target is not None:
            self.target_overwrites += 1
        self._target = data

    def clear_target(self) -> None:
        self._target = None

    def set_hb(self, data: bytes) -> None:
        self._hb = data

    def clear_hb(self) -> None:
        self._hb = None

    def push_stop(self, data: bytes) -> None:
        self._stop = data
        self._target = None  # STOP 丢弃本地待发 TARGET

    def push_debug(self, data: bytes) -> bool:
        if len(self._debug) >= self.DEBUG_MAX:
            self.dropped_debug += 1
            return False
        self._debug.append(data)
        return True

    def next_out(self) -> Optional[bytes]:
        if self._stop is not None:
            out, self._stop = self._stop, None
            return out
        if self._normal:
            return self._normal.popleft()
        if self._hb is not None:
            out, self._hb = self._hb, None
            return out
        if self._target is not None:
            out, self._target = self._target, None
            return out
        return None

    def take_debug(self) -> Optional[bytes]:
        if self._debug:
            return self._debug.popleft()
        return None

    def pending_count(self) -> int:
        return len(self._normal) + (1 if self._hb is not None else 0) \
            + (1 if self._target is not None else 0) + (1 if self._stop is not None else 0)


# ---------------------------------------------------------------------------
# 通信线程
# ---------------------------------------------------------------------------
class CommsThread(QThread):
    sig_connected = Signal(str)
    sig_disconnected = Signal(str)          # 原因文本（"" = 用户主动断开）
    sig_event = Signal(str, object)         # (kind, payload) → GUI 线程队列连接
    sig_rx_line = Signal(str)               # 原始收帧（诊断）
    sig_tx_line = Signal(str)               # 原始发帧（诊断）
    sig_stats = Signal(dict)

    def __init__(self, port_factory: Callable[[str], PortLike] = SerialPort, parent=None):
        super().__init__(parent)
        self._port_factory = port_factory
        self._port_name: Optional[str] = None
        self._stop_event = False
        self._intents: Deque[Tuple] = deque()
        self._intent_lock = __import__("threading").Lock()
        self.target_hz = 20
        self.hb_hz = 10
        self._debug_rx_tail = b""

    # ---- 线程安全意图入口（GUI 线程调用）----
    def connect_port(self, name: str) -> None:
        with self._intent_lock:
            self._port_name = name
            self._stop_event = False
        self.start()

    def post_intent(self, intent: Tuple) -> None:
        with self._intent_lock:
            self._intents.append(intent)

    def request(self, kind: str, **kw) -> None:
        self.post_intent(("request", kind, kw))

    def set_target(self, x: float, y: float, yaw: float) -> None:
        self.post_intent(("set_target", x, y, yaw))

    def set_target_enabled(self, on: bool) -> None:
        self.post_intent(("set_target_enabled", on))

    def set_target_hz(self, hz: int) -> None:
        self.post_intent(("set_target_hz", hz))

    def set_hb_hz(self, hz: int) -> None:
        self.post_intent(("set_hb_hz", hz))

    def set_target_source(self, name: str) -> None:
        self.post_intent(("set_target_source", name))

    def stop_target_source(self) -> None:
        self.post_intent(("stop_target_source",))

    def debug_raw(self, data) -> None:
        self.post_intent(("debug_raw", data))

    def disconnect(self, reason: str = "") -> None:
        self.post_intent(("disconnect", reason))

    def _drain_intents(self, session: Session) -> None:
        with self._intent_lock:
            intents = list(self._intents)
            self._intents.clear()
        for it in intents:
            kind = it[0]
            if kind == "disconnect":
                self._stop_event = True
                return
            if kind == "request":
                session.request(it[1], **it[2])
            elif kind == "set_target":
                session.set_target(it[1], it[2], it[3])
            elif kind == "set_target_enabled":
                session.set_target_enabled(it[1])
            elif kind == "set_target_hz":
                session.set_target_hz(it[1])
            elif kind == "set_hb_hz":
                session.set_hb_hz(it[1])
            elif kind == "set_target_source":
                session.set_target_source(it[1])
            elif kind == "stop_target_source":
                session.stop_target_source()
            elif kind == "debug_raw":
                session.request("DEBUG_RAW", data=it[1])

    def _receive_data(self, session: Session, splitter: LineSplitter, data: bytes) -> None:
        """DEBUG responses are binary; only the exit marker re-enters line mode."""
        while data:
            if session.debug_mode:
                self.sig_rx_line.emit("HEX " + data.hex(" ").upper())
                pending = self._debug_rx_tail + data
                match = re.search(rb"EVT,[0-9]+,DEBUG_EXITED\r?\n", pending)
                if match is None:
                    self._debug_rx_tail = pending[-128:]
                    return
                session.on_line(match.group().decode("ascii").strip())
                data = pending[match.end():]
                self._debug_rx_tail = b""
                continue
            head, newline, data = data.partition(b"\n")
            for line in splitter.push(head + newline):
                self.sig_rx_line.emit(line)
                session.on_line(line)

    # ---- 线程主体 ----
    def run(self) -> None:
        name = self._port_name
        port: Optional[PortLike] = None
        try:
            port = self._port_factory(name) if name else None
            if port is None:
                self.sig_disconnected.emit("未选择串口")
                return
            port.open()
        except PortBusyError as e:
            self.sig_disconnected.emit(str(e))
            return
        except PortError as e:
            self.sig_disconnected.emit(str(e))
            return
        except Exception as e:
            self.sig_disconnected.emit(f"打开串口失败: {e}")
            return

        outbox = Outbox()
        session = Session(outbox, self._emit_safe, target_hz=self.target_hz,
                          hb_hz=self.hb_hz)
        session.on_connected()
        self._debug_rx_tail = b""
        self.sig_connected.emit(port.name)

        splitter = LineSplitter(max_line=TX_MAX_BYTES,
                                on_overflow=self._on_rx_overflow)
        rx_bytes = 0
        tx_bytes = 0
        dropped = 0
        last_stats_ms = time.monotonic() * 1000
        reason = ""

        try:
            while not self._stop_event:
                self._drain_intents(session)
                if self._stop_event:
                    reason = "用户断开"
                    break
                try:
                    data = port.read(4096)
                except PortGoneError as e:
                    reason = str(e)
                    break
                except OSError as e:
                    reason = f"链路异常: {e}"
                    break
                if data:
                    rx_bytes += len(data)
                    self._receive_data(session, splitter, data)
                session.tick()
                frame = outbox.next_out()
                if session.debug_mode:
                    # Queued text commands must never reach the servo bus.
                    while outbox.next_out() is not None:
                        pass
                    frame = None
                if frame is not None:
                    try:
                        port.write(frame)
                    except PortGoneError as e:
                        reason = str(e)
                        break
                    tx_bytes += len(frame)
                    try:
                        self.sig_tx_line.emit(frame.decode("ascii").rstrip("\n"))
                    except UnicodeDecodeError:
                        pass
                dbg = outbox.take_debug()
                if dbg is not None:
                    try:
                        port.write(dbg)
                        tx_bytes += len(dbg)
                        self.sig_tx_line.emit("HEX " + dbg.hex(" ").upper())
                    except PortGoneError as e:
                        reason = str(e)
                        break
                now_ms = time.monotonic() * 1000
                if now_ms - last_stats_ms >= STATS_INTERVAL_MS:
                    dt = (now_ms - last_stats_ms) / 1000.0
                    self.sig_stats.emit({
                        "rx_rate": rx_bytes / dt, "tx_rate": tx_bytes / dt,
                        "dropped": dropped + outbox.dropped_normal,
                        "pending": outbox.pending_count(),
                    })
                    rx_bytes = tx_bytes = 0
                    last_stats_ms = now_ms
        finally:
            try:
                port.close()
            except Exception:
                pass
            session.on_disconnected(reason)
            self.sig_disconnected.emit(reason)

    def _emit_safe(self, kind: str, payload) -> None:
        try:
            self.sig_event.emit(kind, payload)
        except RuntimeError:
            pass  # 线程退出边界

    def _on_rx_overflow(self) -> None:
        pass  # 计数由 stats.dropped 合并；此处仅丢弃超长行
