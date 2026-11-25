#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
host_check.py — RCM-endoholder 主机侧串口联调脚本（dev_plan §2，可选）

用法（需 `pip install pyserial`）：
    python host_check.py ping                # PING 探测，断言 OK,PING,1111
    python host_check.py diag                # 收集包含完整反馈的 DIAG 多行块
    python host_check.py feed 50             # FEED 50，等到 EVT,FEED,DONE
    python host_check.py jog 1 200           # JOG 1 200（无完成事件，发完即返回）
    python host_check.py pair 1 100          # PAIR 1 100
    python host_check.py zero [x [y]]        # ZERO（默认 0 0）
    python host_check.py mode init|start|standby|debug
    python host_check.py move 20 10          # MOVE，计时到 EVT,MOVE,DONE
    python host_check.py raw "DIAG"          # 发任意一行，回显 0.5s 内响应
    python host_check.py check               # 跑一遍检查点 D 冒烟序列（v8 多圈版）+ 计时

端口：默认自动探测 USB CDC（Espressif VID 303A）；手动指定用 --port COM16。
波特率：115200（firmware 固定）。
"""
import argparse
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("缺少 pyserial：请先 `pip install pyserial`")


BAUD = 115200
VID_ESPRESSIF = 0x303A
DEFAULT_READ_TIMEOUT = 2.0


def find_port():
    """自动找 ESP32-S3 USB CDC（VID 303A），找不到退回第一个可用串口。"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    for p in ports:
        if p.vid == VID_ESPRESSIF:
            return p.device
    return ports[0].device


class Host:
    def __init__(self, port, timeout=DEFAULT_READ_TIMEOUT):
        self.ser = serial.Serial(port, BAUD, timeout=timeout)
        time.sleep(0.2)
        self.ser.reset_input_buffer()  # 丢弃上电横幅/残留

    def close(self):
        self.ser.close()

    def send(self, line):
        self.ser.write((line + "\r\n").encode("ascii"))

    def readline(self, timeout=None):
        """读一行（剥 CRLF）。超时返回 None。"""
        if timeout is not None:
            old = self.ser.timeout
            self.ser.timeout = timeout
        raw = self.ser.readline()
        if timeout is not None:
            self.ser.timeout = old
        if not raw:
            return None
        return raw.decode("ascii", "replace").rstrip("\r\n")

    def drain(self, window=0.5):
        """回显窗口内所有行（用于 raw / 无完成事件的命令）。"""
        out = []
        deadline = time.monotonic() + window
        while time.monotonic() < deadline:
            line = self.readline(timeout=0.1)
            if line is None:
                continue
            out.append(line)
        return out

    def wait_for(self, predicate, timeout=DEFAULT_READ_TIMEOUT):
        """读到满足 predicate 的一行；返回该行，超时返回 None。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.readline(timeout=0.1)
            if line is None:
                continue
            if predicate(line):
                return line
        return None


def ok(h, cmd, *args):
    h.send(" ".join([cmd] + [str(a) for a in args]))
    return h.readline()


def cmd_ping(h):
    h.send("PING")
    line = h.readline()
    print(f"  <- {line}")
    return line == "OK,PING,1111"


def cmd_diag(h):
    h.send("DIAG")
    lines = []
    # DIAG 块以 DIAG 开头、END 结束；当前包含 STAT 共 11 个结果行，留出异步事件余量
    while len(lines) < 16:
        line = h.readline()
        if line is None:
            break
        lines.append(line)
        if line == "END":
            break
    for l in lines:
        print(f"  <- {l}")
    return lines


def cmd_feed(h, steps):
    t0 = time.perf_counter()
    h.send(f"FEED {steps}")
    ack = h.readline()
    if ack != "OK,FEED":
        print(f"  <- {ack}")
        return None
    evt = h.wait_for(lambda l: l.startswith("EVT,FEED,"))
    dt = time.perf_counter() - t0
    print(f"  <- {ack}  ->  {evt}  ({dt*1000:.1f} ms)")
    return dt if (evt and f"pos={steps}" in evt) else None


def cmd_move(h, x, y):
    t0 = time.perf_counter()
    h.send(f"MOVE {x} {y}")
    ack = h.readline()
    if ack != "OK,MOVE,QUEUED":
        print(f"  <- {ack}")
        return None
    evt = h.wait_for(lambda l: l.startswith("EVT,MOVE,"), timeout=15.0)
    dt = time.perf_counter() - t0
    print(f"  <- {ack}  ->  {evt}  ({dt*1000:.1f} ms)")
    return dt if evt == "EVT,MOVE,DONE" else None


def cmd_jog(h, id_, delta):
    h.send(f"JOG {id_} {delta}")
    line = h.readline()
    print(f"  <- {line}（无完成事件，观察实际运动方向/行程）")
    return line == "OK,JOG"


def cmd_pair(h, first, delta):
    h.send(f"PAIR {first} {delta}")
    line = h.readline()
    print(f"  <- {line}（无完成事件）")
    return line == "OK,PAIR"


def cmd_zero(h, x=0.0, y=0.0):
    h.send(f"ZERO {x} {y}")
    ack = h.readline()
    print(f"  <- {ack}")
    if ack == "OK,ZERO":
        ref = h.readline()
        note = h.readline()
        print(f"  <- {ref}")
        if note:
            print(f"  <- {note}")
    return ack == "OK,ZERO"


def cmd_mode(h, mode):
    h.send(mode.upper())
    ack = h.readline()
    print(f"  <- {ack}")
    if mode == "debug":
        # DEBUG 异步：等 EVT,MODE,DEBUG_READY
        evt = h.wait_for(lambda l: l.startswith("EVT,MODE,"))
        print(f"  <- {evt}")
    return ack == f"OK,{mode.upper()}"


def run_check(h):
    print("== RCM-endoholder 检查点 D 冒烟（v8 多圈版） ==")
    results = []

    print("[1/8] PING")
    results.append(("PING 四路应答", cmd_ping(h)))

    print("[2/8] DIAG（完整反馈、多圈模式 multi=15）")
    diag = cmd_diag(h)
    bus = next((l for l in diag if l.startswith("BUS,")), "")
    stale = ",stale=1" in bus
    multi = ",multi=15" in bus
    results.append(("DIAG 反馈非 stale", not stale))
    results.append(("四路多圈模式 multi=15", multi))

    print("[4/8] FEED 50（期望 ~100ms）")
    dt = cmd_feed(h, 50)
    results.append(("FEED 50 → DONE", dt is not None))

    print("[5/8] INIT → JOG 1 200 → PAIR 1 100")
    results.append(("INIT", cmd_mode(h, "init")))
    results.append(("JOG 1 200", cmd_jog(h, 1, 200)))
    results.append(("PAIR 1 100", cmd_pair(h, 1, 100)))

    print("[6/8] ZERO 0 0")
    results.append(("ZERO", cmd_zero(h, 0.0, 0.0)))

    print("[7/8] START → MOVE 20 10")
    results.append(("START", cmd_mode(h, "start")))
    dt = cmd_move(h, 20.0, 10.0)
    results.append(("MOVE 20 10 → DONE", dt is not None))

    print("[8/8] DIAG（复核坐标）")
    diag = cmd_diag(h)
    stat = next((l for l in diag if l.startswith("STAT,")), "")
    results.append(("DIAG STAT 反馈坐标", bool(stat)))

    print("\n== 结果 ==")
    for name, passed in results:
        print(f"  [{'PASS' if passed else 'FAIL'}] {name}")
    n_ok = sum(1 for _, p in results if p)
    print(f"  {n_ok}/{len(results)} 通过")


def main():
    ap = argparse.ArgumentParser(description="RCM-endoholder 主机串口联调")
    ap.add_argument("cmd", choices=[
        "ping", "diag", "feed", "jog", "pair",
        "zero", "mode", "move", "raw", "check"])
    ap.add_argument("args", nargs="*", help="命令参数")
    ap.add_argument("--port", default=None, help="串口（默认自动探测 USB CDC）")
    args = ap.parse_args()

    port = args.port or find_port()
    if port is None:
        sys.exit("未找到串口，请用 --port 手动指定")
    print(f"串口: {port} @ {BAUD}")

    h = Host(port)
    try:
        c = args.cmd
        if c == "ping":
            cmd_ping(h)
        elif c == "diag":
            cmd_diag(h)
        elif c == "feed":
            cmd_feed(h, int(args.args[0]))
        elif c == "jog":
            cmd_jog(h, int(args.args[0]), int(args.args[1]))
        elif c == "pair":
            cmd_pair(h, int(args.args[0]), int(args.args[1]))
        elif c == "zero":
            x = float(args.args[0]) if len(args.args) > 0 else 0.0
            y = float(args.args[1]) if len(args.args) > 1 else 0.0
            cmd_zero(h, x, y)
        elif c == "mode":
            cmd_mode(h, args.args[0])
        elif c == "move":
            cmd_move(h, float(args.args[0]), float(args.args[1]))
        elif c == "raw":
            h.send(" ".join(args.args))
            for l in h.drain(0.5):
                print(f"  <- {l}")
        elif c == "check":
            run_check(h)
    finally:
        h.close()


if __name__ == "__main__":
    main()
