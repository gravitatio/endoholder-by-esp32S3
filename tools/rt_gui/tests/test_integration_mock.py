"""端到端集成：CommsThread + FakePort + MockLink 进程内闭环（--mock 通信路径）。

覆盖 G4/G6 关键语义：连接握手（INFO→参数/标定自动读取）、快照到达、
ZERO 请求-应答、断开重连不重发 ZERO/START/TARGET、重连后恢复只读轮询。

线程纪律：本文件**不使用 qtbot.waitSignal/waitUntil**——它们依赖嵌套事件循环，
在整套测试的高负载之后（大量 pyqtgraph 控件已创建/销毁）会出现
Windows 上 0% CPU 的死锁（信号永远收不到，测试挂死）。
替代方案：信号用普通 Python 可调用对象直连（在发射线程直接执行，不经事件队列），
等待条件用 processEvents + sleep 轮询。生产代码路径不受影响。
"""

from __future__ import annotations

import time

from PySide6.QtWidgets import QApplication

from rt_gui.mock_device import MockDevice, MockLink
from rt_gui.transport import CommsThread


def _wait_for(pred, timeout_s: float = 5.0, what: str = "条件") -> None:
    """轮询等待（不进入嵌套事件循环，避免 pytest-qt 死锁）。"""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        QApplication.processEvents()
        if pred():
            return
        time.sleep(0.02)
    raise AssertionError(f"等待超时：{what}")


def _wire(thread):
    events = []
    tx = []
    rx = []
    connected = []
    disconnected = []
    # 普通可调用对象 → PySide 会包一层主线程亲和的代理，跨线程信号按
    # 排队方式投递，由 _wait_for 里的 processEvents 驱动送达。
    thread.sig_event.connect(lambda k, p: events.append((k, p)))
    thread.sig_tx_line.connect(lambda line: tx.append(line))
    thread.sig_rx_line.connect(lambda line: rx.append(line))
    thread.sig_connected.connect(lambda n: connected.append(n))
    thread.sig_disconnected.connect(lambda r: disconnected.append(r))
    return events, tx, rx, connected, disconnected


def test_mock_end_to_end(qtbot):
    link = MockLink()
    assert isinstance(link.device, MockDevice)
    thread = CommsThread(lambda name: link.port)
    try:
        events, tx, rx, connected, disconnected = _wire(thread)

        thread.connect_port("MOCK")
        _wait_for(lambda: connected, 5.0, "sig_connected")
        _wait_for(lambda: any(k == "info" for k, _ in events), 5.0, "INFO 事件")
        _wait_for(lambda: any(k == "params" for k, _ in events), 5.0, "参数读取")
        _wait_for(lambda: any(k == "snapshot" for k, _ in events), 5.0, "快照到达")
        # 未标定设备：CAL_GET → ERR NOT_CALIBRATED
        _wait_for(lambda: any(k == "err" and getattr(p, "cmd", None) == "CAL_GET"
                              for k, p in events), 5.0, "CAL_GET 未标定错误")
        # 握手期发送了 HELLO/STATUS，但没有运动命令
        assert any(l.startswith("HELLO,") for l in tx)
        assert not any(l.startswith(("ZERO,", "START,", "TARGET,", "FEED,"))
                       for l in tx)

        # ZERO：ACK,ZERO,APPLIED 事件返回
        thread.request("ZERO")
        _wait_for(lambda: any(k == "ack" and getattr(p, "cmd", None) == "ZERO"
                              for k, p in events), 5.0, "ZERO 应答")

        # 断开 → 重连：只重建链路+读状态，不重发 ZERO/START/TARGET
        thread.disconnect("测试重连")
        _wait_for(lambda: disconnected, 5.0, "sig_disconnected")
        tx.clear()
        n = len(events)
        thread.connect_port("MOCK")
        _wait_for(lambda: len(connected) >= 2, 5.0, "重连 sig_connected")
        _wait_for(lambda: any(k == "params" for k, p in events[n:]), 5.0,
                  "重连后参数读取")
        _wait_for(lambda: any(l.startswith(("HELLO,", "STATUS,")) for l in tx),
                  5.0, "重连后 HELLO/STATUS")
        assert not any(l.startswith(("ZERO,", "START,", "TARGET,", "FEED,"))
                       for l in tx)

        # STOP 独立路径：设备回复 ACK + STOPPED 事件
        thread.request("STOP")
        _wait_for(lambda: any(k == "stopped" for k, _ in events), 5.0,
                  "STOPPED 事件")

        thread.disconnect("测试结束")
        _wait_for(lambda: len(disconnected) >= 2, 5.0, "结束断开事件")
        _wait_for(lambda: not thread.isRunning(), 5.0, "通信线程退出")
    finally:
        thread.disconnect("清理")
        _wait_for(lambda: not thread.isRunning(), 3.0, "线程清理退出")
