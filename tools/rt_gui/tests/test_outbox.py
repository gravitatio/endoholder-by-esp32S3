"""G5：发送队列优先级与覆盖语义。"""
from __future__ import annotations

from rt_gui.transport import Outbox


class TestOutboxPriority:
    def test_stop_first(self):
        o = Outbox()
        o.push_normal(b"N1")
        o.set_target(b"T1")
        o.set_hb(b"H1")
        o.push_stop(b"S1")
        assert o.next_out() == b"S1"
        assert o.next_out() == b"N1"      # 普通命令先于 HB/TARGET
        assert o.next_out() == b"H1"
        assert o.next_out() is None      # TARGET 已被 STOP 丢弃
        assert o.next_out() is None

    def test_stop_clears_target(self):
        o = Outbox()
        o.set_target(b"T1")
        o.push_stop(b"S1")
        assert o.next_out() == b"S1"
        assert o.next_out() is None       # TARGET 被 STOP 丢弃

    def test_target_single_slot(self):
        o = Outbox()
        for i in range(100):
            o.set_target(f"T{i}".encode())
        assert o.next_out() == b"T99"     # 1000 目标只留最新
        assert o.next_out() is None
        assert o.target_overwrites == 99

    def test_normal_cap(self):
        o = Outbox()
        for i in range(16):
            assert o.push_normal(f"N{i}".encode())
        assert not o.push_normal(b"NFULL")
        assert o.dropped_normal == 1
        out = []
        while True:
            n = o.next_out()
            if n is None:
                break
            out.append(n)
        assert len(out) == 16 and out[0] == b"N0"

    def test_hb_single_slot(self):
        o = Outbox()
        o.set_hb(b"H1")
        o.set_hb(b"H2")
        assert o.next_out() == b"H2"
        assert o.next_out() is None

    def test_debug_queue(self):
        o = Outbox()
        assert o.push_debug(b"D1")
        assert o.take_debug() == b"D1"
        assert o.take_debug() is None

    def test_pending_count(self):
        o = Outbox()
        o.push_normal(b"N1")
        o.set_hb(b"H1")
        o.set_target(b"T1")
        assert o.pending_count() == 3
