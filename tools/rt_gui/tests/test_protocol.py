"""G1：协议编码与解析（纯逻辑，无 Qt）。"""
from __future__ import annotations

import pytest

from rt_gui import protocol
from rt_gui.protocol import (Ack, CableLine, CalLine, EndLine, Err, Evt, Info,
                             LineSplitter, ParamLine, RawLine, StateLine)


class TestEncode:
    def test_target_benchmark(self):
        # 计划 G1 基准用例
        assert protocol.encode_target(9, 7, 1, 2, 3) == b"TARGET,9,7,1.000,2.000,3.000,250\n"

    def test_target_ttl(self):
        assert protocol.encode_target(1, 2, 0, 0, 0, ttl_ms=50) == b"TARGET,1,2,0.000,0.000,0.000,50\n"
        assert protocol.encode_target(1, 2, 0, 0, 0, ttl_ms=2000) == b"TARGET,1,2,0.000,0.000,0.000,2000\n"

    @pytest.mark.parametrize("args", [
        (-1, 1, 0, 0, 0), (2**32, 1, 0, 0, 0), (1, 2**32, 0, 0, 0),
        (1, 1, float("nan"), 0, 0), (1, 1, 0, float("inf"), 0),
    ])
    def test_target_bad(self, args):
        with pytest.raises(ValueError):
            protocol.encode_target(*args)

    def test_target_ttl_bounds(self):
        with pytest.raises(ValueError):
            protocol.encode_target(1, 1, 0, 0, 0, ttl_ms=49)
        with pytest.raises(ValueError):
            protocol.encode_target(1, 1, 0, 0, 0, ttl_ms=2001)

    def test_simple_encoders(self):
        assert protocol.encode_hello(1) == b"HELLO,1\n"
        assert protocol.encode_stop(3) == b"STOP,3\n"
        assert protocol.encode_hb(4, 7) == b"HB,4,7\n"
        assert protocol.encode_torque(5, True) == b"TORQUE,5,1\n"
        assert protocol.encode_feed(6, -12) == b"FEED,6,-12\n"
        assert protocol.encode_feed(6, 0) == b"FEED,6,0\n"
        assert protocol.encode_param_save(8, 3) == b"PARAM_SAVE,8,3\n"
        assert protocol.encode_debug(9) == b"DEBUG,9\n"

    def test_param_set_ordering(self):
        out = protocol.encode_param_set(1, 2, [("vmax_xy", 6), ("load_target", 70)])
        assert out == b"PARAM_SET,1,2,vmax_xy=6,load_target=70\n"
        out = protocol.encode_param_set(1, 2, {"length_sign": [-1, 1, -1, 1]})
        assert out == b"PARAM_SET,1,2,length_sign=-1/1/-1/1\n"

    def test_seq_wraparound(self):
        # uint32 回绕编码可用
        assert protocol.encode_hello(2**32 - 1) == b"HELLO,4294967295\n"
        with pytest.raises(ValueError):
            protocol.encode_hello(2**32)


class TestParseNumbers:
    def test_u32(self):
        assert protocol.parse_u32("0") == 0
        assert protocol.parse_u32("4294967295") == 2**32 - 1
        assert protocol.parse_u32("4294967296") is None
        assert protocol.parse_u32("") is None
        assert protocol.parse_u32("-1") is None

    def test_i32(self):
        assert protocol.parse_i32("-2147483648") == -2**31
        assert protocol.parse_i32("2147483647") == 2**31 - 1
        assert protocol.parse_i32("2147483648") is None

    def test_f32(self):
        assert protocol.parse_f32("1.5") == 1.5
        assert protocol.parse_f32("-0.25") == -0.25
        for bad in ("nan", "inf", "-inf", "1e99", "-1e99", "", "abc"):
            assert protocol.parse_f32(bad) is None, bad


class TestParseLine:
    def test_ack(self):
        m = protocol.parse_line("ACK,41,TARGET,RECEIVED")
        assert isinstance(m, Ack)
        assert (m.seq, m.cmd, m.action) == (41, "TARGET", "RECEIVED")

    def test_err_with_extra(self):
        m = protocol.parse_line("ERR,42,TARGET,OUT_OF_RANGE,x=99")
        assert isinstance(m, Err)
        assert m.code == "OUT_OF_RANGE" and m.extra == {"x": "99"}

    def test_err_line_level(self):
        m = protocol.parse_line("ERR,0,?,LINE_TOO_LONG")
        assert isinstance(m, Err)
        assert (m.seq, m.cmd, m.code) == (0, "?", "LINE_TOO_LONG")

    def test_evt(self):
        m = protocol.parse_line("EVT,50,READY,session=7")
        assert isinstance(m, Evt)
        assert m.name == "READY" and m.fields == {"session": "7"}

    def test_info_caps(self):
        m = protocol.parse_line("INFO,40,proto=2,boot=123,session=7,state=RUN,cap=TARGET|HB")
        assert isinstance(m, Info)
        assert m.proto == 2 and m.boot == 123 and m.caps == frozenset({"TARGET", "HB"})

    def test_param_line_array_continuation(self):
        m = protocol.parse_line("PARAM,12,rev=2,length_sign=-1,-1,1,1,vmax_xy=5.5")
        assert isinstance(m, ParamLine)
        assert m.values["length_sign"] == "-1,-1,1,1"
        assert m.values["vmax_xy"] == "5.5"

    def test_state_cable_cal_end(self):
        assert isinstance(protocol.parse_line("STATE,1,boot=1,session=2,t_us=3,state=RUN"),
                          StateLine)
        assert isinstance(protocol.parse_line("CABLE,1,fresh_mask=15"), CableLine)
        assert isinstance(protocol.parse_line("CAL,71,rev=1,axis=1,c0_mm=1.0,g_cal=2072,p_cal=2050,load=60,t_us=1"),
                          CalLine)
        assert isinstance(protocol.parse_line("END,12"), EndLine)

    def test_unknown_kind_is_raw(self):
        m = protocol.parse_line("FOOBAR,1,2")
        assert isinstance(m, RawLine) and m.text == "FOOBAR,1,2"

    @pytest.mark.parametrize("line", ["", "ACK", "ACK,", "STATE,", "ACK,abc,X,Y",
                                      "STATE,abc"])
    def test_invalid_lines(self, line):
        assert protocol.parse_line(line) is None

    def test_command_lines_are_raw(self):
        # 入向出现命令名（理论上不该发生）→ 进原始监视而非崩溃
        assert isinstance(protocol.parse_line("ZERO,7,"), RawLine)
        assert isinstance(protocol.parse_line("TARGET"), RawLine)


class TestLineSplitter:
    def test_fragmented(self):
        sp = LineSplitter(max_line=1024, on_overflow=lambda n: None)
        lines = sp.push(b"TA")
        assert lines == []
        lines = sp.push(b"RGET,8,7,0,")
        assert lines == []
        lines = sp.push(b"0,0,250\r\nINIT,9\nMOVE,10\n")
        assert lines == ["TARGET,8,7,0,0,0,250", "INIT,9", "MOVE,10"]

    def test_overflow_drop(self):
        dropped = []
        sp = LineSplitter(max_line=16, on_overflow=dropped.append)
        long_line = b"X" * 100 + b"\nOK,1\n"
        assert sp.push(long_line) == ["OK,1"]
        assert len(dropped) == 1
