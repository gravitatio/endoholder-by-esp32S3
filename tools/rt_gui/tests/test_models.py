"""G2/G4：数据模型与校验（纯逻辑，无 Qt）。"""
from __future__ import annotations

import pytest

from rt_gui import models
from rt_gui.models import (INVALID_POSE, CableSample, ParamsSnapshot, Pose,
                           SnapStitcher, State, WorkspaceLimits,
                           cable_from_line, parse_pose_field, state_from_line,
                           validate_param_relations)
from rt_gui.protocol import CableLine, ParamLine, StateLine, parse_line


class TestWorkspaceLimits:
    def test_defaults(self):
        w = WorkspaceLimits()
        assert w.run_radius_mm == 30.0 and w.run_yaw_limit_deg == 180.0
        assert w.contains(0, 0, 0)
        assert w.contains(21, 21, 0)       # hypot(21,21)≈29.7 < 30
        assert w.contains(30, 0, 180)
        assert w.contains(0, -30, -180)
        assert not w.contains(22, 22, 0)   # 超出半径
        assert not w.contains(0, 0, 181)   # 超出 yaw
        assert not w.contains(40, 40, 0)    # 超出 |x|+|y|<=60.104 之外的菱形角
        assert not w.contains(50, 10, 0)    # |x|+|y|=60 在菱形内但超半径→由半径拒绝

    def test_clamp_xy(self):
        w = WorkspaceLimits(run_radius_mm=10, run_yaw_limit_deg=30)
        x, y = w.clamp_xy(100, 100)
        assert abs((x ** 2 + y ** 2) ** 0.5 - 10.0) < 1e-6
        x, y = w.clamp_xy(1, 1)             # 圆内不变
        assert (x, y) == (1.0, 1.0)
        x, y = w.clamp_xy(0, 0)             # 圆心不动
        assert (x, y) == (0.0, 0.0)


class TestPose:
    def test_parse_pose(self):
        p = parse_pose_field("1.5/2.5/3.5")
        assert p.valid and (p.x, p.y, p.yaw) == (1.5, 2.5, 3.5)
        assert not parse_pose_field("?").valid
        assert not parse_pose_field("1/2").valid
        assert not parse_pose_field("nan/0/0").valid

    def test_invalid_pose_is_singleton_frozen(self):
        assert INVALID_POSE is models.INVALID_POSE
        assert not INVALID_POSE.valid


class TestParamsSnapshot:
    def _lines(self, *vals):
        return [ParamLine(seq=1, rev=1, values={"vmax_xy": str(vals[0]),
                                                "load_target": str(vals[1]),
                                                "control_hz": str(vals[2]),
                                                "learn_while_moving": str(vals[3]),
                                                "length_sign": vals[4]})]

    def test_from_lines_and_limits(self):
        ps = ParamsSnapshot.from_lines(self._lines(5.5, 60, 100, 0, "-1,-1,1,1"))
        assert ps.rev == 1
        assert ps.get("vmax_xy") == 5.5
        assert ps.get("load_target") == 60
        assert ps.get("control_hz") == 100
        assert ps.get("learn_while_moving") is False
        assert ps.get("length_sign") == [-1, -1, 1, 1]
        w = ps.limits()
        assert (w.run_radius_mm, w.run_yaw_limit_deg) == (30.0, 180.0)

    def test_limits_from_run_params(self):
        lines = [ParamLine(seq=1, rev=1, values={"run_radius_mm": "12.5",
                                                 "run_yaw_limit_deg": "45"})]
        w = ParamsSnapshot.from_lines(lines).limits()
        assert w.run_radius_mm == 12.5 and w.run_yaw_limit_deg == 45.0

    def test_parse_value_kinds(self):
        assert ParamsSnapshot.parse_value("length_sign", "-1,-1,1,1") == [-1, -1, 1, 1]
        assert ParamsSnapshot.parse_value("learn_while_moving", "1") is True
        assert ParamsSnapshot.parse_value("load_target", "60") == 60


class TestValidateRelations:
    def test_ok(self):
        v = {k: models.PARAM_SPECS[k].default for k in models.PARAM_SPECS}
        assert validate_param_relations(v) == []

    def test_load_chain(self):
        v = {k: models.PARAM_SPECS[k].default for k in models.PARAM_SPECS}
        v["load_low"] = 120; v["load_high"] = 100
        errs = validate_param_relations(v)
        assert any("load" in e for e in errs)

    def test_alpha_and_comp(self):
        v = {k: models.PARAM_SPECS[k].default for k in models.PARAM_SPECS}
        v["alpha_min"] = 1.0
        v["comp_step_frac"] = 2.0
        errs = validate_param_relations(v)
        assert len(errs) == 2

    def test_hz_sets(self):
        v = {k: models.PARAM_SPECS[k].default for k in models.PARAM_SPECS}
        v["control_hz"] = 33
        v["telemetry_hz"] = 5
        v["estimator_hz"] = 500
        errs = validate_param_relations(v)
        assert len(errs) == 3


class TestCableSample:
    def test_parse_full(self):
        line = ("CABLE,42,p=1,2,3,4,goal=5,6,7,8,speed=0,0,0,0,"
                "signed_load=-1,-2,-3,-4,load=10,20,30,40,"
                "load_filtered=9.5,19.5,29.5,39.5,alpha=0.1,-0.2,0.3,0.0,"
                "comp_mm=0.1,0.2,0.3,0.4,"
                "learn_state=TIGHTEN/RELEASE/TIGHTEN/MONITOR,"
                "learn_allowed=1/0/1/0,freeze_reason=NONE/MOVING/NONE/ACCEL,"
                "fresh_mask=10,age_ms=1/?/3/?,voltage=4.9,temp=35,status=0,"
                "moving=1,read_us=10,calc_us=20,write_us=30,cycle_us=40,"
                "max_cycle_us=50,lateness_us=0,deadline_miss=0,estimator_us=5,"
                "max_estimator_us=6,telemetry_drop=0,event_drop=0,superseded=1")
        m = parse_line(line)
        assert isinstance(m, CableLine)
        c = cable_from_line(m)
        assert c.sample_id == 42
        assert c.load == (10, 20, 30, 40)
        assert c.load_filtered == (9.5, 19.5, 29.5, 39.5)
        assert c.learn_state == ("TIGHTEN", "RELEASE", "TIGHTEN", "MONITOR")
        assert c.learn_allowed == (True, False, True, False)
        assert c.fresh_mask == 10
        assert c.fresh(1) and c.fresh(3) and not c.fresh(0)
        assert c.age_of(0) == 1 and c.age_of(2) == 3
        assert c.age_of(1) is None and c.age_of(9) is None

    def test_bad_arrays_fall_back(self):
        m = parse_line("CABLE,1,load=1,2,3")
        c = cable_from_line(m)
        assert c.load == (0, 0, 0, 0)


class TestSnapshotStitching:
    def test_pair_same_sample(self):
        st = SnapStitcher(now_ms=1000.0)
        assert st.feed_cable(parse_line("CABLE,7,fresh_mask=15")) is None
        snap = st.feed_state(parse_line("STATE,7,state=RUN,boot=1,session=2"))
        assert snap is not None and snap.cable is not None
        assert snap.cable.fresh_mask == 15

    def test_cable_after_state_merges(self):
        st = SnapStitcher(now_ms=1000.0)
        st.feed_state(parse_line("STATE,7,state=RUN"))
        snap = st.feed_cable(parse_line("CABLE,7,fresh_mask=3"))
        assert snap is not None and snap.cable.fresh_mask == 3

    def test_stale_cable_dropped_on_next_state(self):
        st = SnapStitcher(now_ms=1000.0)
        st.feed_cable(parse_line("CABLE,1,fresh_mask=15"))
        snap = st.feed_state(parse_line("STATE,10,state=RUN"))
        assert snap is not None and snap.cable is None  # 1 vs 10 落后超 MAX_LAG

    def test_staleness(self):
        snap = state_from_line(parse_line("STATE,1,state=RUN"), host_time_ms=1000.0)
        assert not snap.is_stale(1300.0, 500.0)
        assert snap.is_stale(1501.0, 500.0)

    def test_target_age_optional(self):
        ln = parse_line("STATE,1,state=RUN,target_age_ms=?")
        assert state_from_line(ln, 0.0).target_age_ms is None
        ln = parse_line("STATE,1,state=RUN,target_age_ms=250")
        assert state_from_line(ln, 0.0).target_age_ms == 250


def test_calibration_defaults_and_bounds_match_firmware():
    from rt_gui.mock_device import DEFAULT_PARAMS
    expected = dict(load_high=500, hard_load=550, instant_load=600, recover_low=40, recover_high=80,
                    model_L=117, alpha_min=-4, alpha_max=6,
                    calibration_timeout_ms=60000, calibration_xy_mm=5,
                    calibration_yaw_deg=10, calibration_settle_ms=250)
    for key, value in expected.items():
        assert models.PARAM_SPECS[key].default == value
        assert DEFAULT_PARAMS[key] == value
    for key, value in (("calibration_xy_mm", 0), ("calibration_xy_mm", 21),
                       ("calibration_yaw_deg", 46), ("calibration_settle_ms", 49),
                       ("calibration_settle_ms", 2001), ("calibration_timeout_ms", 1400)):
        params = dict(DEFAULT_PARAMS, **{key: value})
        assert validate_param_relations(params), (key, value)


def test_calibration_settling_budget_and_threshold_defaults():
    from rt_gui.mock_device import DEFAULT_PARAMS
    expected = dict(calibration_wait_ms=2000, calibration_speed_limit=100, calibration_pos_counts=4)
    for key, value in expected.items():
        assert models.PARAM_SPECS[key].default == DEFAULT_PARAMS[key] == value
        assert models.PARAM_SPECS[key].rw == "stop"
    for edits in ({"calibration_wait_ms": 200}, {"calibration_wait_ms": 10001},
                  {"calibration_speed_limit": 1001}, {"calibration_pos_counts": 0},
                  {"calibration_pos_counts": 101},
                  {"calibration_wait_ms": 300, "calibration_settle_ms": 400},
                  {"calibration_wait_ms": 300, "settle_ms": 400}):
        assert validate_param_relations(dict(DEFAULT_PARAMS, **edits))


def test_runtime_tension_band_defaults_and_validation_are_separate():
    from rt_gui.mock_device import DEFAULT_PARAMS
    for key, value in dict(tension_low=50, tension_high=70,
                           tension_recover_low=55, tension_recover_high=65).items():
        assert models.PARAM_SPECS[key].default == DEFAULT_PARAMS[key] == value
        assert models.PARAM_SPECS[key].rw == "hot"
    assert not validate_param_relations(DEFAULT_PARAMS)
    for edits in ({"tension_low": -1}, {"tension_low": 55},
                  {"tension_recover_low": 61}, {"tension_recover_high": 59},
                  {"tension_high": 65}, {"tension_high": 501}):
        assert validate_param_relations(dict(DEFAULT_PARAMS, **edits))
