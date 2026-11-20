"""Manual lie-down during active follow yields temporarily without locking, and waits for a bracelet gap before auto-standing again."""
import ast
import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from m20_follow.auto_follow import AutoFollow
from m20_follow.transport import M20Session
from test_native import ready, settings


def make_session(state):
    s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
    s._state = state
    return s


def run_stop_transition(auto, state, now, *, auto_owned=True, reason="test_robot_state_lost"):
    """Execute the real FollowerNode.tick stop-transition branch without ROS imports."""
    p = Path(__file__).parents[1] / "m20_follow/ros_node.py"
    cls = next(n for n in ast.parse(p.read_text(encoding="utf-8")).body if isinstance(n, ast.ClassDef))
    tick = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "tick")
    branch = next(
        n for n in tick.body
        if isinstance(n, ast.If) and isinstance(n.test, ast.BoolOp)
        and any(isinstance(v, ast.Name) and v.id == "was_active" for v in n.test.values)
    )
    fn = ast.FunctionDef(
        name="handle_stop",
        args=ast.arguments(posonlyargs=[], args=[ast.arg(arg=x) for x in ("self", "now", "state", "was_active")],
                           kwonlyargs=[], kw_defaults=[], defaults=[]),
        body=[branch], decorator_list=[],
    )
    scope = {}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])), str(p), "exec"), scope)
    node = SimpleNamespace(
        auto=auto,
        auto_owned_mode=auto_owned,
        follow_mode=SimpleNamespace(value=0, gait=0x1003),
        straight=SimpleNamespace(active=False, reason=reason),
        session=Mock(),
        get_logger=Mock(),
    )
    scope["handle_stop"](node, now, state, True)
    return node


@pytest.mark.parametrize("motion,gait", [(4, 0x1003), (4, 0), (0, 0)])
def test_manual_lie_down_during_follow_yields_without_locking_and_waits_for_bracelet_gap(tmp_path, motion, gait):
    stop_path = tmp_path / "stop.json"
    auto = AutoFollow({"enabled": True, "exclusive_control": True, "acquire_seconds": 1.0, "lost_seconds": 5.0}, stop_path)
    auto._save()
    state = replace(ready(100.0), mode=0, motion=motion, gait=gait, vx=0.0, vy=0.0, wz=0.0)
    node = run_stop_transition(auto, state, 100.0)
    assert node.auto_owned_mode is False
    assert auto.inhibited is False
    assert auto.await_reacquire is True
    assert auto.reason == "manual_lie_down"
    assert json.loads(stop_path.read_text())["inhibited"] is False

    # Even after the 1.5s cooldown, keeping the bracelet present must NOT immediately auto-stand.
    session = make_session(replace(state, basic_at=102.0, motion_at=102.0))
    for i in range(10):
        t = 102.0 + i * 0.2
        st = replace(state, basic_at=t, motion_at=t)
        session._state = st
        auto.stand_input = {"ready": True, "reason": "stand_tag_recognized", "pair_at": t}
        assert auto.stand_step(t, st, session, target_ok=True, pair_at=t, active=False) is False
        assert auto.step(t, target_ok=False, pair_at=None, active=False, robot_ready=False,
                         prepare_blocker="robot_not_available", mode=0, assist_status="not_requested") is None
        assert auto.await_reacquire is True
        assert session.stand_status() == "not_requested"

    # Once the bracelet disappears (stand_input not ready & no walking target), await_reacquire clears.
    t_gap = 104.5
    st_gap = replace(state, basic_at=t_gap, motion_at=t_gap)
    session._state = st_gap
    auto.stand_input = {"ready": False, "reason": "stand_tag_stale", "pair_at": None}
    assert auto.stand_step(t_gap, st_gap, session, target_ok=False, pair_at=None, active=False) is False
    assert auto.step(t_gap, target_ok=False, pair_at=None, active=False, robot_ready=False,
                     prepare_blocker="robot_not_available", mode=0, assist_status="not_requested") is None
    assert auto.await_reacquire is False
    assert auto.reason == "waiting_tag"

    # Next fresh bracelet appearance for 1.0s cleanly requests automatic stand.
    for t in (105.0, 105.2, 105.5, 105.8, 106.05):
        st_new = replace(state, basic_at=t, motion_at=t)
        session._state = st_new
        auto.stand_input = {"ready": True, "reason": "stand_tag_recognized", "pair_at": t}
        assert auto.stand_step(t, st_new, session, target_ok=True, pair_at=t, active=False) is True
    assert session.stand_status() == "queued"
    assert auto.phase == "standing"


def test_manual_lie_down_when_bracelet_already_gone_recovers_after_cooldown(tmp_path):
    """Reproduce the 2026-11-20 17:47:17 incident: lying down while waiting_target must not lock."""
    auto = AutoFollow({"enabled": True, "exclusive_control": True}, tmp_path / "stop.json")
    state = replace(ready(100.0), mode=0, motion=4, gait=0x1003, vx=0.0, vy=0.0, wz=0.0)
    run_stop_transition(auto, state, 100.0)
    assert auto.inhibited is False
    assert auto.await_reacquire is True
    auto.stand_input = {"ready": False, "reason": "stand_tag_stale", "pair_at": None}
    # During cooldown (< 101.5) still waiting
    auto.step(101.0, target_ok=False, pair_at=None, active=False, robot_ready=False,
              prepare_blocker="robot_not_available", mode=0, assist_status="not_requested")
    assert auto.await_reacquire is True
    # After cooldown (>= 101.5) with no bracelet present, automatically returns to waiting_tag
    auto.step(101.6, target_ok=False, pair_at=None, active=False, robot_ready=False,
              prepare_blocker="robot_not_available", mode=0, assist_status="not_requested")
    assert auto.await_reacquire is False
    assert auto.inhibited is False
    assert auto.reason == "waiting_tag"


@pytest.mark.parametrize("bad", [
    {"hes": 1, "motion": 4},
    {"motion": 2},
    {"motion": 3},
    {"connected": False, "motion": 4},
    {"error": "disconnect", "motion": 4},
    {"charge": 1, "motion": 4},
    {"sleep": 1, "motion": 4},
    {"mode": 1, "motion": 4},
])
def test_safety_or_abnormal_posture_during_follow_still_locks(tmp_path, bad):
    stop_path = tmp_path / "stop.json"
    auto = AutoFollow({"enabled": True, "exclusive_control": True}, stop_path)
    auto._save()
    state = replace(ready(100.0), **{"mode": 0, "gait": 0x1003, **bad})
    run_stop_transition(auto, state, 100.0)
    assert auto.inhibited is True
    assert json.loads(stop_path.read_text())["inhibited"] is True
