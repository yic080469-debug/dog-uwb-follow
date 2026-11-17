import math
import tempfile
from pathlib import Path

from m20_follow.approach_turn import turn_plan
from m20_follow.auto_follow import AutoFollow
from m20_follow.side_search import SideSearch
from m20_follow.tracking_continuity import TrackingContinuity


def context(at, az=0.0, rear=3.0, front=2.0):
    return {"phase": "front", "pair_at": at, "A_distance_m": rear,
            "B_distance_m": front, "B_azimuth_deg": az,
            "B_elevation_deg": 0.0}


def anchor(at, distance=2.0, age=10.0, az=0.0):
    return {"configured_anchor_id": 5435, "anchor_id": 5435,
            "tag_id": 5435, "reader_alive": True, "reader_error": None,
            "reject_reason": None, "reacquire_remaining": 0,
            "data_age_ms": age, "raw_age_ms": age,
            "reference_adjusted": {"range_valid": True,
                "distance_m": distance, "azimuth_deg": az,
                "elevation_deg": 0.0}}


assert turn_plan(90)["planned_angle_deg"] == 45.0
assert turn_plan(90)["yaw_fraction"] == .6

s = SideSearch()
for at in (100.0, 100.1, 100.21):
    assert not s.step(at, 0.0, context(at, 40.0), None)[0]
assert s.step(100.3, 0.0, context(100.3, 50.0), None)[1] == .5
lost = {"phase": "unavailable", "pair_at": None, "A_distance_m": None,
        "B_distance_m": None}
assert s.step(100.4, math.radians(46), lost,
              "test_front_rear_unavailable")[1] == .5
assert s.step(101.0, math.radians(90), lost,
              "test_front_rear_unavailable")[1] == .5
assert s.step(112.4, math.radians(180), lost,
              "test_front_rear_unavailable")[2] == "test_side_search_limit"

continuity = TrackingContinuity()
first = {"phase": "front", "pair_at": 100.0, "A_distance_m": 3.0,
         "B_distance_m": 2.0}
continuity.apply(100.0, True, None, None, first, 0.0, 2.0, 0.0,
                 {"B": anchor(100.0)})
settling = {"phase": "front_candidate", "pair_at": 100.1,
            "A_distance_m": 3.0, "B_distance_m": 2.0}
reason, degraded = continuity.apply(
    100.1, True, None, "test_front_rear_settling", settling,
    0.0, 2.0, 0.0, {"B": anchor(100.1)})
assert reason is None and degraded["degraded"] and degraded["phase"] == "front_single"

path = Path(tempfile.mkdtemp()) / "stop.json"
auto = AutoFollow({"enabled": True, "exclusive_control": True}, path)
auto.release_for_manual(0.0)
assert not auto.inhibited
assert auto.step(1.0, target_ok=False, pair_at=None, active=False,
                  robot_ready=False, prepare_blocker=None, mode=0,
                  assist_status="none") is None
print("candidate smoke checks passed")
