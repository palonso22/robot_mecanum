"""Tests for sar_mission.mission: the decisions, with a fake planner."""
from sar_mission.inspection import InspectionPose
from sar_mission.mission import (DONE, INSPECTING, MAPPING, RETURNING, SEARCHING, Mission,
                                 MissionConfig, go_home_reason)
from sar_mission.search import SearchPose


def red(i, xy, views=((0.0, 0.0),)):
    return {"kind": "red", "id": i, "xy": xy, "viewpoints": list(views), "detections": 6}


def planner(drives=None):
    """plan(target) -> a pose at the target, `drives[id]` metres away (default 1)."""
    drives = drives or {}

    def plan(t):
        d = drives.get(t.key[1], 1.0)
        return None if d is None else InspectionPose(t.xy[0] - 1, t.xy[1], 0.0, 1.0, d)
    return plan


def test_far_candidate_waits_while_mapping():
    m = Mission(MissionConfig(near_drive=2.0))
    m.update_targets([red(1, (2, 0))])
    assert m.step(0.0, planner({1: 5.0})) is None and m.state == MAPPING


def test_near_candidate_is_inspected_during_mapping_then_mapping_resumes():
    m = Mission(MissionConfig(look_s=1.0, near_drive=2.0))
    m.update_targets([red(1, (2, 0)), red(2, (9, 0))])
    a = m.step(0.0, planner({1: 1.0, 2: 6.0}))
    assert a.kind == "goto" and a.target.key == ("red", 1) and m.state == INSPECTING
    m.arrived(True, 1.0)
    m.update_targets([red(2, (9, 0))])                    # 1 confirmed by the look
    a = m.step(2.5, planner({2: 6.0}))
    assert a.kind == "resume" and m.state == MAPPING      # 2 is too far: later
    m.mapping_done()
    a = m.step(3.0, planner({2: 6.0}))
    assert a.kind == "goto" and a.target.key == ("red", 2)


def test_no_pose_while_mapping_is_not_given_up():
    m = Mission()
    m.update_targets([red(1, (2, 0))])
    assert m.step(0.0, planner({1: None})) is None
    assert m.targets[("red", 1)].status == "open"


def test_no_targets_means_return():
    m = Mission()
    m.mapping_done()
    a = m.step(0.0, planner())
    assert a.kind == "return" and m.state == RETURNING
    m.arrived(True, 1.0)
    assert m.state == DONE


def test_nearest_target_first():
    m = Mission()
    m.update_targets([red(1, (5, 0)), red(2, (1, 0))])
    m.mapping_done()
    a = m.step(0.0, planner({1: 4.0, 2: 0.5}))
    assert a.kind == "goto" and a.target.key == ("red", 2)


def test_confirmed_after_the_look_is_settled():
    m = Mission(MissionConfig(look_s=2.0))
    m.update_targets([red(1, (2, 0))])
    m.mapping_done()
    assert m.step(0.0, planner()).kind == "goto"
    m.arrived(True, 5.0)
    assert m.step(6.0, planner()) is None                # looking
    m.update_targets([])                                  # perception confirmed it
    a = m.step(7.5, planner())
    assert a.kind == "return" and m.counts()["settled"] == 1


def test_still_unconfirmed_gets_another_view_then_given_up():
    m = Mission(MissionConfig(look_s=1.0, max_attempts=2))
    m.update_targets([red(1, (2, 0))])
    m.mapping_done()
    m.step(0.0, planner())
    m.arrived(True, 1.0)
    a = m.step(2.5, planner())                            # look over, still listed
    assert a.kind == "goto" and a.target.attempts == 1
    m.arrived(True, 3.0)
    a = m.step(4.5, planner())
    assert a.kind == "return" and m.counts()["given up"] == 1


def test_settled_on_the_way_cancels_the_drive():
    m = Mission()
    m.update_targets([red(1, (2, 0)), red(2, (4, 0))])
    m.mapping_done()
    assert m.step(0.0, planner({1: 1.0, 2: 3.0})).target.key == ("red", 1)
    m.update_targets([red(2, (4, 0))])                    # 1 confirmed while driving
    a = m.step(1.0, planner({1: 1.0, 2: 3.0}))
    assert a.kind == "cancel"
    a = m.step(2.0, planner({1: 1.0, 2: 3.0}))
    assert a.kind == "goto" and a.target.key == ("red", 2)


def test_failed_drive_counts_as_an_attempt():
    m = Mission(MissionConfig(max_attempts=2))
    m.update_targets([red(1, (2, 0))])
    m.mapping_done()
    m.step(0.0, planner())
    m.arrived(False, 1.0)
    assert m.targets[("red", 1)].attempts == 1 and m.state == INSPECTING


def test_no_pose_gives_up():
    m = Mission(MissionConfig(max_attempts=2))
    m.update_targets([red(1, (2, 0))])
    m.mapping_done()
    a = m.step(0.0, planner({1: None}))
    assert a.kind == "return" and m.counts()["given up"] == 1


def test_tried_poses_are_remembered():
    m = Mission(MissionConfig(look_s=1.0, max_attempts=2))
    m.update_targets([red(1, (2, 0))])
    m.mapping_done()
    m.step(0.0, planner())
    m.arrived(True, 1.0)
    m.step(2.5, planner())
    assert m.targets[("red", 1)].tried == [(1, 0), (1, 0)]   # each goto recorded


def searcher(poses):
    """search() -> the next pose of the list, then None."""
    it = iter(poses)
    return lambda: next(it, None)


def test_search_after_inspections_then_return():
    m = Mission(MissionConfig(search_look_s=1.0))
    m.mapping_done()
    search = searcher([SearchPose(1.0, 2.0, 0.5, 1.2, 3.0)])
    a = m.step(0.0, planner(), search)
    assert a.kind == "goto" and m.state == SEARCHING and a.target.key == ("search", 1)
    assert m.step(1.0, planner(), search) is None          # driving
    m.arrived(True, 2.0)
    assert m.step(2.5, planner(), search) is None          # looking
    a = m.step(3.5, planner(), search)
    assert a.kind == "return" and m.search_poses == [(1.0, 2.0)]


def test_candidate_found_while_searching_is_inspected_first():
    m = Mission(MissionConfig(search_look_s=1.0))
    m.mapping_done()
    search = searcher([SearchPose(1.0, 2.0, 0.5, 1.2, 3.0), SearchPose(3.0, 2.0, 0.0, 1.0, 2.0)])
    m.step(0.0, planner(), search)
    m.arrived(True, 1.0)
    m.update_targets([red(4, (1.5, 2.5))])                # seen from the search pose
    a = m.step(2.5, planner(), search)
    assert a.kind == "goto" and a.target.key == ("red", 4) and m.state == INSPECTING


def test_unreachable_search_pose_moves_on():
    m = Mission()
    m.mapping_done()
    search = searcher([SearchPose(1.0, 2.0, 0.5, 1.2, 3.0), SearchPose(3.0, 2.0, 0.0, 1.0, 2.0)])
    m.step(0.0, planner(), search)
    m.arrived(False, 1.0)
    a = m.step(1.5, planner(), search)
    assert a.kind == "goto" and a.target.key == ("search", 2)


def test_no_search_function_returns_as_before():
    m = Mission()
    m.mapping_done()
    assert m.step(0.0, planner()).kind == "return"


def test_go_home_when_the_expected_victims_are_found():
    cfg = MissionConfig(expected_victims=3, time_limit_s=0)
    assert go_home_reason(cfg, 50, 4.0, 2) is None
    assert "3 expected victims" in go_home_reason(cfg, 50, 4.0, 3)
    assert go_home_reason(MissionConfig(time_limit_s=0), 50, 4.0, 9) is None   # unknown: go on


def test_go_home_when_time_runs_out():
    # 600 s limit, 4 m home at 0.2 m/s: 1.5 x 20 s + 20 s = 50 s needed.
    cfg = MissionConfig(time_limit_s=600)
    assert go_home_reason(cfg, 549, 4.0, 0) is None
    assert "the drive home (4.0 m) needs ~50 s" in go_home_reason(cfg, 550, 4.0, 0)
    assert go_home_reason(cfg, 530, 8.0, 0) is not None   # farther from home: leaves earlier
    assert go_home_reason(cfg, 700, 0.0, 0).startswith("time: 0 s left")
    assert go_home_reason(MissionConfig(time_limit_s=0), 10000, 4.0, 0) is None
