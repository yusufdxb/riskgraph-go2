"""Preflight verdict logic and the evidence report's PASS rules."""
import copy
import json
import os
import time

import pytest

from riskgraph_nav.paths import resolve
from riskgraph_nav.preflight import (
    FAIL, GLOBAL_COSTMAP, LOC_NODE, LIVE_PKGS, NAV_NODES, REQUIRED_PKGS, RG_NODES, SINK,
    Config, evaluate, verdict)
from riskgraph_nav.report import criteria

R = resolve()


@pytest.mark.parametrize('target,keep', [(89, True), (77, False), (None, True)])
def test_process_checks_keep_current_or_unknown_dds_domain(monkeypatch, target, keep):
    from types import SimpleNamespace
    from riskgraph_nav import preflight
    monkeypatch.setenv('ROS_DOMAIN_ID', '89')
    monkeypatch.setattr(preflight, '_process_ros_domain', lambda pid: target, raising=False)
    monkeypatch.setattr(preflight.subprocess, 'run', lambda *a, **kw: SimpleNamespace(
        stdout='PID COMMAND\n999991 ros2 bag play fixture\n999992 riskgraph_live_trial\n'))
    found = preflight.processes(ignore_other_domains=True)
    assert bool(found['bag_play']) is keep
    assert bool(found['trial_runner']) is keep


def test_live_process_check_remains_host_wide(monkeypatch):
    from types import SimpleNamespace
    from riskgraph_nav import preflight
    monkeypatch.setenv('ROS_DOMAIN_ID', '89')
    monkeypatch.setattr(preflight, '_process_ros_domain', lambda pid: 77)
    monkeypatch.setattr(preflight.subprocess, 'run', lambda *a, **kw: SimpleNamespace(
        stdout='PID COMMAND\n999991 ros2 bag play fixture\n'))
    assert preflight.processes()['bag_play']


@pytest.mark.parametrize('env,want', [
    (b'ROS_DOMAIN_ID=89\0UNRELATED=value\0', 89),
    (b'UNRELATED=value\0', 0),
    (b'ROS_DOMAIN_ID=bad\0', None),
    (b'ROS_DOMAIN_ID=\0', None),
])
def test_process_domain_reads_only_domain_value(monkeypatch, env, want):
    import io
    from riskgraph_nav import preflight
    monkeypatch.setattr('builtins.open', lambda *a, **kw: io.BytesIO(env))
    assert preflight._process_ros_domain('123') == want


def test_process_domain_unreadable_is_unknown(monkeypatch):
    from riskgraph_nav import preflight

    def denied(*a, **kw):
        raise PermissionError('not readable')

    monkeypatch.setattr('builtins.open', denied)
    assert preflight._process_ros_domain('123') is None


def stage_evidence(stage, rehearsal=False):
    return {"schema": 1, "stage": stage, "verdict": "PASS", "rehearsal": rehearsal,
            "git_sha": "abc", "t_wall": 101.0, "checks": [{"ok": True}]}


def good_facts():
    return {
        "git": {"sha": "abc", "branch": "main", "dirty": False, "porcelain": "", "head_commit_time": 1789000000},
        "env": {"ROS_DISTRO": "humble", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "ROS_DOMAIN_ID": "0",
                "ROS_LOCALHOST_ONLY": None},
        "net": {"uri_ifaces": ["enP8p1s0"], "iface_up": True},
        "clock": {"now": time.time(), "head_commit_time": 1789000000},
        "packages": {p: True for p in REQUIRED_PKGS + LIVE_PKGS},
        "disk": {"free_gb": 50.0}, "processes": {"bag_play": [], "trial_runner": []},
        "clock_publishers": [], "use_sim_time": {n: False for n in RG_NODES}, "duplicate_nodes": [],
        "odom": {"type": "nav_msgs/msg/Odometry", "rate_hz": 150.0, "frame": "odom", "child": "base_link"},
        "sportmodestate": {"rate_hz": 295.0}, "sport_response_publishers": ["/robot"],
        "localization": {"localization_valid": True, "anchored": True, "map_id": R.map_id, "speed_mps": 0.0,
                         "state": "OK"},
        "tf": {"map_base_ok": True, "odom_base_age_s": 0.02},
        "tf_publishers": [LOC_NODE], "tf_static_publishers": [LOC_NODE],
        "lifecycle": {n: "active" for n in NAV_NODES},
        "actions": {"compute_path_to_pose": True, "follow_path": True},
        "nav_cmd_vel_publishers": ["/velocity_smoother"],
        "risk_costmap_subscribers": [GLOBAL_COSTMAP],
        "velocity_smoother_params": {"max_velocity": [0.2, 0.0, 0.4], "min_velocity": [0.0, 0.0, -0.4]},
        "sink_params": {"mode": "armed", "max_vx": 0.25, "max_wz": 0.5},
        "riskgraph_nodes": list(RG_NODES),
        "riskgraph_status": {"db_path": R.store_path, "stamp": time.time(), "schema_version": 2,
                             "map_id": R.map_id, "evidence_class": "live", "health": [], "grid_state": "OK",
                             "grid_stats": {"out_of_range_cells": 0}},
        "riskgraph_store_paths": {n: R.store_path for n in RG_NODES},
        "riskgraph_motion_topics": {n: [] for n in RG_NODES},
        "cmd_vel_publishers": [], "foreign_sinks": [], "nav_cmd_vel_subscribers": [SINK],
        "sport_request_publishers": ["/stock_a", SINK], "twist_mux_nodes": [],
        "sink": {"present": True, "fresh": True, "mode": "armed", "api_id": 1003, "reason": "DEADMAN"},
        "sink_evidence": {s: stage_evidence(s) for s in ("S0", "S1", "S2")},
    }


def cfg(**kw):
    c = Config(mode="live", riskgraph="expect-running", store_path=R.store_path, map_id=R.map_id,
               sink_session="/session", sport_baseline=["/stock_a"],
               sport_baseline_path="/session/sport_baseline.json",
               sport_baseline_record={"publishers": ["/stock_a"], "git_sha": "abc",
                                      "rehearsal": False, "t_wall": 100.0})
    for k, v in kw.items():
        setattr(c, k, v)
    return c


def test_good_facts_are_go():
    checks = evaluate(good_facts(), cfg())
    fails = [c for c in checks if c.result == FAIL]
    assert fails == [] and verdict(checks) == "GO"


@pytest.mark.parametrize("field", ["max_vx", "max_wz"])
def test_unavailable_sink_limit_fails_closed(field):
    f = good_facts()
    f["sink_params"][field] = None
    checks = {c.id: c.result for c in evaluate(f, cfg())}
    assert checks["P25"] == FAIL


def test_unknown_head_cannot_validate_stage_evidence():
    f = good_facts()
    f["git"]["sha"] = ""
    for stage in f["sink_evidence"].values():
        stage["git_sha"] = ""
    checks = {c.id: c.result for c in evaluate(f, cfg())}
    assert checks["P01"] == FAIL
    assert checks["P37"] == FAIL


@pytest.mark.parametrize("mutate", [
    lambda ev: ev.update(schema=99),
    lambda ev: ev.update(checks=[]),
    lambda ev: ev.update(checks=[{"ok": False}]),
    lambda ev: ev.update(stage="S2"),
])
def test_stage_pass_claim_requires_valid_record(mutate):
    f = good_facts()
    mutate(f["sink_evidence"]["S0"])
    checks = {c.id: c.result for c in evaluate(f, cfg())}
    assert checks["P37"] == FAIL


@pytest.mark.parametrize("change", [
    {"git_sha": "old"}, {"rehearsal": True}, {"rehearsal": None},
    {"t_wall": 102.0}, {"publishers": "/stock_a"},
])
def test_live_baseline_requires_matching_metadata(change):
    c = cfg()
    c.sport_baseline_record.update(change)
    checks = {v.id: v.result for v in evaluate(good_facts(), c)}
    assert checks["P33"] == FAIL


def test_live_baseline_belongs_to_selected_session():
    c = cfg(sport_baseline_path="/other-session/sport_baseline.json")
    checks = {v.id: v.result for v in evaluate(good_facts(), c)}
    assert checks["P33"] == FAIL


def test_live_baseline_cannot_be_a_bare_allowlist():
    c = cfg(sport_baseline_record=None)
    checks = {v.id: v.result for v in evaluate(good_facts(), c)}
    assert checks["P33"] == FAIL


def test_malformed_baseline_is_no_go_instead_of_crashing(tmp_path):
    import argparse
    from riskgraph_nav.preflight import add_common_args, build_config
    (tmp_path / "sport_baseline.json").write_text("{broken")
    parser = argparse.ArgumentParser()
    add_common_args(parser)
    c = build_config(parser.parse_args(["--sink-session", str(tmp_path)]))
    checks = {v.id: v.result for v in evaluate(good_facts(), c)}
    assert checks["P33"] == FAIL


def test_sink_evidence_reader_preserves_checks_and_timestamp(tmp_path):
    from riskgraph_nav.preflight import read_sink_stage_evidence
    ev = stage_evidence("S0")
    (tmp_path / "stage_S0.json").write_text(json.dumps(ev))
    assert read_sink_stage_evidence(str(tmp_path))["S0"] == ev


@pytest.fixture
def trial_observer(monkeypatch):
    """Exercise the actual observer methods without requiring ROS middleware."""
    import importlib.util
    import sys
    from pathlib import Path
    from types import ModuleType, SimpleNamespace
    goal_status = SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_ABORTED=6, STATUS_CANCELED=5,
                                  STATUS_UNKNOWN=0)
    modules = {
        "action_msgs.msg": {"GoalStatus": goal_status},
        "geometry_msgs.msg": {"PoseStamped": object, "Twist": object},
        "nav_msgs.msg": {"OccupancyGrid": object, "Path": object},
        "std_msgs.msg": {"String": object},
        "riskgraph_msgs.msg": {"RiskEvent": object, "RiskFactor": object},
        "riskgraph_nav.ros_graph": {"LATCHED": object(), "SENSOR": object(), "GraphProbe": object},
    }
    for name, attrs in modules.items():
        mod = ModuleType(name)
        mod.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, mod)
    path = Path(__file__).resolve().parents[1] / "riskgraph_nav" / "ros_interface.py"
    spec = importlib.util.spec_from_file_location("riskgraph_nav._observer_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ros = object.__new__(module.TrialRos)
    from riskgraph_nav.preflight import motion_sources_from_facts
    ros.approved_motion_sources = motion_sources_from_facts(good_facts())
    ros.motion_sources = lambda: copy.deepcopy(ros.approved_motion_sources)
    ros.probe = SimpleNamespace(duplicate_nodes=lambda: [])
    ros.loc_status = {"state": "OK", "localization_valid": True, "odom_age_s": 0.0}
    ros.loc_status_t = time.time()
    ros.rg_status = {"map_id": R.map_id, "health": [], "grid_stats": {}}
    ros.rg_status_t = time.time()
    ros.r = SimpleNamespace(map_id=R.map_id)
    ros.stationary = lambda: True
    ros.sink_summary = lambda: {"seen": True, "age_s": 0.0, "mode": "armed", "reason": "MOVE"}
    ros._sink_counts = {"rejects": 0}
    ros._next_motion_source_check = 0.0
    return module, ros


def test_new_publisher_between_preflight_and_goal_is_rejected(trial_observer):
    _, ros = trial_observer
    assert ros.preexec_problems() == []
    changed = copy.deepcopy(ros.approved_motion_sources)
    changed["/nav/cmd_vel"].append("/rogue")
    ros.motion_sources = lambda: changed
    assert any("MOTION_SOURCE_CHANGED" in p for p in ros.preexec_problems())


def test_duplicate_node_after_preflight_is_rejected(trial_observer):
    _, ros = trial_observer
    ros.probe.duplicate_nodes = lambda: ["/velocity_smoother"]
    assert any("MOTION_SOURCE_CHANGED" in p for p in ros.preexec_problems())


def test_motion_queries_run_even_outside_wall_clock_modulo_window(trial_observer, monkeypatch):
    module, ros = trial_observer
    # At .15 seconds the previous int(wall_time * 10) % 10 gate never ran.
    wall = ros.loc_status_t + 0.15
    ros.loc_status_t = ros.rg_status_t = wall
    monkeypatch.setattr(module.time, "time", lambda: wall)
    monkeypatch.setattr(module.time, "monotonic", lambda: 10.15)
    changed = copy.deepcopy(ros.approved_motion_sources)
    changed["/api/sport/request"].append("/rogue")
    ros.motion_sources = lambda: changed
    assert ros.live_abort_condition(ros.approved_motion_sources).startswith("MOTION_SOURCE_CHANGED")


def test_brief_sink_reject_remains_an_abort_after_next_move_trace(trial_observer):
    _, ros = trial_observer
    ros._sink_counts["rejects"] = 1
    assert ros.live_abort_condition(ros.approved_motion_sources).startswith("SINK_REJECT")


@pytest.mark.parametrize("mutate,check_id", [
    (lambda f: f["git"].update(dirty=True), "P01"),
    (lambda f: f["env"].update(RMW_IMPLEMENTATION="rmw_fastrtps_cpp"), "P04"),
    (lambda f: f["net"].update(uri_ifaces=["enp0s31f6"]), "P06"),
    (lambda f: f["clock"].update(now=100.0), "P07"),
    (lambda f: f["packages"].update(nav2_planner=False), "P08"),
    (lambda f: f["disk"].update(free_gb=0.5), "P09"),
    (lambda f: f["processes"].update(bag_play=["123 ros2 bag play x"]), "P10"),
    (lambda f: f.update(clock_publishers=["/player"]), "P10"),
    (lambda f: f["use_sim_time"].update({"/riskgraph_memory": True}), "P11"),
    (lambda f: f.update(duplicate_nodes=["/riskgraph_memory"]), "P12"),
    (lambda f: f["odom"].update(rate_hz=0.0), "P14"),
    (lambda f: f["localization"].update(localization_valid=False), "P17"),
    (lambda f: f["localization"].update(map_id="other-map"), "P18"),
    (lambda f: f["tf"].update(map_base_ok=False), "P19"),
    (lambda f: f.update(tf_publishers=[LOC_NODE, "/odom_broadcaster"]), "P20"),
    (lambda f: f["lifecycle"].update({"/planner_server": "inactive"}), "P21"),
    (lambda f: f["actions"].update(follow_path=False), "P22"),
    (lambda f: f.update(nav_cmd_vel_publishers=["/velocity_smoother", "/teleop"]), "P23"),
    (lambda f: f.update(risk_costmap_subscribers=[]), "P24"),
    (lambda f: f["velocity_smoother_params"].update(max_velocity=[0.3, 0.0, 0.4]), "P25"),
    (lambda f: f["riskgraph_store_paths"].update({"/riskgraph_planner": "/tmp/other.sqlite"}), "P27"),
    (lambda f: f["riskgraph_status"].update(map_id="stale-map"), "P28"),
    (lambda f: f["riskgraph_status"].update(evidence_class="replay"), "P28"),
    (lambda f: f["riskgraph_motion_topics"].update({"/riskgraph_memory": ["/cmd_vel"]}), "P30"),
    (lambda f: f.update(cmd_vel_publishers=["/rogue"]), "P31"),
    (lambda f: f.update(foreign_sinks=["/helix_go2_sport_sink"]), "P31"),
    (lambda f: f.update(nav_cmd_vel_subscribers=[]), "P32"),
    (lambda f: f.update(sport_request_publishers=["/stock_a", SINK, "/new_thing"]), "P33"),
    (lambda f: f.update(twist_mux_nodes=["/twist_mux"]), "P34"),
    (lambda f: f["sink"].update(fresh=False), "P35"),
    (lambda f: f["sink"].update(api_id=1008, reason="MOVE"), "P35"),
    (lambda f: f.update(sink={"present": False}), "P35"),
    (lambda f: f["sink_params"].update(mode="dry_run"), "P36"),
    (lambda f: f["sink_evidence"].update(S2=None), "P37"),
    (lambda f: f["sink_evidence"].update(S1={"verdict": "FAIL", "rehearsal": False, "git_sha": "abc"}), "P37"),
    (lambda f: f["sink_evidence"].update(S0={"verdict": "PASS", "rehearsal": True, "git_sha": "abc"}), "P37"),
    (lambda f: f["sink_evidence"].update(S1={"verdict": "PASS", "rehearsal": False, "git_sha": "old"}), "P37"),
    (lambda f: f["localization"].update(speed_mps=0.3), "P38"),
])
def test_each_blocking_condition_is_no_go(mutate, check_id):
    f = copy.deepcopy(good_facts())
    mutate(f)
    checks = evaluate(f, cfg())
    failed = {c.id for c in checks if c.result == FAIL}
    assert check_id in failed
    assert verdict(checks) == "NO-GO"


def test_missing_sport_baseline_is_no_go_live_but_info_in_rehearsal():
    assert "P33" in {c.id for c in evaluate(good_facts(), cfg(sport_baseline=None)) if c.result == FAIL}
    f = good_facts()
    f["riskgraph_status"]["evidence_class"] = "rehearsal"
    f["sink_evidence"] = {s: stage_evidence(s, True) for s in ("S0", "S1", "S2")}
    checks = evaluate(f, cfg(mode="rehearsal", sport_baseline=None))
    assert verdict(checks) == "GO"


def test_expect_absent_rejects_running_riskgraph_and_foreign_db():
    f = good_facts()
    f["db"] = {"exists": True, "map_id": R.map_id, "evidence_class": "live", "dir_writable": True}
    assert verdict(evaluate(f, cfg(riskgraph="expect-absent"))) == "NO-GO"  # nodes still running
    f["riskgraph_nodes"] = []
    assert verdict(evaluate(f, cfg(riskgraph="expect-absent"))) == "GO"
    f["db"]["map_id"] = "other"
    assert "P27" in {c.id for c in evaluate(f, cfg(riskgraph="expect-absent")) if c.result == FAIL}


def test_paths_are_absolute_and_keyed_by_map_id(tmp_path):
    r = resolve(db_root=str(tmp_path), db_tag="t1")
    assert os.path.isabs(r.store_path)
    assert r.store_path == str(tmp_path / r.map_id / "t1.sqlite")
    with pytest.raises(ValueError):
        resolve(db_tag="../escape")


def _results(ok=True):
    return {"status": "COMPLETED", "preflight_verdict": "GO", "operator_attested": True,
            "bag": {"ok": True, "message_count": 1000}, "trials": {
        "A_baseline": {"plan": {"side": "left"}, "execution": {"succeeded": True, "sink": {"rejects": 0},
                                                              "motion_sources_unchanged": True,
                                                              "post": {"stationary_after": True}}},
        "B_inject": {"row_ok": True, "position_error_m": 0.0, "db_path": "/db", "incidents_before": 0,
                     "incidents_after": 1, "nav2_received": True},
        "C_risk_aware": {"plan": {"side": "right"}, "comparison": {"risk_reduced": True, "pass": True},
                         "execution": {"succeeded": True, "executed_side": "right" if ok else "left",
                                       "motion_sources_unchanged": True,
                                       "sink": {"rejects": 0},
                                       "post": {"stationary_after": True}},
                         "executed_comparison": {"risk_reduced": True}},
        "D_restart": {"instance_before": "a", "instance_after": "b", "incidents_before": 1,
                      "incidents_after": 1, "db_path_after": "/db", "pass": True},
        "E_fallback": {"pass": True}}}


def _bundle(tmp_path):
    for f in ("manifest.json", "preflight.json", "db/riskgraph_after.sqlite", "logs/runner.log"):
        p = tmp_path / f
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("x")
    (tmp_path / "bag").mkdir()


def test_report_all_criteria_pass(tmp_path):
    _bundle(tmp_path)
    crit = criteria(_results(), {"db_path": "/db"}, str(tmp_path))
    assert all(c["pass"] for c in crit), [c for c in crit if not c["pass"]]
    assert len(crit) == 14


def test_report_fails_when_robot_did_not_take_the_planned_corridor(tmp_path):
    _bundle(tmp_path)
    crit = {c["id"]: c["pass"] for c in criteria(_results(ok=False), {"db_path": "/db"}, str(tmp_path))}
    assert crit["8"] is False


def test_report_fails_when_robot_did_not_stop(tmp_path):
    _bundle(tmp_path)
    r = _results()
    r["trials"]["A_baseline"]["execution"]["post"]["stationary_after"] = False
    crit = {c["id"]: c["pass"] for c in criteria(r, {"db_path": "/db"}, str(tmp_path))}
    assert crit["2"] is False


@pytest.mark.parametrize("verified", [None, False])
def test_report_requires_motion_authority_evidence_for_each_execution(tmp_path, verified):
    _bundle(tmp_path)
    r = _results()
    r["trials"]["C_risk_aware"]["execution"]["motion_sources_unchanged"] = verified
    crit = {c["id"]: c["pass"] for c in criteria(r, {"db_path": "/db"}, str(tmp_path))}
    assert crit["11"] is False


def test_report_marks_prefixed_motion_abort_as_authority_failure(tmp_path):
    _bundle(tmp_path)
    r = _results()
    r["abort_reason"] = "A_baseline: MOTION_SOURCE_CHANGED: rogue publisher"
    crit = {c["id"]: c["pass"] for c in criteria(r, {"db_path": "/db"}, str(tmp_path))}
    assert crit["11"] is False


def test_report_fails_when_bag_recorder_died(tmp_path):
    _bundle(tmp_path)
    r = _results()
    r["bag"] = {"ok": False, "died_before_stop": True}
    crit = {c["id"]: c["pass"] for c in criteria(r, {"db_path": "/db"}, str(tmp_path))}
    assert crit["13"] is False


def test_report_fails_without_bag(tmp_path):
    crit = {c["id"]: c["pass"] for c in criteria(_results(), {"db_path": "/db"}, str(tmp_path))}
    assert crit["13"] is False


def test_hardware_pass_is_impossible_for_rehearsal(tmp_path):
    from riskgraph_nav.report import build_report

    class _Ros:
        class r:
            exp = R.experiment

        def current_field(self):
            from riskgraph_core.risk_field import RiskField
            return RiskField.from_events([], R.experiment.risk_params, now=0)
    _bundle(tmp_path)
    info = None
    rep = build_report(str(tmp_path), {"evidence_class": "rehearsal", "db_path": "/db", "label": "REHEARSAL"},
                       _results(), _Ros(), info)
    assert rep["machine_pass"] is True and rep["hardware_pass"] is False
    s = json.load(open(tmp_path / "summary.json"))
    assert s["hardware_pass"] is False
    rep2 = build_report(str(tmp_path), {"evidence_class": "hardware", "db_path": "/db", "label": "HW"},
                        dict(_results(), operator_attested=False), _Ros(), info)
    assert rep2["hardware_pass"] is False
    rep3 = build_report(str(tmp_path), {"evidence_class": "hardware", "db_path": "/db", "label": "HW"},
                        _results(), _Ros(), info)
    assert rep3["hardware_pass"] is True


def test_report_fails_when_the_sink_rejected_a_command(tmp_path):
    r = _results()
    _bundle(tmp_path)
    r["trials"]["C_risk_aware"]["execution"]["sink"]["rejects"] = 1
    c = {x["id"]: x["pass"] for x in criteria(r, {"db_path": "/db"}, str(tmp_path))}
    assert c["12"] is False
