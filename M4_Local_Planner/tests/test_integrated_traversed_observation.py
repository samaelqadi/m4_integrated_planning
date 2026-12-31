import math
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
import pytest

from local_planner.contracts import Mode, Pose
from local_planner.scenarios import M4_DRAWING_GEOMETRY

pytest.importorskip("integration.stack")
from scripts import integrated_mission_smoke
from scripts.integrated_mission_smoke import _traversed_observation_poses


def test_observation_snapshot_hides_unobserved_height_and_occupancy():
    @dataclass
    class World:
        occupancy: np.ndarray
        elevation_m: np.ndarray
        airspace: None = None

    true_heights = np.array([[0., .75], [.125, 2.]])
    true_grid = np.array([[0, 0], [0, 1]])
    mask = np.array([[True, False], [True, False]])
    floor = SimpleNamespace(mask=mask, observed=lambda: np.where(mask, true_grid, -1))

    observed = integrated_mission_smoke._observed_world_snapshot(
        World(true_grid, true_heights), floor, None)

    np.testing.assert_array_equal(observed.occupancy, [[0, -1], [0, -1]])
    np.testing.assert_array_equal(observed.elevation_m, [[0., np.nan], [.125, np.nan]])
    np.testing.assert_array_equal(true_heights, [[0., .75], [.125, 2.]])


def test_mapping_targets_use_observed_occlusion_and_skip_scanned_views():
    observed = np.zeros((16, 16), dtype=int)
    observed[:, 7] = 1
    observed[:, 10:] = -1
    mode = integrated_mission_smoke.NodeMode.WALK
    poses = {1: (.6, 1., 0., 0., mode), 2: (1.125, 1., 0., 0., mode),
             3: (1.125, 1., 0., math.pi, mode)}
    candidates = integrated_mission_smoke._observed_mapping_viewpoints

    assert candidates(poses, observed, .125, set()) == {2, 3}
    assert candidates(poses, observed, .125, {(1.125, 1.)}) == set()


def test_mixed_observation_removes_consumed_landing_target():
    from scripts.qualify_autonomous_integrated import AutonomousObservation, _environment

    env = _environment(gap=True)
    observer = AutonomousObservation(env,True)
    landing = (2.4375,.8125,0.,0.,integrated_mission_smoke.NodeMode.WALK)
    airborne = (*landing[:2],.625,0.,integrated_mission_smoke.NodeMode.FLY)
    observer.landing = landing
    observer.visited.add((*landing[:2],.25))
    revision = SimpleNamespace(states={12:landing})

    assert observer.targets(env.observed_world(),revision,airborne)=={12}
    assert not observer.targets(env.observed_world(),revision,landing)


def test_mapping_origin_padding_keeps_physical_cells_and_leaves_new_cells_unknown():
    from scripts.qualify_autonomous_integrated import AutonomousObservation, _environment

    env = _environment(gap=True)
    old = env.observed_world()
    padded = AutonomousObservation(env,False,1).publish(old)

    assert old.geometry.cell_to_xy(0,0)==padded.geometry.cell_to_xy(0,1)
    np.testing.assert_array_equal(padded.occupancy[:,1:],old.occupancy)
    np.testing.assert_array_equal(padded.elevation_m[:,1:],old.elevation_m)
    assert np.all(padded.occupancy[:,0]<0)
    assert np.isnan(padded.elevation_m[:,0]).all()
    assert padded.airspace is old.airspace


def test_alignment_retry_requires_observed_gap_and_is_bounded():
    from scripts.qualify_autonomous_integrated import AutonomousObservation, _environment

    env = _environment(gap=True)
    observer = AutonomousObservation(env,False)
    state = (.5625,.6875,0.,0.,integrated_mission_smoke.NodeMode.WALK)
    world = env.observed_world()
    occluded = integrated_mission_smoke.replace(world,occupancy=np.where(world.occupancy>0,-1,world.occupancy),
                                               elevation_m=np.where(world.occupancy>0,np.nan,world.elevation_m))
    assert not observer.retry_alignment(occluded,state)
    assert observer.retry_alignment(world,state)
    assert observer.origin_padding_cells==1
    assert not observer.retry_alignment(world,state)


def test_vectorized_mapping_viewpoints_match_the_sensor_ray_reference():
    rng = np.random.default_rng(433455)
    observed = rng.choice((-1, 0, 1), size=(24, 32), p=(.15, .8, .05))
    mode = integrated_mission_smoke.NodeMode.WALK
    poses = {i: (x, y, 0., .25 * i, mode) for i, (x, y) in enumerate(
        ((.5, .5), (1., 1.), (2., 1.), (3., 1.5), (2., 2.5)))}
    unknown = observed < 0
    opaque_grid = np.where(unknown, 1, observed)
    for offset in (0., .175):
        expected = set()
        for i, pose in poses.items():
            probe = integrated_mission_smoke.Sensor(opaque_grid, .125)
            probe.mask[:] = ~unknown
            for mount in integrated_mission_smoke._sensor_mounts(pose, offset):
                integrated_mission_smoke._panoramic_scan(probe, mount)
            if np.any(probe.mask & unknown):
                expected.add(i)
        actual = integrated_mission_smoke._observed_mapping_viewpoints(
            poses, observed, .125, set(), offset)
        assert actual == expected


def test_resume_changes_graph_profile_without_revealing_additional_cells():
    settings = dict(method="motion_primitive_search", can_stop=True,
                    robot_geometry=M4_DRAWING_GEOMETRY, aligned_ground_graph=True,
                    panoramic_observation=True, mapping_viewpoints=True,
                    localization_limit_m=.025, launch_xy=(.625, 1.5))
    prefix = integrated_mission_smoke.run_full_mission(max_decisions=1, **settings)
    assert prefix["moves"] == 1

    resumed_settings = dict(settings,method="primitive_then_deterministic_sampling")
    resumed = integrated_mission_smoke.run_full_mission(
        max_decisions=0, graph_profile="A", resume_record=prefix,
        measure_python_peak=False, **resumed_settings)

    assert resumed["reused_verified_prefix_moves"] == 1
    assert resumed["verified_prefix_method"] == "motion_primitive_search"
    assert resumed["observation_publications"][0]["graph_revision"] == 1
    assert resumed["observation_publications"][0]["unknown_ground_cells"] == (
        prefix["observation_publications"][-1]["unknown_ground_cells"])
    assert resumed["observation_publications"][0]["unknown_ground_cells"] > 0
    assert resumed["mission_peak_traced_bytes"] is None


def test_interior_observations_use_only_the_audited_prefix():
    start = Pose(0., 0., 0., 0., Mode.WALK)
    partial = Pose(.6, 0., 0., 0., Mode.WALK)

    observations = list(_traversed_observation_poses((start, partial), .2))

    assert [pose[0] for pose in observations] == pytest.approx([.2, .4])
    assert all(pose[1:4] == (0., 0., 0.) for pose in observations)


def test_audited_dispatch_resume_replays_confirmed_views():
    from pathlib import Path
    profile=Path(integrated_mission_smoke._integrated_root)/"config/profiles/real_scale.yaml"
    settings=dict(method="motion_primitive_search",can_stop=True,robot_geometry=M4_DRAWING_GEOMETRY,
                  panoramic_observation=True,mapping_viewpoints=True,scan_traversed_path=True,
                  localization_limit_m=.012,launch_xy=(.625,1.5),graph_profile="I",
                  graph_profile_file=profile,measure_python_peak=False)
    prefix=integrated_mission_smoke.run_full_mission(max_decisions=1,**settings)
    assert prefix["moves"]==1
    resumed=integrated_mission_smoke.run_full_mission(max_decisions=0,resume_record=prefix,
        resume_audited_dispatches=True,**settings)
    assert resumed["reused_verified_prefix_moves"]==1
    assert resumed["reused_verified_prefix_v5_cost"]==pytest.approx(prefix["mission_v5_cost"])
    assert resumed["final_confirmed_pose"]==prefix["final_confirmed_pose"]
    assert resumed["observation_publications"][0]["observed_ground_cells"]==prefix["observation_publications"][-1]["observed_ground_cells"]


def test_graph_publication_failure_reanchors_actual_confirmed_pose(monkeypatch):
    from pathlib import Path
    profile=Path(integrated_mission_smoke._integrated_root)/"config/profiles/real_scale.yaml"
    original=integrated_mission_smoke.Stack.observe
    calls=0
    def fail_once(self,*args,**kwargs):
        nonlocal calls
        calls+=1
        if calls==2:
            raise KeyError("synthetic missing heading in graph publication")
        return original(self,*args,**kwargs)
    monkeypatch.setattr(integrated_mission_smoke.Stack,"observe",fail_once)
    result=integrated_mission_smoke.run_full_mission(method="motion_primitive_search",can_stop=True,
        robot_geometry=M4_DRAWING_GEOMETRY,panoramic_observation=True,mapping_viewpoints=True,
        graph_profile="I",graph_profile_file=profile,localization_limit_m=.012,launch_xy=(.625,1.5),
        max_decisions=2,measure_python_peak=False)
    assert len(result["graph_publication_recoveries"])==1
    recovered=result["graph_publication_recoveries"][0]
    assert tuple(recovered["confirmed_pose"][:4])==tuple(result["dispatches"][0]["executed_poses"][-1][:4])
    assert result["unsafe_approvals"]==result["execution_collisions"]==result["execution_unverified"]==0


def test_observations_use_short_yaw_arc_and_skip_mode_transition():
    start = Pose(0., 0., 0., math.radians(168), Mode.WALK)
    turned = Pose(0., 0., 0., math.radians(-168), Mode.WALK)
    flying = Pose(0., 0., 1., 0., Mode.FLY)

    observations = list(_traversed_observation_poses((start, turned, flying), .2))

    assert len(observations) == 2
    assert abs(math.remainder(observations[0][3], 2 * math.pi)) == pytest.approx(math.pi)
    assert observations[1][:4] == (*turned.xyz(), turned.yaw_rad)
    assert all(pose[2] == 0. for pose in observations)


def test_mission_peak_retains_setup_allocation_across_decision_resets(monkeypatch):
    original = integrated_mission_smoke._stack_capabilities
    setup_size = 24 * 1024 * 1024

    def capabilities_with_transient_setup(*args, **kwargs):
        monkeypatch.setattr(integrated_mission_smoke, "_stack_capabilities", original)
        scratch = bytearray(setup_size)
        assert len(scratch) == setup_size
        return original(*args, **kwargs)

    monkeypatch.setattr(integrated_mission_smoke, "_stack_capabilities",
                        capabilities_with_transient_setup)
    result = integrated_mission_smoke.run_full_mission(max_decisions=2)

    assert result["decisions"] >= 1
    assert result["mission_peak_traced_bytes"] >= setup_size


def test_authorized_observation_wait_keeps_the_native_movement_ticket(monkeypatch):
    original = integrated_mission_smoke.LocalPlanner.plan
    calls = []

    def schedule_one_authorized_hold(planner, ticket, evidence, pose):
        calls.append((ticket, evidence.sensor_tick))
        if len(calls) == 1:
            assert planner.motion_control.authorize_hold(ticket, evidence, pose, 1)
            return {"kind": "WAIT_FOR_EVIDENCE", "simulated_hold_ticks": 1}
        return original(planner, ticket, evidence, pose)

    monkeypatch.setattr(integrated_mission_smoke.LocalPlanner, "plan", schedule_one_authorized_hold)
    result = integrated_mission_smoke.run_full_mission(
        method="motion_primitive_search", can_stop=True, max_decisions=2,
        robot_geometry=M4_DRAWING_GEOMETRY,
        aligned_ground_graph=True, panoramic_observation=True,
        dynamic_observer=lambda pose, tick: ())

    assert calls == [(calls[0][0], 0), (calls[0][0], 1)]
    assert result["steps"][0]["local_kind"] == "LOCAL_OBSERVATION_WAIT"
    assert result["global_replans"] == 0
