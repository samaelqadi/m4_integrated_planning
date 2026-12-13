"""Safety, equality and publication checks for fixed-frame ground maintenance."""

from dataclasses import replace
import pytest

from m4_planning_core.incremental_ground import GroundMaintainer, changed_cells
from m4_planning_core.mission1_environments import environments
from m4_planning_core.world import Occupancy, WorldModel
from scripts.benchmark_mission1 import _build, _ground_settings, HEADING_PRM


METHODS = ("h4", "h8", *HEADING_PRM)


@pytest.mark.parametrize("method", METHODS)
def test_block_restore_and_noop_match_full(method):
    env = next(e for e in environments(splits=("development",)) if e.name == "open_room_development")
    world = env.observed_world()
    occupancy = world.occupancy.copy()
    occupancy[10, 12] = Occupancy.OCCUPIED
    blocked = replace(world, occupancy=occupancy)
    options = {"node_stride_cells": 2} if method in ("h4", "h8") else {
        "walk_attempts": 48, "walk_target_positions": 24, "walk_neighbor_radius_m": .9}
    maintainer = GroundMaintainer(method, 7, lambda w, checker, prior: (
        _ground_settings(env, w, method, 7, options), None))
    first = maintainer.update(world, env.config.walk)
    second = maintainer.update(blocked, env.config.walk, expected_revision=1)
    third = maintainer.update(world, env.config.walk, expected_revision=2)
    assert first.graph == _build(env, world, method, 7, options)[0] == third.graph
    assert second.graph == _build(env, blocked, method, 7, options)[0]
    assert second.work.changed_cells == 1 and second.work.reused_checks > 0
    assert second.work.invalidated_checks > 0 and second.work.fallback is None
    for i in first.snapshot.states.keys() & second.snapshot.states.keys():
        assert first.snapshot.states[i] == second.snapshot.states[i]
    assert ((first.snapshot.states.keys() - second.snapshot.states.keys()) & third.snapshot.states.keys()) == set()
    same = maintainer.update(world, env.config.walk, expected_revision=3)
    assert same.snapshot is third.snapshot and same.work.validated_motions == 0
    with pytest.raises(ValueError, match="stale"):
        maintainer.update(world, env.config.walk, expected_revision=2)
    with pytest.raises(TypeError):
        same.snapshot.states[-1] = next(iter(same.snapshot.states.values()))


def test_elevation_identity_and_failed_publication():
    env = next(e for e in environments(splits=("development",)) if e.name == "open_room_development")
    world = env.observed_world()
    fail = False

    def resolver(w, checker, prior):
        if fail:
            raise RuntimeError("resolution failed")
        return _ground_settings(env, w, "h4", 7, {"node_stride_cells": 2}), None

    maintainer = GroundMaintainer("h4", 7, resolver)
    first = maintainer.update(world, env.config.walk)
    level = replace(world, elevation_m=world.elevation_m + .01)
    assert changed_cells(world, level).all()
    fail = True
    with pytest.raises(RuntimeError, match="resolution failed"):
        maintainer.update(level, env.config.walk)
    assert maintainer.snapshot is first.snapshot
    fail = False
    second = maintainer.update(level, env.config.walk, expected_revision=1)
    assert second.graph == _build(env, level, "h4", 7, {"node_stride_cells": 2})[0]
    assert set(second.snapshot.states).isdisjoint(first.snapshot.states)
    assert second.work.nodes_added == len(second.snapshot.states)
    assert second.work.nodes_removed == len(first.snapshot.states)
    assert second.work.nodes_updated == 0
    assert second.work.edges_added == len(second.snapshot.edges)
    assert second.work.edges_removed == len(first.snapshot.edges)
    assert set(second.snapshot.edges).isdisjoint(first.snapshot.edges)
    assert all(a in second.snapshot.states and b in second.snapshot.states
               for a, b, *_ in second.snapshot.edges.values())
    restored = maintainer.update(world, env.config.walk, expected_revision=2)
    assert set(restored.snapshot.states.values()) == set(first.snapshot.states.values())
    assert set(restored.snapshot.states).isdisjoint(first.snapshot.states.keys() | second.snapshot.states.keys())
    assert set(restored.snapshot.edges).isdisjoint(first.snapshot.edges.keys() | second.snapshot.edges.keys())
    with pytest.raises(ValueError, match="fixed ground frame"):
        maintainer.update(replace(world, frame_id="different"), env.config.walk)


def test_observation_and_adaptive_parameter_update_match_full():
    frames = [e for e in environments(splits=("optimization",)) if e.replay == "progressive_discovery_optimization"]
    from scripts.optimize_ground_mission3b import context, resolve

    for method, profile in (("h8", {"stride": 2, "span_factor": .637}),
                            ("heading_uniform_radius", {"spacing": .35, "degree": 16, "cap": 1.3}),
                            ("heading_halton_backfill", {"spacing": .35, "degree": 12, "cap": 1.3, "k": 9, "budget": 18})):
        env = frames[0]

        def resolver(world, checker, prior):
            ctx = context(env, world, checker=checker, previous=prior)
            options, _ = resolve(method, profile, ctx)
            return _ground_settings(env, world, method, 43, options), ctx

        maintainer = GroundMaintainer(method, 43, resolver)
        for frame in frames:
            world = frame.observed_world()
            result = maintainer.update(world, frame.config.walk)
            options, _ = resolve(method, profile, context(frame, world))
            assert result.graph == _build(frame, world, method, 43, options)[0]
    assert result.work.parameter_changed


def test_partial_elevation_change_keeps_unchanged_pose_and_edge_ids():
    env = next(e for e in environments(splits=("development",)) if e.name == "open_room_development")
    world = env.observed_world()
    opts = {"node_stride_cells": 2}
    maintainer = GroundMaintainer("h4", 7, lambda w, c, p: (_ground_settings(env, w, "h4", 7, opts), None))
    first = maintainer.update(world, env.config.walk).snapshot
    elevation = world.elevation_m.copy()
    elevation[4:10, 4:10] = .01
    changed = replace(world, elevation_m=elevation)
    second = maintainer.update(changed, env.config.walk)
    assert second.graph == _build(env, changed, "h4", 7, opts)[0]
    before = {pose: i for i, pose in first.states.items()}
    after = {pose: i for i, pose in second.snapshot.states.items()}
    assert before.keys() & after.keys() and before.keys() - after.keys()
    assert all(before[pose] == after[pose] for pose in before.keys() & after.keys())
    retained = first.edges.keys() & second.snapshot.edges.keys()
    assert retained and all(first.edges[i] == second.snapshot.edges[i] for i in retained)
    assert all(a in second.snapshot.states and b in second.snapshot.states
               for a, b, *_ in second.snapshot.edges.values())


def test_mutable_map_inputs_cannot_poison_retained_snapshot_or_cache():
    env = next(e for e in environments(splits=("development",)) if e.name == "open_room_development")
    original = env.observed_world()
    occ, z = original.occupancy.copy(), original.elevation_m.copy()
    world = WorldModel(original.geometry, z[:, ::-1], occ[:, ::-1])
    opts = {"node_stride_cells": 2}
    maintainer = GroundMaintainer("h4", 7, lambda w, c, p: (_ground_settings(env, w, "h4", 7, opts), None))
    maintainer.update(world, env.config.walk)
    for array in (world.occupancy, world.elevation_m):
        for view in (array, array.view(), array.base):
            with pytest.raises(ValueError):
                view.setflags(write=True)
    occ[8, -9] = Occupancy.OCCUPIED
    z[9, -10] = .01
    assert world.occupancy[8, 8] == Occupancy.FREE and world.elevation_m[9, 9] == 0
    updated = WorldModel(original.geometry, z[:, ::-1], occ[:, ::-1])
    result = maintainer.update(updated, env.config.walk)
    assert result.work.changed_cells == 2 and result.work.invalidated_checks > 0
    assert result.graph == _build(env, updated, "h4", 7, opts)[0]
    assert maintainer.update(updated, env.config.walk).snapshot is result.snapshot


def test_retained_measurement_counts_shared_buffers_and_publication_once():
    from types import MappingProxyType
    import numpy as np
    from scripts.close_ground_mission3c_2 import retained_bytes

    backing = bytes(512)
    view = np.frombuffer(backing, dtype=np.int8)
    nested = view.reshape(16, 32)
    assert retained_bytes(view, nested) == retained_bytes(nested)
    assert retained_bytes(view, backing) == retained_bytes(view)
    pose_by_id = {1: nested}
    publication = MappingProxyType(pose_by_id)
    assert retained_bytes(pose_by_id, publication) == retained_bytes(publication)
    assert retained_bytes(publication) > len(backing)
