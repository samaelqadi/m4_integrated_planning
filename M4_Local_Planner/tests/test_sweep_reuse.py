from dataclasses import replace
import math
import random

import pytest

from local_planner.contracts import BodyEnvelope, Box, DynamicTrack, Mode, ObservationEvidence, Pose
from local_planner.geometry import SweepEvidenceCache, envelope_evidence_safe


def _evidence(**changes):
    evidence = ObservationEvidence(
        "graph", "map", 1, 1, 1, 0, (Box((0., 0., -1.), (6., 4., 3.)),), (),
        localization_sigma_m=(.01,.01,.01), obstacle_uncertainty_m=.02)
    return replace(evidence, **changes)


@pytest.mark.parametrize("mode", (Mode.WALK, Mode.FLY))
def test_cached_static_geometry_cannot_reuse_a_dynamic_collision_verdict(mode):
    body = BodyEnvelope((-.2,-.2,-.1), (.2,.2,.2))
    track = DynamicTrack("crossing",(2.,.2,0.8 if mode is Mode.FLY else .1),
                         (0.,.6,0.),.12,0.,0,12)
    evidence = _evidence(dynamic_tracks=(track,))
    z=.8 if mode is Mode.FLY else .1
    a,b=Pose(1.,1.4,z,0.,mode),Pose(3.,1.4,z,0.,mode)
    cache = SweepEvidenceCache(evidence,body)
    counters = {}
    results = []
    for start in (5.,1.,0.,5.,11.):
        result = envelope_evidence_safe(a,b,body,2.,evidence,counters,start_s=start,sweep_reuse=cache)
        assert result == envelope_evidence_safe(a,b,body,2.,evidence,{},start_s=start)
        results.append(result)
    assert results[0] and not results[1]
    assert not results[-1]
    assert counters["envelope_static_interval_cache_hits"] > 0


def test_untracked_obstacle_growth_disables_static_interval_reuse():
    body = BodyEnvelope((-.2,-.2,-.1), (.2,.2,.2))
    evidence = _evidence(unknown_regions=(Box((3.8,2.,0.), (4.,2.2,.3),"untracked_dynamic"),),
                         untracked_motion_speed_bound_mps=.4)
    cache = SweepEvidenceCache(evidence,body)
    a,b = Pose(1.,1.,.1,0.,Mode.WALK),Pose(2.,1.,.1,0.,Mode.WALK)
    early = envelope_evidence_safe(a,b,body,1.,evidence,{},start_s=0.,sweep_reuse=cache)
    late = envelope_evidence_safe(a,b,body,1.,evidence,{},start_s=10.,sweep_reuse=cache)
    assert early and not late
    assert not cache.static_intervals
    with pytest.raises(ValueError,match="original evidence"):
        envelope_evidence_safe(a,b,body,1.,replace(evidence,map_revision=2),{},start_s=0.,sweep_reuse=cache)


def test_repeated_bands_match_uncached_sweeps_with_occlusion_and_uncertainty():
    body = BodyEnvelope((-.234,-.195,0.), (.234,.195,.334))
    evidence = _evidence(
        observed_obstacles=(Box((2.,1.,0.), (2.5,2.,1.)),),
        unknown_regions=(Box((3.,2.,0.), (4.,3.,1.)),),
        dynamic_tracks=(DynamicTrack("mover",(2.,.7,.2),(0.,.25,0.),.12,.01,0,20,.01,.002),),
        sensor_origin=(1.2,1.2,.15),sensor_range_m=4.,sensor_fov_rad=math.pi,
        sensor_near_range_m=.8)
    rng=random.Random(433455)
    cache=SweepEvidenceCache(evidence,body)
    counters={}
    for _ in range(80):
        x,y=rng.uniform(.3,4.),rng.uniform(.3,3.)
        a=Pose(x,y,0.,rng.choice((0.,math.pi/4,math.pi/2)),Mode.WALK)
        b=Pose(x+rng.choice((0.,.25)),y,0.,rng.choice((0.,math.pi/4,math.pi/2)),Mode.WALK)
        for start in (0.,1.5,5.,19.):
            assert envelope_evidence_safe(a,b,body,1.,evidence,counters,start_s=start,sweep_reuse=cache) == (
                envelope_evidence_safe(a,b,body,1.,evidence,{},start_s=start))
    assert counters["envelope_band_cache_hits"] > 0
    assert counters["envelope_static_interval_cache_hits"] > 0
