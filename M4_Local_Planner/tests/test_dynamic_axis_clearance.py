"""Regression tests for the dynamic broad-phase certificate and exact distance."""
import math
import random

from local_planner.contracts import Box
from local_planner.geometry import _axis_separation_certifies_clear, segment_box_distance_sq


def test_axis_certificate_rejects_tangent_and_near_tangent():
    box=Box((-1.,-1.,-1.),(1.,1.,1.))
    radius=.5
    for location in (1.5,math.nextafter(1.5,math.inf),math.nextafter(1.5,-math.inf)):
        assert not _axis_separation_certifies_clear((location,-2.,0.),(location,2.,0.),box,radius)
    assert _axis_separation_certifies_clear((1.6,-2.,0.),(1.6,2.,0.),box,radius)
    assert not _axis_separation_certifies_clear((-2.,-2.,0.),(2.,2.,0.),box,radius)


def test_broad_phase_never_certifies_a_distance_collision():
    rng=random.Random(433455)
    count=0
    for i in range(4000):
        scale=10.**rng.uniform(-5.,5.)
        low=tuple(scale*rng.uniform(-1.,0.) for _ in range(3))
        high=tuple(scale*rng.uniform(0.,1.) for _ in range(3))
        box=Box(low,high)
        a=tuple(scale*rng.uniform(-4.,4.) for _ in range(3))
        b=tuple(scale*rng.uniform(-4.,4.) for _ in range(3))
        radius=scale*rng.uniform(.001,1.)
        if _axis_separation_certifies_clear(a,b,box,radius):
            assert segment_box_distance_sq(a,b,box)>radius**2
            count+=1
    assert count>500
