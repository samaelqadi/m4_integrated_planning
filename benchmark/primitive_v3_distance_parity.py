"""Randomized numerical differential audit of the exact distance and broad phase."""
import importlib.util
import json
from pathlib import Path
import random
import sys

from local_planner.contracts import Box
from local_planner.geometry import _axis_separation_certifies_clear, segment_box_distance_sq

spec=importlib.util.spec_from_file_location("local_planner.prior_geometry",Path(sys.argv[1]).resolve()/"M4_Local_Planner/local_planner/geometry.py")
old=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=old
spec.loader.exec_module(old)
rng=random.Random(433455)
certificates=0
for i in range(20000):
    scale=10.**rng.uniform(-6.,6.)
    low=tuple(scale*rng.uniform(-1.,0.) for _ in range(3))
    high=tuple(scale*rng.uniform(0.,1.) for _ in range(3))
    box=Box(low,high)
    a=tuple(scale*rng.uniform(-5.,5.) for _ in range(3))
    b=tuple(scale*rng.uniform(-5.,5.) for _ in range(3))
    expected=old.segment_box_distance_sq(a,b,box)
    actual=segment_box_distance_sq(a,b,box)
    assert expected==actual,(a,b,box,expected,actual)
    radius=scale*rng.uniform(.001,1.)
    if _axis_separation_certifies_clear(a,b,box,radius):
        assert expected>radius**2
        certificates+=1
report={"seed":433455,"distance_comparisons":20000,"identical":20000,"axis_clearance_certificates":certificates,"false_clearance_certificates":0}
Path(sys.argv[2]).write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(report)
