"""Interleave the exact old/new map-row encoders on identical fresh inputs."""
import importlib.util
import json
from pathlib import Path
import random
import sys
from collections import Counter
from laptop_cycles import cycles

baseline=Path(sys.argv[1]).resolve()
optimized=Path(sys.argv[2]).resolve()
sys.path.insert(0,str(optimized/"M4_Local_Planner"))
from local_planner.map_evidence import MapEvidenceAdapter as Optimized

spec=importlib.util.spec_from_file_location("local_planner.baseline_map_evidence",
                 baseline/"M4_Local_Planner/local_planner/map_evidence.py")
module=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=module
spec.loader.exec_module(module)
Baseline=module.MapEvidenceAdapter
rng=random.Random(36101)
rows=[[rng.choice((-1,-1,0,0,0,0,1)) for _ in range(128)] for _ in range(512)]
entries=[]
for rep in range(12):
    order=(Baseline,Optimized) if rep%2==0 else (Optimized,Baseline)
    outputs={}
    for method in order:
        counters=Counter()
        detector=random.Random(100+rep)
        false_positive=random.Random(200+rep)
        start=cycles()
        runs=[method._rle_row(row,detection_rng=detector,false_positive_rng=false_positive,
              detection_probability=.95,false_positive_probability=.005,counters=counters) for row in rows]
        elapsed=cycles()-start
        name="baseline" if method is Baseline else "optimized"
        entries.append(dict(method=name,repetition=rep,cycles=elapsed,cells=counters["evidence_cells_processed"]))
        outputs[name]=(runs,counters,detector.getstate(),false_positive.getstate())
    assert outputs["baseline"]==outputs["optimized"]
Path(sys.argv[3]).write_text(json.dumps(entries,indent=2)+"\n")
