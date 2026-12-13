"""Measure only generation and publication allocations on selected replay updates."""

import json,tracemalloc
from pathlib import Path
from m4_planning_core.incremental_ground import GroundMaintainer
from scripts.benchmark_incremental_ground import corpus, write_json
from scripts.benchmark_mission1 import _build, _ground_settings
from scripts.optimize_ground_mission3b import context,resolve
def main():
    p=Path("artifacts/mission_3c_2")
    manifest=json.loads((p/"manifest.json").read_text())
    panel=corpus()["blocked_reopened"]
    data=[]
    for j in manifest["jobs"]:
     if j["sequence"]!="blocked_reopened" or j["seed"] not in (7,43) or j["method"] not in (
         "h4","heading_halton_backfill","heading_uniform_knn"):
      continue
     method,seed,profile=j["method"],j["seed"],j["policy"]
     env,world=panel[0]
     def resolver(w,checker,prior):
      ctx=context(env,w,checker=checker,previous=prior)
      opts,_=resolve(method,profile,ctx)
      return _ground_settings(env,w,method,seed,opts),ctx
     m=GroundMaintainer(method,seed,resolver)
     m.update(world,env.config.walk)
     env,world=panel[1]
     tracemalloc.start()
     try:
      r=m.update(world,env.config.walk)
      inc=tracemalloc.get_traced_memory()[1]
     finally:tracemalloc.stop()
     tracemalloc.start()
     try:
      opts,_=resolve(method,profile,context(env,world))
      graph,_=_build(env,world,method,seed,opts)
      result=GroundMaintainer(method,seed,None)._publish(graph,1)
      full=tracemalloc.get_traced_memory()[1]
     finally:tracemalloc.stop()
     assert r.graph==graph
     data.append({"method":method,"strategy":j["strategies"],"seed":seed,
                  "update_peak_bytes":inc,"full_peak_bytes":full,"fixture":env.name})
     write_json(p/"peak_scoped.json",data)
    print(len(data),"scoped peak pairs")



if __name__ == "__main__":
    main()
