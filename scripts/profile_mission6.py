"""Selective untimed traced allocations on the same reveal frame for both paths."""

import argparse
from pathlib import Path
import gc
import json
import tracemalloc

from m4_planning_core.multimodal_heading import Publisher, TransitionPolicy
from m4_planning_core.graph import NodeMode
from scripts.benchmark_mission6 import Components, maintainer, recipes, replay


def measure(g, f, gp, fp, policy, incremental):
    previous, current, *_ = replay()
    seed = 43
    gc.collect()
    tracemalloc.start()
    try:
        before, after = previous.observed_world(), current.observed_world()
        if incremental:
            engine = maintainer(g, f, seed, policy, gp, fp, previous)

            def publish(env, world, i):
                c = env.config
                return engine.update(world, c.walk, c.fly_clearance_m, c.takeoff, c.land, map_revision=i)
        else:
            pub = Publisher()

            def prepare(env, world):
                comp = Components(env, world, gp, fp)
                # Independent audit contexts are outside the timed and memory scopes.
                comp.g_ref = comp.f_ref = None
                return comp

            def publish(env, world, i):
                return prepare(env, world).full(g, f, seed, policy, pub, i)

        # Keep the previous result in both branches to model an active reader.
        old = publish(previous, before, 0)
        prepared = None if incremental else prepare(current, after)
        live, _ = tracemalloc.get_traced_memory()
        tracemalloc.reset_peak()
        new = (publish(current, after, 1) if incremental else
               prepared.full(g, f, seed, policy, pub, 1))
        current_bytes, peak_bytes = tracemalloc.get_traced_memory()
        assert old is not new
        graph = new.graph if incremental else new[0]
        return dict(walk_states=sum(p[-1] is NodeMode.WALK for p in graph.poses),
                    fly_states=sum(p[-1] is NodeMode.FLY for p in graph.poses),
                    live_before_bytes=live,current_bytes=current_bytes,peak_bytes=peak_bytes,
                    peak_above_baseline_bytes=peak_bytes-live)
    finally:
        tracemalloc.stop()


def run(root=Path("artifacts/mission_6")):
    gp, fp, _ = recipes()
    profiles = json.loads((root/"selected.json").read_text())
    rows = []
    for profile in profiles:
        g, f = profile["ground"], profile["flight"]
        policy = TransitionPolicy(**profile["policy"])
        for mode in ("full", "incremental"):
            rows.append(dict(ground=g,flight=f,seed=43,step="reveal",mode=mode,
                             **measure(g,f,gp,fp,policy,mode=="incremental")))
            (root/"peak_memory.json").write_text(json.dumps(rows,indent=2)+"\n")


if __name__ == "__main__":
    run()
