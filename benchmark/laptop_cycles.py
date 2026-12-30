"""Laptop Windows process cycles for matched, unlocked M4 fixtures."""
import argparse
import ctypes
import json
import os
from pathlib import Path
import random
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

kernel = ctypes.WinDLL("kernel32", use_last_error=True)
kernel.GetCurrentProcess.restype = ctypes.c_void_p
kernel.QueryProcessCycleTime.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulonglong))
kernel.QueryProcessCycleTime.restype = ctypes.c_int
process = kernel.GetCurrentProcess()
def cycles():
    count = ctypes.c_ulonglong()
    if not kernel.QueryProcessCycleTime(process, ctypes.byref(count)):
        raise ctypes.WinError(ctypes.get_last_error())
    return count.value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--comparison-source", required=True, type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--runtime",choices=("baseline","optimized"),required=True)
    parser.add_argument("--selected-only",action="store_true")
    opts = parser.parse_args()
    root=opts.root.resolve()
    sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]
    dll = os.add_dll_directory("C:/msys64/ucrt64/bin")
    import importlib.util
    import numpy
    import scipy
    from local_planner import algorithms
    from local_planner.contracts import GlobalEdgeTicket, Mode, Movement
    from local_planner.providers import IntegratedV5QuoteAdapter, SimMotionControl
    from scripts.compare_controlled_packages import make_case
    from integration._native import Bridge
    spec=importlib.util.spec_from_file_location("local_planner.comparison_candidates",
                             opts.comparison_source/"local_planner/comparison_candidates.py")
    experimental=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=experimental
    spec.loader.exec_module(experimental)
    # Use the original matched comparison registry for the three prototype arms.
    # It includes the rejected Trajectory path conversion required for those arms.
    comparison_algo=opts.comparison_source/"local_planner/algorithms.py"
    spec=importlib.util.spec_from_file_location("local_planner.cycle_comparison_algorithms",comparison_algo)
    prototypes=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=prototypes
    spec.loader.exec_module(prototypes)
    arms=("motion_primitive_search",experimental.DWA,experimental.MPPI,experimental.TEB)
    if opts.selected_only:
        arms=arms[:1]
    rows=[]
    # Warm-up is outside measured windows. Fresh scenarios use distinct,
    # previously unused development indexes and all arms receive identical evidence.
    for i in range(3):
        cycles()
    for family in ("static_walk","mixed_walk","static_flight","mixed_flight"):
        for index in (90,91):
            case=make_case(family,index,"package_development_v1")
            for rotation in (False,True):
                evidence=case.observe(case.start,0,map_revision=1,obstacle_revision=1,localization_revision=1)
                mode=case.start.mode
                ticket=GlobalEdgeTicket(case.case_id,"map",1,1,1,10,1,1,2,
                     Movement.FLY if mode==Mode.FLY else Movement.FORWARD,case.start,case.targets[0])
                order=list(arms)
                random.Random(f"{family}-{index}-{rotation}").shuffle(order)
                for method in order:
                    caps=case.capabilities(rotation)
                    cls=algorithms.LocalPlanner if method==arms[0] else prototypes.LocalPlanner
                    quot=IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5)
                    for rep in range(2):
                        planner=cls(method,SimMotionControl(caps),quot,params=algorithms.LocalPlanner.M4_PARAMETERS)
                        before=cycles()
                        decision=planner.plan(ticket,evidence,case.start)
                        elapsed=cycles()-before
                        row=dict(kind="local_plan",runtime=opts.runtime,scenario=case.case_id,rotation=rotation,
                            method=method,repetition=rep,cycles=elapsed,decision=decision["kind"],
                            trajectory_digest=algorithms.trajectory_digest(decision["trajectory"])
                                if "trajectory" in decision else None,
                            quote=decision.get("quote_v5"),counters=planner.counters)
                        rows.append(row)
            print(opts.runtime,family,index,flush=True)
    # Force directed coverage analysis over fresh DAGs of reversible components.
    # Each progression is via a one-way edge and multiple outstanding targets.
    for n in (() if opts.selected_only else (300,1000,3000)):
        for seed in (7129,9131,11333):
            rng=random.Random(seed)
            states={i:(float(i),0.,0.,0.,"WALK") for i in range(n)}
            edges=[]
            for i in range(n-1):
                edges.append((len(edges)+1,i,i+1,float(1+rng.randrange(9)),0,1))
                if i%20!=19:
                    edges.append((len(edges)+1,i+1,i,1.,0,1))
                if i+3<n and i%20>=18:
                    edges.append((len(edges)+1,i,i+3,5.,0,1))
            targets={20,n-1}
            # Anchor at the exit to the next component, ensuring a coverage scan.
            for rep in range(9):
                b=Bridge(f"cycle-{n}-{seed}","map")
                b.load(1,1,states,edges)
                assert b.feedback(1,1,1,19,None,None,None,None)
                b.targets(targets)
                before=cycles()
                decision=b.next()
                elapsed=cycles()-before
                rows.append(dict(kind="global_select",runtime=opts.runtime,nodes=n,edges=len(edges),seed=seed,
                                 repetition=rep,cycles=elapsed,decision=decision,counters=dict(b.metrics())))
    records=dict(runtime=opts.runtime,python=sys.version.split()[0],numpy=numpy.__version__,
                  scipy=scipy.__version__,counter="Microsoft QueryProcessCycleTime",
                  scope="in-process cycles; no time conversion; includes user and kernel cycles; M4_COUNT_OPS enabled",
                  locked_used=False,rows=rows)
    opts.output.write_text(json.dumps(records,indent=2)+"\n",encoding="utf-8")
    print(opts.runtime,len(rows),"measurements",opts.output)


if __name__=="__main__":
    main()
