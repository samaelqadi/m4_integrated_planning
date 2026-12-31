"""Exercise the upstream reconnaissance authorization on the original blocked map."""
import json
from pathlib import Path
import sys
from unittest.mock import patch

from primitive_v3_resolve_missions import SupportRayCrossing,run_complex
from scripts.qualify_reconnaissance_flight import ReconnaissanceObservation


class ReconCrossing(SupportRayCrossing,ReconnaissanceObservation):
    pass


run_complex.BUDGET=None
with patch.object(run_complex,"OccludedCrossing",ReconCrossing):
    row=run_complex.execute("obstructed_flight_crossing",4,True,"motion_primitive_search")
row["reconnaissance_development_fixture"]=True
with Path(sys.argv[2]).open("x",encoding="utf-8",newline="\n") as stream:
    json.dump(row,stream,separators=(",",":"))
print(row["outcome"],row["moves"],row["mission_completion_seen_free_cells"],row["mission_completion_required_free_cells"],
      row["unsafe_approvals"],row["execution_collisions"],row["execution_unverified"],flush=True)
