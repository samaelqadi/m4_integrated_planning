"""Paired confirmation of a blocked direct segment with an observed vertical alternative."""

import argparse
from pathlib import Path
from dataclasses import asdict
import json

from m4_planning_core.multimodal_heading import TransitionPolicy
from scripts.benchmark_mission6 import SEEDS, fixtures, recipes, static, write_json


def run(output=Path("artifacts/mission_6")):
    name = "vertical_detour_development"
    gp,fp,_=recipes()
    selected=json.loads((output/"selected.json").read_text())
    picks=[(r["ground"],r["flight"],TransitionPolicy(**r["policy"])) for r in selected]
    write_json(output/"vertical_manifest.json",dict(
        fixture=asdict(fixtures()[name]),seeds=SEEDS,profiles=selected,phase="vertical",planned=4))
    rows=static(output,"vertical",(name,),picks,SEEDS,gp,fp)
    assert len(rows)==4 and all(q["direct"] is False for r in rows for q in r["queries"])


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--output",type=Path,default=Path("artifacts/mission_6"))
    run(cli.parse_args().output)
