"""Create focused, checksummed review packages from the verified Mission 7 journals."""

from pathlib import Path
import hashlib
import json
from shutil import copy2

from scripts.benchmark_mission7 import OUTPUT, ROOT

CORE=("mission1_environments","mission1_oracle","graph","world","airspace","walk_graph","heading_validation","heading_lattice","heading_prm",
      "heading_reference","prm","prm_calibration","flight_graph","flight_calibration","flight_reference",
      "fly_validation","transition_validation","multimodal","multimodal_heading",
      "multimodal_heading_reference","incremental_ground","incremental_multimodal")
SCRIPTS=("benchmark_mission1","benchmark_mission3a","benchmark_mission6","close_ground_mission3c_2",
         "optimize_ground_mission3b","optimize_flight_mission5","preflight_mission7","benchmark_mission7",
         "summarize_mission7","package_mission7")


def copy(dest,path,relative):
    target=dest/relative
    target.parent.mkdir(parents=True,exist_ok=True)
    copy2(path,target)


def pack(part):
    suffix=part.lower()
    dest=ROOT/f"mission7{suffix}_review_package"
    results=dest/"results"
    results.mkdir(parents=True,exist_ok=True)
    for name in ("ALGORITHMS.md","IMPLEMENTATION_PLAN.md","frozen_plan.json","campaign_plan.sha256","environment.json","physical_constraints.json",
                 f"part_{part}_complete.json","verification_A.json","verification_B.json","pytest.txt","verification_transcript.txt"):
        copy(dest,OUTPUT/name,Path("results")/name)
    for name in ("execution","operations","static","native","references","replay","reuse","probes","checkpoints","failures"):
        source=OUTPUT/(name+".jsonl")
        if not source.exists():
            continue
        lines=[line for line in source.read_text().splitlines(keepends=True)
               if (row:=json.loads(line)).get("part",row.get("phase")) in
                   ({part,"development_preflight"} if part=="A" else {part})]
        if lines:
            (results/source.name).write_text("".join(lines))
    for p in sorted([*OUTPUT.glob("preflight*"), OUTPUT/"PREFLIGHT_PROGRESS.md"]):
        copy(dest,p,Path("results")/p.name)
    for group in (f"summary_{part}","summary_AB"):
        for p in sorted((OUTPUT/group).glob("*.csv")):
            copy(dest,p,Path("results")/group/p.name)
    for fname in ("MISSION_7_COMPARISON.md","MISSION_7_PROGRESS.md"):
        report=(ROOT/fname).read_text()
        report=report.replace("](artifacts/mission_7/","](results/")
        (dest/fname).write_text(report)
    for folder,names in (("m4_planning_core",CORE),("scripts",SCRIPTS),("test",("test_mission7",))):
        for n in names:
            p=Path(folder)/(n+".py")
            copy(dest,ROOT/p,Path("source")/p)
    plan=json.loads((OUTPUT/"frozen_plan.json").read_text())
    for p in plan["frozen_input_sha256"]:
        relative=Path(p)
        copy(dest,ROOT/relative,Path("inputs")/relative.parent.name/relative.name)
    (dest/"REVIEW_INDEX.md").write_text(f"""# Mission 7{part} technical review

1. Read MISSION_7_COMPARISON.md for the cross-candidate results and MISSION_7_PROGRESS.md for campaign scope and limitations.
2. Read results/frozen_plan.json and results/ALGORITHMS.md for the locked settings, equations, units, assumptions and software.
3. Review results/verification_{part}.json, results/pytest.txt and results/summary_{part}/ for completeness and the statistics for this part.
4. Review results/static.jsonl, results/native.jsonl, results/replay.jsonl, results/references.jsonl, results/probes.jsonl and results/operations.jsonl for raw measurements, flags and execution counts. Reuse records identify duplicate graph material. Operation numbers are global, so filtering by part leaves gaps.
5. Use the source and inputs directories with the reproduction commands in the comparison report. The source directory is a review copy of the relevant original repository files.
6. Run sha256sum -c SHA256SUMS from this directory to verify the package.

results/summary_AB/ contains the full ten-candidate comparison. The package journals contain this part’s own operations and outcomes. The final algorithm decision is reserved for the owner and external reviewer.
""")
    paths=sorted(p for p in dest.rglob("*") if p.is_file() and p.name!="SHA256SUMS")
    (dest/"SHA256SUMS").write_text("".join(
        f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(dest)}\n" for p in paths))


if __name__=="__main__":
    for part in "AB":
        pack(part)
