"""Copy Mission 6 review evidence and produce a byte-verifiable file index."""

import hashlib
from pathlib import Path
from shutil import copy2

ROOT=Path(__file__).resolve().parents[1]
DEST=ROOT/"mission6_review_package"
ARTIFACTS=ROOT/"artifacts/mission_6"


def copy(path, relative):
    destination=DEST/relative
    destination.parent.mkdir(parents=True,exist_ok=True)
    copy2(path,destination)


def run():
    DEST.mkdir(exist_ok=True)
    report=(ROOT/"MISSION_6_PROGRESS.md").read_text()
    links={
        "artifacts/mission_6/":"results/",
        "artifacts/mission_5_flight/progressive_corrected.csv":"inputs/mission5_progressive_corrected.csv",
        "m4_planning_core/":"source/m4_planning_core/",
        "test/test_mission6.py":"source/test/test_mission6.py",
        "mission6_review_package/REVIEW_INDEX.md":"REVIEW_INDEX.md",
    }
    for original, packaged in links.items():
        report=report.replace(f"]({original}",f"]({packaged}")
    (DEST/"MISSION_6_PROGRESS.md").write_text(report)
    for path in sorted(ARTIFACTS.iterdir()):
        if path.suffix in {".csv",".json",".jsonl",".txt",".md"}:
            copy(path,Path("results")/path.name)
    config={
        "frozen_ground_selected.json":"mission_3b_ground/selected.json",
        "frozen_flight_selected.json":"mission_5_flight/selected.json",
        "mission5_progressive_corrected.csv":"mission_5_flight/progressive_corrected.csv",
    }
    for target,source in config.items():
        copy(ROOT/"artifacts"/source,Path("inputs")/target)
    core=("multimodal_heading","multimodal_heading_reference","incremental_multimodal",
          "flight_graph","flight_calibration","flight_reference","fly_validation",
          "transition_validation","incremental_ground")
    scripts=("benchmark_mission6","summarize_mission6","confirm_vertical_mission6","profile_mission6","package_mission6")
    for folder,modules in (("m4_planning_core",core),("scripts",scripts),("test",("test_mission6",))):
        for name in modules:
            relative=Path(folder)/(name+".py")
            copy(ROOT/relative,Path("source")/relative)
    index=ROOT/"MISSION_6_PROGRESS.md"
    readme=DEST/"REVIEW_INDEX.md"
    if not readme.exists():
        raise FileNotFoundError(readme)
    artifacts=sorted(p for p in DEST.rglob("*") if p.is_file() and p.name!="SHA256SUMS")
    (DEST/"SHA256SUMS").write_text("".join(
        f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(DEST)}\n" for p in artifacts))


if __name__=="__main__":
    run()
