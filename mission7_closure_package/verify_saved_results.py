"""Verify the Mission 7 closure against the repository without building graphs."""

from collections import Counter
import hashlib
import json
from pathlib import Path
from shutil import copy2
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
RECORDS = ROOT / "artifacts/mission_7"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def records(name):
    return [json.loads(line) for line in (RECORDS / name).read_text().splitlines()]


def verify():
    plan_path = RECORDS / "frozen_plan.json"
    plan = json.loads(plan_path.read_text())
    assert digest(plan_path) == (RECORDS / "campaign_plan.sha256").read_text().strip()
    manifest = json.loads((RECORDS / "environment.json").read_text())
    for group in (manifest["source_sha256"], plan["frozen_input_sha256"]):
        for name, expected in group.items():
            assert digest(ROOT / name) == expected, name
    runner = digest(ROOT / "scripts/benchmark_mission7.py")
    assert all(row["plan_sha256"] == digest(plan_path) and row["script_sha256"] == runner
               for row in records("execution.jsonl"))

    final = json.loads((Path(__file__).parent / "final_profiles.json").read_text())
    assert final["roles"] == {"default": "F", "resource_efficient_alternative": "I", "validation_baseline": "A"}
    for label, row in final["profiles"].items():
        g, f = plan["combinations"][label]
        assert row == {"ground": {"algorithm": g, **plan["frozen_ground"][g]},
                       "flight": {"algorithm": f, **plan["frozen_flight"][f]}}
    assert final["transition"] == plan["transitions"]
    assert final["profiles"]["F"]["ground"] == {
        "algorithm": "heading_halton_radius", "spacing": .35, "degree": 12, "cap": 1.3,
    }
    assert final["profiles"]["F"]["flight"] == {
        "algorithm": "halton_backfill", "spacing": .65, "degree": 8, "cap": 1.35,
        "attempt_cap": 384, "model": "shape", "k": 6, "budget": 12,
    }

    ops = records("operations.jsonl")
    assert [r["operation"] for r in ops] == list(range(1,492))
    assert Counter(r["phase"] for r in ops) == {"development_preflight":26,"A":360,"B":105}
    stat = records("static.jsonl")
    assert len(stat) == 780
    miss = [(r["candidate"], r["fixture"], r["seed"], q["outcome"], q["direct"])
            for r in stat for q in r["queries"] if q["expected"] == "feasible"
            and not q["distance_first"]["reachable"]]
    assert miss == [("J","restricted_air_held_out",73,"roadmap_disconnected",True)]
    assert not any(r.get("safety_findings") for name in ("static.jsonl","references.jsonl")
                   for r in records(name))
    assert not any(r["findings"] for r in records("native.jsonl"))
    replay = records("replay.jsonl")
    assert len(replay) == 60 and all(r["match"] and r["id_stable"] and r["query_inputs_equal"] for r in replay)
    assert sum(bool(r["work"].get("noop")) for r in replay) == 10
    sys.path.insert(0,str(ROOT))
    from scripts.optimize_ground_mission3b import HARD_CAP

    assert HARD_CAP == final["ground_sampling_attempt_ceiling"] == 384
    for row in replay:
        if row["candidate"] not in {"F","I"}:
            continue
        assert row["ground"]["walk_attempts"] <= 384
        assert row["flight"]["attempts"] <= 384
        assert row["flight"]["k"] == 6 and row["flight"]["check_budget"] == 12
    f_rows = {row["step"]:row for row in replay if row["candidate"] == "F"}
    assert [f_rows[i]["ground"]["walk_target_positions"] for i in range(3)] == [112,146,146]
    assert [f_rows[i]["flight"]["accepted_target"] for i in range(3)] == [76,89,86]
    assert len(records("probes.jsonl")) == 8
    print("Frozen configurations, source hashes, operation ledger, native and composition audit records,")
    print("the J corridor miss, 60 replay matches, ten no-ops, and four cold plus four peak jobs verified.", flush=True)

    # Run only the summarizer over copies of the saved journals. The graph
    # campaign, the original aggregate files, and the operation ledger stay untouched.
    with TemporaryDirectory(prefix="m4-mission7-closure-") as tmp:
        scratch = Path(tmp)
        for name in ("execution","operations","static","native","references","replay","probes","checkpoints"):
            copy2(RECORDS / (name+".jsonl"), scratch)
        for part in ("A","B","both"):
            subprocess.run([sys.executable,"-m","scripts.summarize_mission7","--output",tmp,"--part",part],
                           cwd=ROOT,check=True)
        for label in ("A","B","AB"):
            original = RECORDS / f"summary_{label}"
            generated = scratch / f"summary_{label}"
            assert {p.name for p in original.glob("*.csv")} == {p.name for p in generated.glob("*.csv")}
            for p in original.glob("*.csv"):
                assert p.read_bytes() == (generated / p.name).read_bytes(), p
        for part in "AB":
            name = f"verification_{part}.json"
            assert (RECORDS / name).read_bytes() == (scratch / name).read_bytes()
    for part in "ab":
        package = ROOT / f"mission7{part}_review_package"
        subprocess.run(["sha256sum","--check","--status","SHA256SUMS"],cwd=package,check=True)
    assert "270 passed" in (RECORDS / "pytest.txt").read_text()
    print("All three saved table sets reproduced byte-for-byte. Both historical package checksums passed.")
    print("Preserved regression transcript reports 270 passed. No graph operations or tests were rerun.")


if __name__ == "__main__":
    verify()
