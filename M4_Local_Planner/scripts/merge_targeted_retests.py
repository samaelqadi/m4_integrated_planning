"""Build an auditable canonical view while preserving both original raw files."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


def key(row):
    return (row["scenario"], row["method"], bool(row["rotation_enabled"]),
            float(row["rotation_cost_per_rad"]))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("original", type=Path)
    parser.add_argument("retests", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    original, retests = read(args.original), read(args.retests)
    replacements = {key(row): row for row in retests}
    if len(replacements) != len(retests):
        raise SystemExit("duplicate retest keys found")
    if not replacements.keys() <= {key(row) for row in original}:
        raise SystemExit("retest contains an arm absent from original results")
    merged = []
    replaced = []
    for row in original:
        replacement = replacements.get(key(row))
        if replacement is None:
            merged.append(row)
            continue
        replacement["superseded_original"] = {
            "unresolved_reason": row.get("unresolved_reason"),
            "unsafe_approvals": row.get("unsafe_approvals", 0),
            "execution_collisions": row.get("execution_collisions", 0)}
        merged.append(replacement)
        replaced.append(key(row))
    if len(merged) != len(original):
        raise SystemExit("merged arm count changed")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("".join(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n"
                                   for row in merged), encoding="utf-8")
    manifest = {"original_file": str(args.original), "original_sha256": digest(args.original),
                "retest_file": str(args.retests), "retest_sha256": digest(args.retests),
                "canonical_file": str(args.output), "canonical_run_count": len(merged),
                "superseded_arm_count": len(replaced), "replacement_keys": replaced,
                "raw_files_preserved": True}
    args.output.with_suffix(args.output.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"canonical_run_count": len(merged),
                      "superseded_arm_count": len(replaced),
                      "canonical_file": str(args.output)}, sort_keys=True))


if __name__ == "__main__":
    main()
