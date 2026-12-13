"""Integration checks for the paired ground radius experiment."""

import csv
import json

import pytest


def test_radius_study_keeps_samples_and_attachments_fixed(tmp_path):
    from scripts.benchmark_stage7_walk_radius import run_study

    output = tmp_path / "pilot"
    run_study(output, seeds=(0,))

    with (output / "runs.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    settings = json.loads((output / "settings.json").read_text())

    assert len(rows) == 12
    assert {row["room"] for row in rows} == {"ground_only", "narrow_corridor"}
    assert {row["method"] for row in rows} == {"uniform_random_mm_prm", "halton_mm_prm"}
    assert {row["seed"] for row in rows} == {"0"}
    assert settings["walk_attachment_radius_m"] == 0.80
    assert all(case["air"] is None for case in settings["rooms"].values())
    assert (output / "connectivity.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")

    for room in settings["rooms"]:
        for method in {row["method"] for row in rows}:
            pair = [row for row in rows if row["room"] == room and row["method"] == method]
            assert [float(row["walk_radius_m"]) for row in pair] == [0.45, 0.80, 1.10]
            assert {row["walk_attempts"] for row in pair} == {"80"}
            assert len({row["walk_nodes"] for row in pair}) == 1
            edges = [int(row["walk_edges"]) for row in pair]
            assert edges == sorted(edges)
            for query in ("ground_0", "ground_1"):
                for attachment in ("start", "goal"):
                    assert len({row[f"{query}_{attachment}_links"] for row in pair}) == 1
            assert all(row["audit_passed"] == "True" for row in pair)

    doorway = [row for row in rows if row["room"] == "ground_only"]
    assert any(row["ground_0_length_m"] for row in doorway)


def test_study_preserves_existing_output_directory(tmp_path):
    from scripts.benchmark_stage7_walk_radius import run_study

    previous = tmp_path / "runs.csv"
    previous.write_text("previous data\n")

    with pytest.raises(FileExistsError):
        run_study(tmp_path, seeds=(0,))

    assert previous.read_text() == "previous data\n"
