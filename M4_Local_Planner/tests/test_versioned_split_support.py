import json
from collections import Counter
from pathlib import Path

import pytest

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import (
    CAMPAIGN_SPLITS,
    LOCKED_SPLITS,
    PRIMARY_SPLITS,
    generate_dataset,
    stream_seed,
)
from scripts.run_campaign import source_hash, verify_locked_freeze


def test_versioned_split_sizes_families_and_keys_are_disjoint():
    split_pairs = (
        ("development", "development_v2", 120),
        ("validation", "validation_v2", 40),
    )
    all_versioned_ids = set()
    for parent_name, versioned_name, expected_size in split_pairs:
        parent = generate_dataset(parent_name)
        versioned = generate_dataset(versioned_name)
        assert len(parent) == len(versioned) == expected_size
        assert Counter(case.family for case in versioned) == Counter(
            case.family for case in parent)
        assert all(case.split == versioned_name for case in versioned)
        assert {case.case_id for case in parent}.isdisjoint(
            case.case_id for case in versioned)
        assert not (all_versioned_ids & {case.case_id for case in versioned})
        all_versioned_ids.update(case.case_id for case in versioned)

        for case in versioned:
            assert stream_seed(parent_name, case.index, case.family, "geometry") != \
                stream_seed(versioned_name, case.index, case.family, "geometry")

    seed_manifest = json.loads((Path(__file__).resolve().parents[1] /
                                "seed_manifest.json").read_text(encoding="utf-8"))
    # Regression tests must not instantiate the reserved locked environments.
    for parent,versioned,count in (("standard_locked","standard_v2_locked",80),
                                   ("ood_locked","ood_v2_locked",40)):
        assert seed_manifest[parent]["environments"] == count
        assert seed_manifest[versioned]["environments"] == count
        assert seed_manifest[versioned]["parent_split"] == parent
    assert seed_manifest["standard_locked"]["materialized"] is True
    assert seed_manifest["standard_locked"]["exposed_historical"] is True
    assert seed_manifest["ood_locked"]["materialized"] is True
    assert seed_manifest["ood_locked"]["exposed_historical"] is True
    assert seed_manifest["standard_v2_locked"]["materialized"] is False
    assert seed_manifest["ood_v2_locked"]["materialized"] is False
    assert seed_manifest["versioned_final_locked_splits_materialized"] is False


def test_cli_split_sets_include_versioned_primary_and_locked_cohorts():
    assert set(CAMPAIGN_SPLITS) == {
        "development", "validation", "standard_locked", "ood_locked",
        "development_v2", "validation_v2", "standard_v2_locked", "ood_v2_locked",
    }
    assert set(PRIMARY_SPLITS) == {
        "development", "validation", "development_v2", "validation_v2",
    }
    assert set(LOCKED_SPLITS) == {
        "standard_locked", "ood_locked", "standard_v2_locked", "ood_v2_locked",
    }


def test_versioned_locked_freeze_can_use_separate_manifest(tmp_path):
    freeze_path = tmp_path / "freeze_manifest_v2.json"
    record = {
        "freeze_id": "test-only-versioned-freeze",
        "source_sha256": source_hash(),
        "candidate_methods": list(LocalPlanner.METHODS),
        "locked_splits": ["standard_v2_locked", "ood_v2_locked"],
        "locked_evaluation_authorized": True,
        "frozen_parameters": {
            "rotation_conditions": ["enabled", "disabled"],
            "rotation_cost_per_rad": 0.5,
            "mpc_model_variant": "nominal",
            "local_retries_per_ticket": 5,
        },
    }
    freeze_path.write_text(json.dumps(record), encoding="utf-8")
    output = tmp_path / "standard_v2_locked.jsonl"

    verify_locked_freeze("standard_v2_locked", output, freeze_path, 0.5,
                         list(LocalPlanner.METHODS), ["enabled", "disabled"])

    audit_path = output.with_suffix(output.suffix + ".freeze.json")
    audit = json.loads(audit_path.read_text(encoding="utf-8"))
    assert audit["freeze_manifest"] == str(freeze_path)
    assert audit["freeze_record"] == record


@pytest.mark.parametrize(
    "split,methods,rotations,expected_reason",
    (
        ("standard_v2_locked", ["teb_style_elastic_band"],
         ["enabled", "disabled"], "requested methods differ"),
        ("standard_v2_locked", None, ["disabled", "enabled"],
         "requested rotations differ"),
        ("ood_v2_locked", None, ["enabled", "disabled"],
         "split is not authorized"),
    ),
)
def test_versioned_locked_freeze_rejects_changed_method_rotation_or_split(
        tmp_path, split, methods, rotations, expected_reason):
    freeze_path = tmp_path / "freeze_manifest_v2.json"
    record = {
        "freeze_id": "test-only-versioned-freeze",
        "source_sha256": source_hash(),
        "candidate_methods": list(LocalPlanner.METHODS),
        "locked_splits": ["standard_v2_locked"],
        "locked_evaluation_authorized": True,
        "frozen_parameters": {
            "rotation_conditions": ["enabled", "disabled"],
            "rotation_cost_per_rad": 0.5,
            "mpc_model_variant": "nominal",
            "local_retries_per_ticket": 5,
        },
    }
    freeze_path.write_text(json.dumps(record), encoding="utf-8")
    requested_methods = list(LocalPlanner.METHODS) if methods is None else methods

    with pytest.raises(SystemExit, match=expected_reason):
        verify_locked_freeze(split, tmp_path / "refused.jsonl", freeze_path, 0.5,
                             requested_methods, rotations)


def test_versioned_locked_freeze_rejects_changed_mpc_model_variant(tmp_path):
    freeze_path = tmp_path / "freeze_manifest_v2.json"
    record = {
        "freeze_id": "test-only-versioned-freeze",
        "source_sha256": source_hash(),
        "candidate_methods": list(LocalPlanner.METHODS),
        "locked_splits": ["standard_v2_locked"],
        "locked_evaluation_authorized": True,
        "frozen_parameters": {
            "rotation_conditions": ["enabled", "disabled"],
            "rotation_cost_per_rad": 0.5,
            "mpc_model_variant": "nominal",
            "local_retries_per_ticket": 5,
        },
    }
    freeze_path.write_text(json.dumps(record), encoding="utf-8")

    with pytest.raises(SystemExit, match="MPC model variant differs"):
        verify_locked_freeze("standard_v2_locked", tmp_path / "refused.jsonl",
            freeze_path, 0.5, list(LocalPlanner.METHODS),
            ["enabled", "disabled"], "speed_minus_25_percent")
