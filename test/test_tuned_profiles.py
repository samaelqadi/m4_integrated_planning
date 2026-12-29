from pathlib import Path

import pytest

from m4_planning_core.generation import Profile, ProfileSettings
from m4_planning_core.tuned_profiles import load_profiles, profile_settings

SPEC = load_profiles(Path(__file__).parents[1] / "config/profiles/real_scale.yaml")


def test_roles():
    assert (SPEC["main"], SPEC["validation"], SPEC["alternative"]) == ("I", "A", "F")
    assert Profile.DEFAULT == SPEC["main"]


@pytest.mark.parametrize("profile", ["I", "A", "F"])
def test_every_profile_loads(profile):
    settings = profile_settings(SPEC, profile)
    assert settings.flight_probe_limit == 16000
    assert settings.transitions != ProfileSettings().transitions


def test_validation_is_a_lattice_and_the_others_are_sampled():
    assert profile_settings(SPEC, Profile.VALIDATION_BASELINE).ground_lattice_spacing_m == .258
    assert profile_settings(SPEC, "I").ground_lattice_spacing_m is None


def test_defaults_keep_the_original_behaviour():
    settings = ProfileSettings()
    assert settings.ground_lattice_spacing_m is None and settings.flight_lattice_spacing_m is None
    assert settings.flight_probe_limit == 100_000


@pytest.mark.parametrize("profile", ["I", "A", "F"])
def test_example_builds_a_walking_and_flying_graph(profile):
    from examples.build_graph import main

    graph = main(profile)
    nodes = list(graph.nodes.values()) if hasattr(graph.nodes, "values") else list(graph.nodes)
    assert len({n.mode for n in nodes}) >= 2
    assert len(graph.edges) > 0
