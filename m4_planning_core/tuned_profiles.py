"""Build a GraphGenerator from a settings file, so tuned values live outside the code."""

import math

import yaml

from .generation import GraphGenerator, Profile, ProfileSettings
from .landing_search import LandingSearchOptions
from .multimodal_heading import TransitionPolicy
from .sampling_options import BridgeOptions, prm_star_coefficient


def load_profiles(path):
    with open(path, encoding="utf-8") as stream:
        spec = yaml.safe_load(stream)
    for role in ("main", "validation", "alternative"):
        if spec[role] not in spec["profiles"]:
            raise ValueError(f"{role} names a profile that is not in the file")
    return spec


def profile_settings(spec, profile):
    name = Profile(profile).value
    entry, shared = spec["profiles"][name], spec["shared"]
    values = dict(transitions=TransitionPolicy(**entry["transitions"]),
                  attempt_ceiling=shared["attempt_ceiling"], flight_probe_limit=shared["flight_probe_limit"])
    if shared.get("landing_search"):
        values["landing_search"] = LandingSearchOptions(**shared["landing_search"])
    if "lattice" in entry:
        ground, flight = entry["lattice"]["ground"], entry["lattice"]["flight"]
        values |= dict(ground_lattice_spacing_m=ground["spacing"], ground_lattice_phase=ground["phase"],
                       flight_lattice_spacing_m=flight["spacing"], flight_lattice_phase=flight["phase"],
                       flight_lattice_ratio=flight["connection_ratio"])
        return ProfileSettings(**values)
    for mode, dimension, unit in (("ground", 2, "attempts_per_m2"), ("flight", 3, "attempts_per_m3")):
        part, density = entry[mode], shared[f"{mode}_attempt_density"]
        growth = prm_star_coefficient(dimension)
        values |= {
            f"{mode}_spacing_m": part["spacing"], f"{mode}_degree": part["degree"],
            f"{mode}_radius_cap_m": part["radius_cap"], f"{mode}_k": part["k"],
            f"{mode}_check_budget": math.ceil(part["k"] * part["budget_ratio"]),
            f"{mode}_degree_growth": growth, f"{mode}_k_growth": growth,
            f"{mode}_bridge": BridgeOptions(part["bridge"], *shared["bridge_sigma_and_cap"]),
            f"{mode}_{unit}": max(density["minimum"], density["per_spacing"] / part["spacing"] ** dimension),
        }
    return ProfileSettings(**values)


def tuned_generator(map_id, config, path, *, profile=None, seed=7, rotation_enabled=True):
    """`profile` defaults to the file's main choice."""
    spec = load_profiles(path)
    profile = spec["main"] if profile is None else profile
    return GraphGenerator(map_id, config, profile=profile, seed=seed, settings=profile_settings(spec, profile),
                          rotation_enabled=rotation_enabled)
