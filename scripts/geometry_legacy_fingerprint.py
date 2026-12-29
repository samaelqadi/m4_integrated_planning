"""Fingerprint baseline public records, including IDs and motion features."""
import hashlib
import json

from m4_planning_core.generation import GraphGenerator, Profile
from scripts.benchmark_mission6 import replay


def fingerprints():
    env = replay()[1]
    results = {}
    for profile in Profile:
        result = GraphGenerator("geometry-regression", env.config, profile=profile, seed=43).update(
            env.observed_world(), map_revision=0)
        graph = result.to_graph()
        revision = result.heading_revision
        records = (sorted(graph.nodes.items()), sorted(graph.edges.items()),
                   sorted(revision.states.items()), sorted(revision.edges.items()))
        results[profile.value] = hashlib.sha256(repr(records).encode()).hexdigest()
    return results


if __name__ == "__main__":
    print(json.dumps(fingerprints(), sort_keys=True))
