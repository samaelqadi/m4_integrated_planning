"""Development authorization fixture regression checks."""
from types import SimpleNamespace

import numpy as np

from scripts.qualify_reconnaissance_flight import ReconnaissanceObservation, edge_chain, shortest_paths
from scripts.integrated_mission_smoke import NodeMode


def test_terminal_review_requires_novel_evidence_or_viewpoint():
    recon = ReconnaissanceObservation(None, True)
    recon.alignment_retried = True
    observed = SimpleNamespace(occupancy=np.array([[0, 1, -1], [0, 1, -1]]),
                               airspace=SimpleNamespace(occupancy=np.zeros((2, 2, 3))))
    pose = (0.5, 0.5, 0., 0., NodeMode.WALK)
    assert recon.retry_alignment(observed, pose)
    assert not recon.retry_alignment(observed, pose)
    recon.visited.add((0.5, 0.5, 0.5))
    assert recon.retry_alignment(observed, pose)
    assert not recon.retry_alignment(observed, pose)


def test_sortie_targets_ignore_padding_and_certified_exclusions():
    recon = ReconnaissanceObservation(None, True)
    recon.origin_padding_cells = 1
    recon.rescue_exclusions = (np.array([[True, False]], dtype=bool),
                               np.array([[[True, False]]], dtype=bool))
    observed = SimpleNamespace(occupancy=np.array([[-1, -1, -1]]),
        geometry=SimpleNamespace(resolution_m=1., origin_x_m=-1., origin_y_m=0.),
        airspace=SimpleNamespace(occupancy=np.array([[[-1, -1]]]),
            geometry=SimpleNamespace(resolution_m=1., origin_xyz_m=np.zeros(3))))
    targets = recon._unknown_far_side(observed, 0., all_sides=True)
    np.testing.assert_array_equal(targets, [[1.5, .5, 0.], [1.5, .5, .5]])


def test_return_route_uses_weighted_directed_edges():
    costs, previous = shortest_paths({1: [(2, 10, 9.), (3, 11, 1.)],
                                      3: [(2, 12, 1.)]}, {1})
    assert costs[2] == 2.
    assert edge_chain(previous, 2) == ([12, 11], 1)
