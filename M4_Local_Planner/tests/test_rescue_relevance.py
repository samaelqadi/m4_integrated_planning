"""Rescue relevance is separate from occupancy and movement authorization."""
import numpy as np
import pytest

from scripts.rescue_relevance import RescueTargetModel, certified_non_target_cells, relevant_unknown


def test_small_certified_pocket_excluded_but_larger_pocket_retained():
    solid=np.ones((24,24),dtype=bool)
    solid[4,4]=False
    solid[12:20,12:20]=False
    excluded=certified_non_target_cells(solid,.05)
    assert excluded[4,4]
    assert not excluded[15,15]
    assert not np.any(excluded & solid)
    occupancy=np.where(solid,1,-1)
    original=occupancy.copy()
    targets=relevant_unknown(occupancy,excluded)
    assert not targets[4,4] and targets[15,15]
    np.testing.assert_array_equal(occupancy,original)


def test_unknown_or_uncertified_geometry_never_justifies_exclusion():
    no_certificates=np.zeros((20,20),dtype=bool)
    assert not certified_non_target_cells(no_certificates,.05).any()
    solid=np.ones((12,12),dtype=bool)
    solid[0:3,5:8]=False
    excluded=certified_non_target_cells(solid,.05)
    # The model leaves the outside of the map optimistic.
    assert not excluded[0,6]
    assert not certified_non_target_cells(solid,.05,RescueTargetModel(geometry_uncertainty_m=.10)).any()


def test_air_voxel_exclusion_and_shape_validation():
    solid=np.ones((12,12,12),dtype=bool)
    solid[4,4,4]=False
    assert certified_non_target_cells(solid,.05)[4,4,4]
    with pytest.raises(ValueError,match="match"):
        relevant_unknown(np.full((2,2),-1),np.zeros((3,3),dtype=bool))


def test_unverified_mapping_exclusion_cannot_complete_mission():
    pytest.importorskip("integration.stack")
    from scripts import integrated_mission_smoke as smoke
    env=next(e for e in smoke.environments(splits=("development",))
             if e.name=="open_room_development")
    shape=env.observed_world().occupancy.shape
    with pytest.raises(ValueError,match="failed independent certification"):
        smoke.run_full_mission("open_room",environment=env,panoramic_observation=True,
            mapping_viewpoints=True,max_decisions=None,measure_python_peak=False,
            rescue_exclusion_provider=lambda observed:(np.ones(shape,dtype=bool),),
            rescue_oracle_exclusions=(np.zeros(shape,dtype=bool),))
