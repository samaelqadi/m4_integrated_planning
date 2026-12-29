from dataclasses import replace
import json
from pathlib import Path

import pytest

from m4_planning_core.generation import GraphGenerator, Profile, ProfileSettings
from m4_planning_core.graph import NodeMode
from m4_planning_core.multimodal import build_multimodal_graph
from m4_planning_core.multimodal_heading import TransitionPolicy
from m4_planning_core.overhead import OverheadWalk
from m4_planning_core.robot_geometry import RobotGeometry, build_robot_config, load_robot_geometry
from m4_planning_core.test_rooms import GroundRoom
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from m4_planning_core.airspace import Airspace, VoxelGeometry, VoxelOccupancy
from m4_planning_core.transition_fixtures import TEST_LIMITS
from scripts.geometry_legacy_fingerprint import fingerprints
import numpy as np


def config(robot, **kwargs):
    return build_robot_config(robot, max_support_variation_m=.03, max_step_height_m=.08, **kwargs)


def room(width=1.5):
    return GroundRoom("room", AnalyticSpace(Box((0,0),(2.,width))), .125,
                      config(RobotGeometry(.4,.3,.2,.025)).walk, ()).to_world()


def aerial(world, code=VoxelOccupancy.FREE):
    geometry = VoxelGeometry((8,12,16),.125,(0,0,0),"test")
    occupancy = np.full(geometry.shape_zyx,code,dtype=np.int8)
    return replace(world,frame_id="test",airspace=Airspace(geometry,occupancy))


def test_legacy_profiles_reproduce_exact_records():
    expected = json.loads(Path("artifacts/robot_geometry/legacy_fingerprints.json").read_text())
    assert fingerprints() == expected


@pytest.mark.parametrize("setting,value", [("rolling_length_m",0),("rolling_width_m",float("nan")),
                                           ("rolling_height_m",-1),("safety_margin_m",0),
                                           ("flight_clearance_m",True)])
def test_invalid_geometry_names_setting(setting,value):
    with pytest.raises(ValueError,match=setting):
        replace(RobotGeometry(.4,.3,.2,.025),**{setting:value})


def test_ground_only_missing_flight_and_second_robot(tmp_path):
    r1 = load_robot_geometry("config/robots/m4.yaml")
    path = tmp_path/"other.yaml"
    path.write_text("rolling_length_m: .8\nrolling_width_m: .6\nrolling_height_m: .5\nsafety_margin_m: .05\n")
    r2 = load_robot_geometry(path)
    assert config(r1).walk.footprint_radius_m == pytest.approx(.3345997374)
    assert config(r2).walk.footprint_radius_m == pytest.approx(.55)
    world = aerial(room())
    sizes = []
    for robot in (r1,r2):
        cfg = config(robot, flight_enabled=False)
        with pytest.warns(UserWarning,match="WALK only"):
            gen = GraphGenerator("ground",cfg,profile="A")
        result = gen.update(world,map_revision=0)
        assert result.flight_sampling is None and all(s[4] is NodeMode.WALK for s in result.heading_revision.states.values())
        assert not build_multimodal_graph(world,cfg).fly_available
        sizes.append(len(result.snapshot.nodes))
    assert 0 < sizes[1] < sizes[0]


def test_transition_checks_name_invalid_setting():
    robot = RobotGeometry(.4,.3,.334,.025,.15)
    with pytest.raises(ValueError,match="takeoff.contact_body_height_m"):
        config(robot,takeoff=TEST_LIMITS,land=TEST_LIMITS)
    limits = replace(TEST_LIMITS,support_radius_m=.35,contact_body_height_m=.35,min_staging_height_m=.8)
    with pytest.raises(ValueError,match="takeoff.contact_radius_m"):
        config(robot,takeoff=limits,land=limits,staging_height_m=.9)
    limits = replace(limits,contact_radius_m=.3)
    with pytest.raises(ValueError,match="staging_height_m"):
        config(robot,takeoff=limits,land=limits)
    cfg = config(robot,takeoff=limits,land=limits,staging_height_m=.9)
    with pytest.raises(ValueError,match="transitions.height_m"):
        GraphGenerator("air",cfg)
    GraphGenerator("air",cfg,settings=ProfileSettings(transitions=TransitionPolicy(height_m=.9)))


@pytest.mark.parametrize("width,expected", [(.5,False),(.55,False),(.75,True)])
def test_turning_in_closed_passage(width,expected):
    # Install opposed walls as actual raster cells, with a centred test pose.
    # At equality the closed disk contacts both occupied cells.
    from m4_planning_core.world import GridGeometry, WorldModel, Occupancy
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator
    spacing = .025
    gap = round(width/spacing)
    cells = np.zeros((gap+2,80),dtype=np.int8)
    cells[[0,-1],:] = Occupancy.OCCUPIED
    world = WorldModel(GridGeometry(gap+2,80,spacing),np.zeros_like(cells,dtype=float),cells)
    cfg = config(RobotGeometry(.4,.3,.2,.025))
    a = HeadingGroundState(1.,(gap+2)*spacing/2,0.,0.)
    b = replace(a,yaw_rad=1.)
    assert HeadingGroundValidator(cfg.walk).check_rotation(world,a,b) is expected


@pytest.mark.parametrize("code,policy,expected", [
    (VoxelOccupancy.FREE,"known_free",True),
    (VoxelOccupancy.OCCUPIED,"occupied",False),
    (VoxelOccupancy.UNKNOWN,"occupied",True),
    (VoxelOccupancy.UNKNOWN,"known_free",False),
    (VoxelOccupancy.OCCUPIED,"off",True),
])
def test_overhead_policy(code,policy,expected):
    cfg = config(RobotGeometry(.4,.3,.334,.025))
    world = aerial(room(),code)
    assert OverheadWalk(cfg.walk,.334,policy).check_state(world,1.,.75).valid is expected


def test_incremental_air_change_matches_fresh_build():
    robot = load_robot_geometry("config/robots/m4.yaml")
    cfg = config(robot,flight_enabled=False,overhead_policy="occupied",node_stride_cells=2)
    clear = aerial(room())
    edited = clear.airspace.occupancy.copy()
    edited[2:4,:,7:9] = VoxelOccupancy.OCCUPIED
    blocked = replace(clear,airspace=Airspace(clear.airspace.geometry,edited))
    with pytest.warns(UserWarning,match="WALK only"):
        gen = GraphGenerator("x",cfg,profile=Profile.RESOURCE_EFFICIENT)
    before = gen.update(clear,map_revision=0)
    after = gen.update(blocked,map_revision=1)
    with pytest.warns(UserWarning,match="WALK only"):
        fresh = GraphGenerator("x",cfg,profile=Profile.RESOURCE_EFFICIENT).update(blocked,map_revision=1)
    assert len(after.snapshot.nodes)<len(before.snapshot.nodes)
    assert set(after.heading_revision.states.values())==set(fresh.heading_revision.states.values())
    assert {e for _,_,e in after.heading_revision.edges.values()}=={e for _,_,e in fresh.heading_revision.edges.values()}
    restored = gen.update(clear,map_revision=2)
    assert set(restored.heading_revision.states.values())==set(before.heading_revision.states.values())


def test_overhead_blocks_mid_edge_with_clear_endpoints():
    from m4_planning_core.walk_graph import WalkNode
    cfg = config(RobotGeometry(.4,.3,.334,.025))
    world = aerial(room())
    occupancy = world.airspace.occupancy.copy()
    occupancy[2,6,8] = VoxelOccupancy.OCCUPIED
    world = replace(world,airspace=Airspace(world.airspace.geometry,occupancy))
    check = OverheadWalk(cfg.walk,.334,"occupied")
    a,b = WalkNode(0,6,3,.4,.8,0),WalkNode(1,6,12,1.6,.8,0)
    assert check.check_state(world,a.x_m,a.y_m).valid
    assert check.check_state(world,b.x_m,b.y_m).valid
    assert not check.check_motion(world,a,b)


def test_overhead_missing_data_is_reported_and_known_free_fails_closed():
    cfg = config(RobotGeometry(.4,.3,.334,.025),overhead_policy="known_free")
    with pytest.warns(UserWarning,match="WALK only"):
        gen = GraphGenerator("floor",cfg,profile="A")
    with pytest.warns(UserWarning,match="No overhead observations"):
        result = gen.update(room(),map_revision=0)
    assert not result.snapshot.nodes
