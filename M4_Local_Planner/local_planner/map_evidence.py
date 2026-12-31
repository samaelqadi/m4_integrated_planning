"""Convert a simulated observed occupancy map into typed Local Planner evidence.

The adapter sees only the censored occupancy grid passed by the mapping
provider. Unobserved cells remain unknown; no ground-truth field is accepted.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random

from .contracts import Box, GlobalEdgeTicket, Mode, ObservationEvidence


@dataclass(slots=True)
class MapEvidenceAdapter:
    obstacle_detection_probability: float = .95
    false_positive_probability: float = .005
    obstacle_uncertainty_m: float = .025
    counters: dict[str,int] | None = None

    def __post_init__(self):
        if not 0<=self.obstacle_detection_probability<=1:
            raise ValueError("invalid obstacle detection probability")
        if not 0<=self.false_positive_probability<=1:
            raise ValueError("invalid false positive probability")
        if not math.isfinite(self.obstacle_uncertainty_m) or self.obstacle_uncertainty_m<0:
            raise ValueError("invalid obstacle uncertainty")
        if self.counters is None:
            self.counters={"evidence_cells_processed":0,"evidence_obstacle_runs":0,
                           "evidence_unknown_runs":0,"evidence_missed_obstacles":0,
                           "evidence_false_positives":0,"evidence_builds":0}

    @staticmethod
    def _rle_row(row, *, detection_rng, false_positive_rng,
                 detection_probability, false_positive_probability, counters):
        """Return (unknown runs, occupied runs) for one censored map row."""
        runs={-1:[],1:[]}
        start=0
        state=0
        processed=0
        for index,raw in enumerate(row):
            value=int(raw)
            counters["evidence_cells_processed"]+=1
            if value>0 and detection_rng.random()>detection_probability:
                value=-1
                counters["evidence_missed_obstacles"]+=1
            elif value==0 and false_positive_rng.random()<false_positive_probability:
                value=1
                counters["evidence_false_positives"]+=1
            current=-1 if value<0 else 1 if value>0 else 0
            if current!=state:
                if state:
                    runs[state].append((start,index))
                state,start=current,index
            processed=index+1
        if state:
            runs[state].append((start,processed))
        return runs[-1],runs[1]

    def build(self, world, ticket: GlobalEdgeTicket, *, sensor_tick: int,
              localization_sigma_m: tuple[float,float,float],
              detection_rng: random.Random, false_positive_rng: random.Random,
              mode_override: Mode | None = None) -> ObservationEvidence:
        return self.build_snapshot(world,graph_id=ticket.graph_id,frame_id=ticket.frame_id,
            map_revision=ticket.map_revision,source_pose=ticket.source,sensor_tick=sensor_tick,
            localization_sigma_m=localization_sigma_m,detection_rng=detection_rng,
            false_positive_rng=false_positive_rng,mode_override=mode_override)

    def build_snapshot(self,world,*,graph_id,frame_id,map_revision,source_pose,sensor_tick,
                       localization_sigma_m,detection_rng,false_positive_rng,mode_override=None):
        """Publish observed evidence for advisory provider queries without a ticket."""
        mode=source_pose.mode if mode_override is None else mode_override
        if mode is Mode.WALK:
            geometry=world.geometry
            occupancy=world.occupancy
            rows,cols=len(occupancy),len(occupancy[0]) if len(occupancy) else 0
            if rows==0 or cols==0:
                known=(); obstacles=(); unknown=()
            else:
                resolution=float(geometry.resolution_m)
                ox,oy=float(geometry.origin_x_m),float(geometry.origin_y_m)
                elevations=world.elevation_m
                finite=(float(v) for row in elevations for v in row
                        if v is not None and math.isfinite(float(v))) if elevations is not None else iter((0.0,))
                values=tuple(finite)
                zlo=(min(values)-1.0) if values else -1.0
                # The ground map constrains the walking body and transition
                # contact band. Air clearance is supplied by the separate voxel map.
                obstacle_top=(max(values)+.45) if values else .45
                known_top=obstacle_top+.35
                known=(Box((ox,oy,zlo),(ox+cols*resolution,oy+rows*resolution,known_top),
                           "observed_ground_map_bounds"),)
                obstacles=[]; unknown=[]
                for iy,row in enumerate(occupancy):
                    unknown_runs,obstacle_runs=self._rle_row(row,
                        detection_rng=detection_rng,false_positive_rng=false_positive_rng,
                        detection_probability=self.obstacle_detection_probability,
                        false_positive_probability=self.false_positive_probability,
                        counters=self.counters)
                    for start,end in unknown_runs:
                        unknown.append(Box((ox+start*resolution,oy+iy*resolution,zlo),
                                           (ox+end*resolution,oy+(iy+1)*resolution,obstacle_top),
                                           f"ground_unknown_{iy}_{start}_{end}"))
                    for start,end in obstacle_runs:
                        obstacles.append(Box((ox+start*resolution,oy+iy*resolution,zlo),
                                             (ox+end*resolution,oy+(iy+1)*resolution,obstacle_top),
                                             f"ground_obstacle_{iy}_{start}_{end}"))
        else:
            if world.airspace is None:
                known=(); obstacles=(); unknown=()
            else:
                geometry=world.airspace.geometry
                occupancy=world.airspace.occupancy
                nz,ny,nx=len(occupancy),len(occupancy[0]),len(occupancy[0][0])
                resolution=float(geometry.resolution_m)
                ox,oy,oz=(float(v) for v in geometry.origin_xyz_m)
                known=(Box((ox,oy,oz),(ox+nx*resolution,oy+ny*resolution,
                                       oz+nz*resolution),"observed_flight_map_bounds"),)
                obstacles=[]; unknown=[]
                for iz,layer in enumerate(occupancy):
                    for iy,row in enumerate(layer):
                        unknown_runs,obstacle_runs=self._rle_row(row,
                            detection_rng=detection_rng,false_positive_rng=false_positive_rng,
                            detection_probability=self.obstacle_detection_probability,
                            false_positive_probability=self.false_positive_probability,
                            counters=self.counters)
                        for start,end in unknown_runs:
                            unknown.append(Box((ox+start*resolution,oy+iy*resolution,
                                                oz+iz*resolution),
                                               (ox+end*resolution,oy+(iy+1)*resolution,
                                                oz+(iz+1)*resolution),
                                               f"flight_unknown_{iz}_{iy}_{start}_{end}"))
                        for start,end in obstacle_runs:
                            obstacles.append(Box((ox+start*resolution,oy+iy*resolution,
                                                  oz+iz*resolution),
                                                 (ox+end*resolution,oy+(iy+1)*resolution,
                                                  oz+(iz+1)*resolution),
                                                 f"flight_obstacle_{iz}_{iy}_{start}_{end}"))
        self.counters["evidence_obstacle_runs"]+=len(obstacles)
        self.counters["evidence_unknown_runs"]+=len(unknown)
        self.counters["evidence_builds"]+=1
        return ObservationEvidence(graph_id,frame_id,map_revision,
            map_revision,sensor_tick,sensor_tick,tuple(known),tuple(obstacles),
            tuple(unknown),(),tuple(float(v) for v in localization_sigma_m),
            self.obstacle_uncertainty_m,None,source_pose.yaw_rad,None,math.tau,False)
