"""Paired synthetic missions with named, independent random streams."""
from __future__ import annotations

from dataclasses import dataclass, replace
import hashlib
import math
import random

from .contracts import (BodyEnvelope, Box, Capabilities, DynamicTrack, Mode, Movement,
                        ObservationEvidence, Outcome, Pose, RobotGeometry)
from .providers import FaultPlan

MASTER_SEED = 433455
# Fixture pose conventions. WALK z is the support plane and FLY z is the box
# midpoint. The transformation bounds below are synthetic simulation inputs.
# They are not inferred from the two mechanical drawings.
M4_DRAWING_GEOMETRY = RobotGeometry(
    reference_id="m4-drawings-simulation-walk-base-fly-center",
    rolling=BodyEnvelope((-.234, -.195, 0.), (.234, .195, .334)),
    flying=BodyEnvelope((-.234, -.2685, -.141), (.234, .2685, .141)),
)
M4_SIMULATION_GEOMETRY = replace(
    M4_DRAWING_GEOMETRY,
    reference_id="m4-drawings-simulation-with-synthetic-transform-v1",
    takeoff=BodyEnvelope((-.29, -.32, -.18), (.29, .32, .38)),
    land=BodyEnvelope((-.30, -.33, -.19), (.30, .33, .39)),
)
DEV_FAMILIES = ("open_room", "corridor", "branch_loop", "cluttered_walk",
                "fly_corridor", "fly_crossing", "authorized_transition")
VALIDATION_FAMILIES = ("uneven_terrain", "occluded_rooms")
STANDARD_LOCKED_FAMILIES = ("narrow_passage", "dead_end", "room_loop", "single_level_flight")
OOD_FAMILIES = ("multilevel_flight", "restricted_transition")
CAMPAIGN_SPLITS = ("development", "validation", "standard_locked", "ood_locked",
                   "development_v2", "validation_v2", "standard_v2_locked",
                   "ood_v2_locked")
PRIMARY_SPLITS = ("development", "validation", "development_v2", "validation_v2")
LOCKED_SPLITS = ("standard_locked", "ood_locked", "standard_v2_locked", "ood_v2_locked")


def stream_seed(split: str, case_index: int, family: str, stream_name: str) -> int:
    raw=f"{MASTER_SEED}|{split}|{case_index}|{family}|{stream_name}".encode()
    return int.from_bytes(hashlib.sha256(raw).digest()[:8],"big")


def rng_for(split, case_index, family, stream_name):
    return random.Random(stream_seed(split,case_index,family,stream_name))


def _clip(lo,hi,low,high): return min(high,max(low,hi)), min(high,max(low,lo))


def _subtract_box(source: Box, blocker: Box) -> tuple[Box,...]:
    """Return disjoint source AABBs with the blocker volume removed."""
    low=tuple(max(a,b) for a,b in zip(source.low,blocker.low))
    high=tuple(min(a,b) for a,b in zip(source.high,blocker.high))
    if any(a>=b for a,b in zip(low,high)):
        return (source,)
    pieces=[]
    def add(lo,hi):
        if all(a<b for a,b in zip(lo,hi)):
            pieces.append(Box(tuple(lo),tuple(hi),"known_free"))
    left_x=math.nextafter(low[0],-math.inf)
    right_x=math.nextafter(high[0],math.inf)
    add(source.low,(left_x,source.high[1],source.high[2]))
    add((right_x,source.low[1],source.low[2]),source.high)
    mid_x_low=max(source.low[0],low[0])
    mid_x_high=min(source.high[0],high[0])
    lower_y=math.nextafter(low[1],-math.inf)
    upper_y=math.nextafter(high[1],math.inf)
    add((mid_x_low,source.low[1],source.low[2]),
        (mid_x_high,lower_y,source.high[2]))
    add((mid_x_low,upper_y,source.low[2]),
        (mid_x_high,source.high[1],source.high[2]))
    lower_z=math.nextafter(low[2],-math.inf)
    upper_z=math.nextafter(high[2],math.inf)
    add((mid_x_low,max(source.low[1],low[1]),source.low[2]),
        (mid_x_high,min(source.high[1],high[1]),lower_z))
    add((mid_x_low,max(source.low[1],low[1]),upper_z),
        (mid_x_high,min(source.high[1],high[1]),source.high[2]))
    return tuple(pieces)


def _inflate_box(box: Box, margin: float) -> Box:
    return Box(tuple(value-margin for value in box.low),
               tuple(value+margin for value in box.high),box.source_id)


def _merge_adjacent_boxes(regions: list[Box], axis: int) -> list[Box]:
    other=tuple(index for index in range(3) if index!=axis)
    groups={}
    for region in regions:
        key=tuple((region.low[index],region.high[index]) for index in other)
        groups.setdefault(key,[]).append(region)
    merged=[]
    for values in groups.values():
        values.sort(key=lambda box:(box.low[axis],box.high[axis]))
        current=values[0]
        for candidate in values[1:]:
            # Adjacent representable intervals have no representable point
            # between them. Merging them keeps the complement compact while
            # preserving every positive-volume exclusion.
            if math.nextafter(current.high[axis],math.inf)>=candidate.low[axis]:
                high=list(current.high); high[axis]=max(high[axis],candidate.high[axis])
                current=Box(current.low,tuple(high),"known_free")
            else:
                merged.append(current)
                current=candidate
        merged.append(current)
    return merged


def _compact_box_union(regions: list[Box]) -> list[Box]:
    while True:
        previous=len(regions)
        for axis in range(3):
            regions=_merge_adjacent_boxes(regions,axis)
        if len(regions)==previous:
            return regions


def _consistent_known_free(known: tuple[Box,...], unknown: tuple[Box,...],
                           occupied: tuple[Box,...]) -> tuple[Box,...]:
    free=list(known)
    for blocker in (*unknown,*occupied):
        next_free=[]
        for region in free:
            next_free.extend(_subtract_box(region,blocker))
            if len(next_free)>8192:
                return ()
        free=_compact_box_union(next_free)
    return tuple(free)


@dataclass(frozen=True, slots=True)
class SensorConfig:
    range_m: float
    fov_rad: float
    resolution_m: float
    min_range_m: float
    detection_probability: float
    measurement_sigma_m: float
    max_track_age_ticks: int
    untracked_motion_speed_bound_mps: float = 0.0
    untracked_motion_acceleration_bound_mps2: float = 0.0
    near_range_m: float = 0.0

    def __post_init__(self):
        if (not math.isfinite(self.range_m) or self.range_m<=0 or
                not math.isfinite(self.fov_rad) or not 0<self.fov_rad<=math.tau or
                not math.isfinite(self.resolution_m) or self.resolution_m<=0 or
                not math.isfinite(self.min_range_m) or not 0<=self.min_range_m<self.range_m or
                not 0<=self.detection_probability<=1 or
                not math.isfinite(self.measurement_sigma_m) or self.measurement_sigma_m<0 or
                self.max_track_age_ticks<1 or
                not math.isfinite(self.untracked_motion_speed_bound_mps) or
                self.untracked_motion_speed_bound_mps<0 or
                not math.isfinite(self.untracked_motion_acceleration_bound_mps2) or
                self.untracked_motion_acceleration_bound_mps2<0 or
                not math.isfinite(self.near_range_m) or not 0<=self.near_range_m<=self.range_m):
            raise ValueError("invalid synthetic sensor configuration")


@dataclass(frozen=True, slots=True)
class Scenario:
    case_id: str
    split: str
    family: str
    index: int
    mode: Mode
    workspace: Box
    obstacles_truth: tuple[Box,...]
    dynamic_truth: tuple[DynamicTrack,...]
    start: Pose
    targets: tuple[Pose,...]
    sensor: SensorConfig
    base_capabilities: Capabilities
    faults: FaultPlan
    terrain_slope_rad: float = 0.0
    occlusion_regions: tuple[Box,...] = ()
    transition_case: bool = False
    authorized_transition: bool = True

    def height_at(self,x,y):
        if self.mode is Mode.FLY:
            return 0.0
        ripple=.06*math.sin(.8*x+0.4*y) if self.family=="uneven_terrain" else 0.0
        return self.terrain_slope_rad*x+ripple

    def capabilities(self, rotation_enabled: bool) -> Capabilities:
        c=self.base_capabilities
        movements=set(c.movement_types)
        if rotation_enabled:
            movements.add(Movement.ROTATE)
        else:
            movements.discard(Movement.ROTATE)
        return replace(c, movement_types=frozenset(movements), can_rotate=rotation_enabled,
            authorized_transition_edge_ids=c.authorized_transition_edge_ids if self.authorized_transition
                else frozenset())

    def _line_occluded(self, source: Pose, target: tuple[float,float,float], excluding: Box | None):
        # Finite samples are a synthetic ray model; reported obstacles are padded
        # by measurement uncertainty and the independent oracle remains continuous.
        delta=tuple(y-x for x,y in zip(source.xyz(),target))
        steps=max(2,math.ceil(math.dist(source.xyz(),target)/max(.05,self.sensor.resolution_m*.5)))
        for box in self.obstacles_truth:
            if box is excluding:
                continue
            for k in range(1,steps):
                f=k/steps
                p=tuple(x+f*d for x,d in zip(source.xyz(),delta))
                if all(lo <= x <= hi for x,lo,hi in zip(p,box.low,box.high)):
                    return True
        return False

    def _dropout_shadow(self, pose: Pose, bearing: float, _source_id: str,
                        unknown_margin_m: float, half_angle_rad: float = 0.0,
                        start_range_m: float | None = None,
                        end_range_m: float | None = None) -> Box | None:
        """One short, narrow no-return beam segment."""
        direction=(math.cos(bearing),math.sin(bearing),0.0)
        side=(-direction[1],direction[0],0.0)
        width=max(.025,self.sensor.resolution_m/2)
        # Keep the confirmed body outside every inflated beam box. This small
        # boundary allowance accounts for the beam's own spatial thickness;
        # it does not use the hidden hit distance.
        start=(self.sensor.min_range_m+unknown_margin_m+2*width+1e-6
               if start_range_m is None else start_range_m)
        end=self.sensor.range_m if end_range_m is None else end_range_m
        if start>=end:
            start=max(self.sensor.min_range_m+2*width+1e-6,end-width)
        angular_extent=min(math.pi/2-1e-6,max(0.0,half_angle_rad))
        points=[]
        for r in (start,end):
            center=(pose.x_m+r*direction[0],pose.y_m+r*direction[1],pose.z_m)
            beam_width=width+r*math.tan(angular_extent)
            for sign in (-1,1):
                for dz in (-width,width):
                    points.append((center[0]+sign*side[0]*beam_width,
                                   center[1]+sign*side[1]*beam_width,center[2]+dz))
        low=tuple(max(self.workspace.low[j],min(p[j] for p in points)) for j in range(3))
        high=tuple(min(self.workspace.high[j],max(p[j] for p in points)) for j in range(3))
        if any(a>b for a,b in zip(low,high)):
            return None
        # A missed return has no measured elevation or hit range. Until a
        # vertical sensor field is part of the provider contract, every height
        # along that azimuth remains unknown.
        low=(low[0],low[1],self.workspace.low[2])
        high=(high[0],high[1],self.workspace.high[2])
        # Opaque generic evidence label: never expose the hidden object's ID.
        return Box(low,high,"invalid_beam")

    def _dropout_shadows(self, pose: Pose, bearing: float, unknown_margin_m: float,
                         half_angle_rad: float, *, source_id="invalid_beam"):
        """Cover a missed-return angular sector with short radial AABB shells."""
        half_angle=min(math.pi/2-1e-6,max(0.0,half_angle_rad))
        beam_width=max(.025,self.sensor.resolution_m/2)
        # Expand the measured sector by one sensor beam at maximum range. The
        # Box contract can only express axis-aligned regions, so cover each
        # short radial shell with its exact sector AABB. A single box over the
        # full range would conceal large free areas; per-ray boxes multiplied
        # by radial slices make every collision check unnecessarily expensive.
        beam_half_angle=math.atan2(beam_width,max(self.sensor.min_range_m,self.sensor.range_m))
        half_angle=min(math.pi/2-1e-6,half_angle+beam_half_angle)
        lower_angle=bearing-half_angle
        upper_angle=bearing+half_angle
        start=self.sensor.min_range_m+unknown_margin_m+2*beam_width+1e-6
        end=self.sensor.range_m
        if start>=end:
            start=max(self.sensor.min_range_m+2*beam_width+1e-6,end-beam_width)
        radial_step=.5
        radial_count=max(1,math.ceil((end-start)/radial_step))
        critical_angles=[lower_angle,upper_angle]
        first=math.ceil(lower_angle/(math.pi/2))
        last=math.floor(upper_angle/(math.pi/2))
        critical_angles.extend(k*math.pi/2 for k in range(first,last+1))
        shadows=[]
        for segment in range(radial_count):
            lo=start+(end-start)*segment/radial_count
            hi=start+(end-start)*(segment+1)/radial_count
            points=[(pose.x_m+r*math.cos(angle),pose.y_m+r*math.sin(angle))
                    for r in (lo,hi) for angle in critical_angles]
            low=(max(self.workspace.low[0],min(point[0] for point in points)),
                 max(self.workspace.low[1],min(point[1] for point in points)),
                 self.workspace.low[2])
            high=(min(self.workspace.high[0],max(point[0] for point in points)),
                  min(self.workspace.high[1],max(point[1] for point in points)),
                  self.workspace.high[2])
            if all(a<=b for a,b in zip(low,high)):
                shadows.append(Box(low,high,source_id))
        return tuple(shadows)

    @staticmethod
    def _projected_half_angle(pose: Pose, box: Box):
        """Envelope the angular rays crossing an undetected horizontal object."""
        center_x=(box.low[0]+box.high[0])/2
        center_y=(box.low[1]+box.high[1])/2
        bearing=math.atan2(center_y-pose.y_m,center_x-pose.x_m)
        extent=0.0
        for x in (box.low[0],box.high[0]):
            for y in (box.low[1],box.high[1]):
                corner=math.atan2(y-pose.y_m,x-pose.x_m)
                extent=max(extent,abs(math.remainder(corner-bearing,math.tau)))
        return min(math.pi/2-1e-6,extent)

    def _occlusion_shadow(self, pose: Pose, returned: Box):
        """Unknown volume behind the noisy box actually returned by sensing."""
        center=tuple((a+b)/2 for a,b in zip(returned.low,returned.high))
        delta=tuple(c-p for c,p in zip(center,pose.xyz()))
        center_range=math.dist(center,pose.xyz())
        if center_range<=1e-9:
            return None
        direction=tuple(v/center_range for v in delta)
        half=tuple((b-a)/2 for a,b in zip(returned.low,returned.high))
        half_depth=sum(abs(direction[j])*half[j] for j in range(3))
        start_range=center_range+half_depth
        if start_range>=self.sensor.range_m:
            return None
        side=(-direction[1],direction[0],0.0)
        width=max(.15,half[0],half[1])
        start=tuple(center[j]+direction[j]*half_depth for j in range(3))
        end=tuple(p+direction[j]*(self.sensor.range_m-start_range)
                  for j,p in enumerate(start))
        points=[]
        for base in (start,end):
            for side_sign in (-1,1):
                for z_sign in (-1,1):
                    points.append((base[0]+side_sign*side[0]*width,
                                   base[1]+side_sign*side[1]*width,
                                   base[2]+z_sign*half[2]))
        low=tuple(max(self.workspace.low[j],min(p[j] for p in points)) for j in range(3))
        high=tuple(min(self.workspace.high[j],max(p[j] for p in points)) for j in range(3))
        if any(a>b for a,b in zip(low,high)):
            return None
        return Box(low,high,"occluded_unknown")

    def observe(self, pose: Pose, tick: int, *, map_revision: int,
                obstacle_revision: int, localization_revision: int,
                force_stale: bool = False) -> ObservationEvidence:
        low=tuple(max(w,p-self.sensor.range_m) for w,p in zip(self.workspace.low,pose.xyz()))
        high=tuple(min(w,p+self.sensor.range_m) for w,p in zip(self.workspace.high,pose.xyz()))
        if any(a>=b for a,b in zip(low,high)):
            raise ValueError("sensor range does not intersect the workspace")
        known=(Box(low,high,"synthetic_sensor_range"),)
        obstacle_rng=rng_for(self.split,self.index,self.family,f"obstacle_detection_{tick}")
        obstacle_noise_rng=rng_for(self.split,self.index,self.family,f"obstacle_measurement_{tick}")
        dynamic_rng=rng_for(self.split,self.index,self.family,f"dynamic_detection_{tick}")
        dynamic_noise_rng=rng_for(self.split,self.index,self.family,f"dynamic_measurement_{tick}")
        dynamic_order_rng=rng_for(self.split,self.index,self.family,f"dynamic_order_{tick}")
        false_positive_rng=rng_for(self.split,self.index,self.family,f"false_positive_{tick}")
        localization_rng=rng_for(self.split,self.index,self.family,f"localization_uncertainty_{tick}")
        obstacle_order_rng=rng_for(self.split,self.index,self.family,f"obstacle_order_{tick}")
        sigma=tuple(localization_rng.uniform(.005,.12) for _ in range(3))
        max_radius=max((self.base_capabilities.radius(mode) or 0.0)
                       for mode in self.base_capabilities.modes)
        unknown_margin=max_radius+max(sigma)
        observed=[]; shadows=[]
        # A sensor has its own observation order. Do not expose the hidden
        # ground-truth tuple ordering or semantic obstacle labels downstream.
        ordered_obstacles=list(self.obstacles_truth)
        obstacle_order_rng.shuffle(ordered_obstacles)
        for box in ordered_obstacles:
            center=tuple((a+b)/2 for a,b in zip(box.low,box.high))
            d=math.dist(pose.xyz(),center)
            if d > self.sensor.range_m:
                continue
            bearing=math.atan2(center[1]-pose.y_m,center[0]-pose.x_m)
            if (d > self.sensor.near_range_m and
                    abs(math.remainder(bearing-pose.yaw_rad,math.tau)) > self.sensor.fov_rad/2):
                continue
            if obstacle_rng.random()>self.sensor.detection_probability:
                shadows.extend(self._dropout_shadows(pose,bearing,unknown_margin,
                    self._projected_half_angle(pose,box)))
                continue
            if self._line_occluded(pose,center,box):
                shadows.extend(self._dropout_shadows(pose,bearing,unknown_margin,
                    self._projected_half_angle(pose,box)))
                continue
            shift=tuple(obstacle_noise_rng.gauss(0.0,self.sensor.measurement_sigma_m) for _ in range(3))
            estimate=Box(tuple(a+s for a,s in zip(box.low,shift)),
                         tuple(a+s for a,s in zip(box.high,shift)),"")
            observed.append(estimate)
            shadow=self._occlusion_shadow(pose,estimate)
            if shadow is not None:
                shadows.append(shadow)
        tracks=[]
        ordered_tracks=list(self.dynamic_truth)
        dynamic_order_rng.shuffle(ordered_tracks)
        for track in ordered_tracks:
            if tick>track.valid_through_tick:
                continue
            center=tuple(track.position[j]+track.velocity_mps[j]*(tick-track.observed_at_tick)
                         for j in range(3))
            d=math.dist(pose.xyz(),center)
            if d>self.sensor.range_m:
                continue
            bearing=math.atan2(center[1]-pose.y_m,center[0]-pose.x_m)
            if (d > self.sensor.near_range_m and
                    abs(math.remainder(bearing-pose.yaw_rad,math.tau)) > self.sensor.fov_rad/2):
                continue
            detected=dynamic_rng.random()<=self.sensor.detection_probability
            if not detected or self._line_occluded(pose,center,None):
                radius=track.radius_m+track.uncertainty_m
                projected=Box(tuple(value-radius for value in center),
                              tuple(value+radius for value in center),track.track_id)
                shadows.extend(self._dropout_shadows(pose,bearing,unknown_margin,
                    self._projected_half_angle(pose,projected),
                    source_id="untracked_dynamic"))
                continue
            pos=tuple(center[j]+dynamic_noise_rng.gauss(0,self.sensor.measurement_sigma_m) for j in range(3))
            vel=tuple(track.velocity_mps[j]+dynamic_noise_rng.uniform(-.12,.12) for j in range(3))
            tracks.append(DynamicTrack("sensor_track_pending",pos,vel,track.radius_m,
                                       track.uncertainty_m+self.sensor.measurement_sigma_m,
                                       tick,min(track.valid_through_tick,tick+self.sensor.max_track_age_ticks),
                                       velocity_uncertainty_mps=.12,
                                       acceleration_uncertainty_mps2=.08))
        if false_positive_rng.random()<.025:
            angle=pose.yaw_rad+false_positive_rng.uniform(-self.sensor.fov_rad/2,self.sensor.fov_rad/2)
            r=false_positive_rng.uniform(self.sensor.min_range_m,self.sensor.range_m)
            cx=pose.x_m+r*math.cos(angle); cy=pose.y_m+r*math.sin(angle)
            half=self.sensor.measurement_sigma_m
            if self.workspace.low[0] <= cx-half and cx+half <= self.workspace.high[0] and \
                    self.workspace.low[1] <= cy-half and cy+half <= self.workspace.high[1]:
                observed.append(Box((cx-half,cy-half,pose.z_m-half),
                                    (cx+half,cy+half,pose.z_m+half),""))
        order_rng=rng_for(self.split,self.index,self.family,f"observation_order_{tick}")
        order_rng.shuffle(observed)
        observed=[Box(item.low,item.high,f"obstacle_{i}") for i,item in enumerate(observed)]
        order_rng.shuffle(tracks)
        tracks=[DynamicTrack(f"track_{i}",item.position,item.velocity_mps,item.radius_m,
            item.uncertainty_m,item.observed_at_tick,item.valid_through_tick,
            item.velocity_uncertainty_mps,item.acceleration_uncertainty_mps2)
            for i,item in enumerate(tracks)]
        unknown=tuple(shadows); obstacles=tuple(observed)
        # Remove only sensor measurement uncertainty here. The swept-volume
        # validator later adds footprint plus localization uncertainty when
        # it checks this centerline against known-free evidence; including
        # localization in both places double-counts that margin and can make
        # an already-confirmed, truth-safe pose fall outside its own evidence.
        occupancy=[_inflate_box(box,self.sensor.measurement_sigma_m)
                   for box in obstacles]
        # A detected mover occupies its measured body volume at this sensor
        # tick. Keep that volume out of simultaneous free-space evidence.
        for track in tracks:
            # Motion Control's trajectory check adds the robot footprint and
            # localization margin separately, so occupancy carries only the
            # measured track body and track uncertainty.
            radius=track.radius_m+track.uncertainty_m
            occupancy.append(Box(tuple(value-radius for value in track.position),
                                 tuple(value+radius for value in track.position),
                                 "tracked_dynamic"))
        known_free=_consistent_known_free(known,unknown,tuple(occupancy))
        return ObservationEvidence(graph_id=self.case_id,frame_id="map",map_revision=map_revision,
            obstacle_revision=obstacle_revision,localization_revision=localization_revision,
            sensor_tick=tick,known_free_regions=known_free,observed_obstacles=obstacles,
            unknown_regions=unknown,dynamic_tracks=tuple(tracks),
            localization_sigma_m=sigma,obstacle_uncertainty_m=self.sensor.measurement_sigma_m,
            sensor_origin=pose.xyz(),sensor_yaw_rad=pose.yaw_rad,
            sensor_range_m=self.sensor.range_m,sensor_fov_rad=self.sensor.fov_rad,
            sensor_near_range_m=self.sensor.near_range_m,
            stale=force_stale,
            untracked_motion_speed_bound_mps=self.sensor.untracked_motion_speed_bound_mps,
            untracked_motion_acceleration_bound_mps2=
                self.sensor.untracked_motion_acceleration_bound_mps2)

    def visible_free_cells(self, pose: Pose):
        """Ground-truth frustum visibility, before stochastic sensor loss."""
        step=.5
        cells=set()
        xs=[]; x=self.workspace.low[0]+step/2
        while x<self.workspace.high[0]: xs.append(x); x+=step
        ys=[]; y=self.workspace.low[1]+step/2
        while y<self.workspace.high[1]: ys.append(y); y+=step
        zs=[0.0] if pose.mode is Mode.WALK else [self.workspace.low[2]+step/2+i*step
              for i in range(max(1,int((self.workspace.high[2]-self.workspace.low[2])/step)))]
        for ix,x in enumerate(xs):
            for iy,y in enumerate(ys):
                for iz,z in enumerate(zs):
                    point=(x,y,self.height_at(x,y) if pose.mode is Mode.WALK else z)
                    distance=math.dist(pose.xyz(),point)
                    if distance>self.sensor.range_m:
                        continue
                    bearing=math.atan2(y-pose.y_m,x-pose.x_m)
                    if (distance>self.sensor.near_range_m and
                            abs(math.remainder(bearing-pose.yaw_rad,math.tau))>self.sensor.fov_rad/2):
                        continue
                    if any(all(lo<=p<=hi for p,lo,hi in zip(point,b.low,b.high)) for b in self.obstacles_truth):
                        continue
                    if self._line_occluded(pose,point,None):
                        continue
                    cells.add((pose.mode.value,ix,iy,iz))
        return cells

    def evidence_supported_free_cells(self, pose: Pose, evidence: ObservationEvidence):
        """Oracle-scored free cells supported by this actual sensor observation.

        Hidden geometry is used only to judge whether a reported-visible cell is
        truly free and line-of-sight clear. The planner receives only evidence.
        Unknown and reported-obstacle regions are removed before coverage scoring.
        """
        origin=evidence.sensor_origin or pose.xyz()
        sensor_pose=Pose(*origin,evidence.sensor_yaw_rad if evidence.sensor_yaw_rad is not None
                         else pose.yaw_rad,pose.mode)
        sensor_range=evidence.sensor_range_m or self.sensor.range_m
        sensor_fov=evidence.sensor_fov_rad or self.sensor.fov_rad
        step=.5
        cells=set()
        xs=[]; x=self.workspace.low[0]+step/2
        while x<self.workspace.high[0]: xs.append(x); x+=step
        ys=[]; y=self.workspace.low[1]+step/2
        while y<self.workspace.high[1]: ys.append(y); y+=step
        zs=[0.0] if pose.mode is Mode.WALK else [
            self.workspace.low[2]+step/2+i*step
            for i in range(max(1,int((self.workspace.high[2]-self.workspace.low[2])/step)))]

        def contains(box, point):
            return all(lo<=p<=hi for p,lo,hi in zip(point,box.low,box.high))

        for ix,x in enumerate(xs):
            for iy,y in enumerate(ys):
                for iz,z in enumerate(zs):
                    point=(x,y,self.height_at(x,y) if pose.mode is Mode.WALK else z)
                    distance=math.dist(sensor_pose.xyz(),point)
                    if distance>sensor_range:
                        continue
                    bearing=math.atan2(y-sensor_pose.y_m,x-sensor_pose.x_m)
                    if (distance>evidence.sensor_near_range_m and
                            abs(math.remainder(bearing-sensor_pose.yaw_rad,math.tau))>sensor_fov/2):
                        continue
                    if not any(contains(region,point) for region in evidence.known_free_regions):
                        continue
                    if any(contains(region,point) for region in evidence.unknown_regions):
                        continue
                    if any(contains(region,point) for region in evidence.observed_obstacles):
                        continue
                    if any(contains(box,point) for box in self.obstacles_truth):
                        continue
                    if self._line_occluded(sensor_pose,point,None):
                        continue
                    cells.add((pose.mode.value,ix,iy,iz))
        return cells

    def ground_truth_cells(self):
        step=.5
        xs=[]; x=self.workspace.low[0]+step/2
        while x<self.workspace.high[0]: xs.append(x); x+=step
        ys=[]; y=self.workspace.low[1]+step/2
        while y<self.workspace.high[1]: ys.append(y); y+=step
        free=set()
        modes=(Mode.WALK,Mode.FLY) if self.transition_case else (self.mode,)
        fly_zs=[self.workspace.low[2]+step/2+i*step
                for i in range(max(1,int((self.workspace.high[2]-self.workspace.low[2])/step)))]
        for mode in modes:
            for ix,x in enumerate(xs):
                for iy,y in enumerate(ys):
                    zs=( (self.height_at(x,y),) if mode is Mode.WALK else tuple(fly_zs) )
                    for iz,z in enumerate(zs):
                        point=(x,y,z)
                        if not any(all(lo<=p<=hi for p,lo,hi in zip(point,b.low,b.high))
                                   for b in self.obstacles_truth):
                            free.add((mode.value,ix,iy,iz))
        return free


def _make_case(split, family, index):
    geom=rng_for(split,index,family,"geometry")
    sensor_rng=rng_for(split,index,family,"sensor_geometry")
    capability_rng=rng_for(split,index,family,"capabilities")
    fault_rng=rng_for(split,index,family,"failures")
    fly=family.startswith("fly_") or family in ("single_level_flight","multilevel_flight")
    transition=family in ("authorized_transition","restricted_transition")
    mode=Mode.FLY if fly else Mode.WALK
    if mode is Mode.WALK:
        workspace=Box((0.0,0.0,-2.0),(8.0,6.0,3.0),"workspace")
        slope=geom.uniform(-.08,.08) if family in ("uneven_terrain","restricted_transition") else 0.0
        start_z=slope*.75
        start=Pose(.75,3.0,start_z,0.0,Mode.WALK)
        targets=(Pose(2.8,3.0,slope*2.8,0.0,Mode.WALK),
                 Pose(5.0,3.0,slope*5.0,0.0,Mode.WALK),
                 Pose(7.25,3.0,slope*7.25,0.0,Mode.WALK))
    else:
        workspace=Box((0.0,0.0,-2.0),(8.0,6.0,5.0),"workspace")
        slope=0.0
        start=Pose(.75,3.0,1.4,0.0,Mode.FLY)
        middle=3.0 if family=="multilevel_flight" else 1.4
        targets=(Pose(2.8,3.0,1.4,0.0,Mode.FLY),
                 Pose(5.0,3.0,middle,0.0,Mode.FLY),
                 Pose(7.25,3.0,1.4,0.0,Mode.FLY))
    obstacles=[]
    if family not in ("open_room",):
        center_x=geom.uniform(3.65,4.35)
        half_x=geom.uniform(.18,.32)
        half_y=geom.uniform(.42,.72)
        if family=="corridor": half_y=geom.uniform(.75,1.0)
        if family=="cluttered_walk": half_y=geom.uniform(.30,.55)
        zlo=workspace.low[2] if mode is Mode.FLY else -.2
        zhi=workspace.high[2] if mode is Mode.FLY else 1.4
        obstacles.append(Box((center_x-half_x,3-half_y,zlo),(center_x+half_x,3+half_y,zhi),"primary_blocker"))
        if family=="narrow_passage":
            obstacles[-1]=Box((center_x-half_x,0.0,zlo),(center_x+half_x,2.35,zhi),"narrow_lower_wall")
            obstacles.append(Box((center_x-half_x,3.65,zlo),(center_x+half_x,6.0,zhi),"narrow_upper_wall"))
        elif family=="dead_end":
            obstacles[-1]=Box((center_x-half_x,0.0,zlo),(center_x+half_x,6.0,zhi),"dead_end_wall")
        elif family=="room_loop":
            obstacles[-1]=Box((center_x-half_x,1.0,zlo),(center_x+half_x,5.0,zhi),"loop_inner_wall")
        if family in ("branch_loop","cluttered_walk","fly_crossing","occluded_rooms","uneven_terrain","room_loop"):
            for k in range(2):
                x=geom.uniform(1.7,6.3); y=geom.choice((geom.uniform(.65,1.55),geom.uniform(4.45,5.35)))
                hx=geom.uniform(.18,.38); hy=geom.uniform(.2,.45)
                obstacles.append(Box((x-hx,y-hy,workspace.low[2]),
                                     (x+hx,y+hy,workspace.high[2] if mode is Mode.FLY else 1.1),f"clutter_{k}"))
        if family=="occluded_rooms":
            obstacles.append(Box((2.0,2.2,-.2),(2.5,3.8,1.4),"foreground_occluder"))
    if family=="open_room" and geom.random()<.30:
        obstacles.append(Box((geom.uniform(3.5,4.0),.8,-.2),(4.1,1.5,1.0),"off_route_clutter"))
    dynamics=[]
    if family in ("fly_crossing","cluttered_walk","occluded_rooms") or geom.random()<.18:
        y=geom.uniform(2.2,3.8)
        vx=geom.choice((-1.0,1.0))*geom.uniform(.12,.45)
        dynamics.append(DynamicTrack("moving_0",(4.0,y,start.z_m if mode is Mode.FLY else .15),
                                     (0.0,vx,0.0),geom.uniform(.12,.24),.05,0,30))
    transition_targets=targets
    if transition:
        # One explicit, directed WALK -> FLY -> WALK mission. Only edge IDs 11 and 13 are authorized.
        start=Pose(.75,3.0,0.0,0.0,Mode.WALK)
        transition_targets=(Pose(1.5,3.0,0.0,0.0,Mode.WALK),
                            Pose(3.5,3.0,1.4,0.0,Mode.FLY),
                            Pose(6.0,3.0,1.4,0.0,Mode.FLY),
                            Pose(7.25,3.0,0.0,0.0,Mode.WALK))
        obstacles.append(Box((4.0,2.35,.2),(4.4,3.65,1.15),"restricted_transition_obstacle"))
    movement_types={Movement.FORWARD,Movement.FLY}
    modes={mode}
    authorized=set()
    if transition:
        modes={Mode.WALK,Mode.FLY}
        movement_types|={Movement.TAKEOFF,Movement.LAND,Movement.ROTATE}
        authorized={11,13}
    if mode is Mode.WALK:
        movement_types.add(Movement.ROTATE)
    speed=capability_rng.uniform(.65,1.15)
    yaw=capability_rng.uniform(.45,1.25)
    caps=Capabilities(provider_revision=1,modes=frozenset(modes),movement_types=frozenset(movement_types),
        max_speed_mps=tuple((m,speed if m is mode else .8) for m in modes),
        max_acceleration_mps2=tuple((m,capability_rng.uniform(.35,.9)) for m in modes),
        max_yaw_rate_radps=tuple((m,yaw) for m in modes),
        max_slope_rad=tuple((m,.22 if m is Mode.WALK else math.pi/2) for m in modes),
        footprint_radius_m=tuple((m,.16 if m is Mode.WALK else .22) for m in modes),
        can_stop=capability_rng.random()<.8,can_rotate=True,
        can_hover=Mode.FLY in modes and capability_rng.random()<.65,
        can_reverse=capability_rng.random()<.5,modified_trajectory_authorized=True,
        authorized_transition_edge_ids=frozenset(authorized))
    resolution=sensor_rng.uniform(.08,.35)
    sensor=SensorConfig(range_m=sensor_rng.uniform(3.8,7.5),fov_rad=sensor_rng.uniform(3.0,math.tau),
        resolution_m=resolution,min_range_m=sensor_rng.uniform(.05,.15),
        detection_probability=sensor_rng.uniform(.72,.98),
        measurement_sigma_m=sensor_rng.uniform(.01,.10),max_track_age_ticks=sensor_rng.randint(18,30),
        untracked_motion_speed_bound_mps=sensor_rng.uniform(.55,.95),
        untracked_motion_acceleration_bound_mps2=sensor_rng.uniform(.10,.24))
    outcomes=[]
    for attempt in range(1,5):
        x=fault_rng.random()
        if x<.06: outcomes.append((attempt,Outcome.REJECTED))
        elif x<.10: outcomes.append((attempt,Outcome.PARTIAL))
        elif x<.13: outcomes.append((attempt,Outcome.CANCELLED))
        elif x<.16: outcomes.append((attempt,Outcome.UNKNOWN))
        elif x<.18: outcomes.append((attempt,Outcome.PROVIDER_OUTAGE))
    faults=FaultPlan(execute_outcomes=tuple(outcomes),
        unavailable_reconcile_calls=frozenset({2}) if fault_rng.random()<.08 else frozenset(),
        stale_feedback_calls=frozenset({1}) if fault_rng.random()<.05 else frozenset(),
        duplicate_feedback_calls=frozenset({3}) if fault_rng.random()<.04 else frozenset(),
        capability_change_attempts=frozenset({2}) if fault_rng.random()<.06 else frozenset(),
        stale_evidence_decisions=frozenset({2}) if fault_rng.random()<.04 else frozenset())
    return Scenario(f"{split}-{family}-{index:03d}",split,family,index,mode,workspace,
                    tuple(obstacles),tuple(dynamics),start,tuple(transition_targets),sensor,caps,
                    faults,slope,(),transition,(not transition or capability_rng.random()<.78))


def generate_dataset(split: str) -> tuple[Scenario,...]:
    if split in ("development", "development_v2"):
        families=DEV_FAMILIES; n=120
    elif split in ("validation", "validation_v2"):
        families=VALIDATION_FAMILIES; n=40
    elif split in ("standard_locked", "standard_v2_locked"):
        families=STANDARD_LOCKED_FAMILIES; n=80
    elif split in ("ood_locked", "ood_v2_locked"):
        families=OOD_FAMILIES; n=40
    else:
        raise ValueError("unknown split")
    records=[]
    for index in range(n):
        family=families[index % len(families)]
        records.append(_make_case(split,family,index))
    return tuple(records)

