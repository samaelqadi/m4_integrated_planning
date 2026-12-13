"""Atomic multimodal updates with local safety and calibration reuse."""

from dataclasses import dataclass, replace
from time import perf_counter

import numpy as np

from .flight_calibration import estimate_flight_volume, fit_flight_shape
from .flight_graph import build_flight_graph
from .multimodal_heading import Publisher, SafetyReuse, compose
from .prm import _candidates


def flight_context(world, clearance, previous=None, dirty=None):
    """Match the frozen Mission 5 probe pitch and vertical-span calculation."""
    if world.airspace is None:
        volume=estimate_flight_volume(world,clearance)
        return volume,fit_flight_shape(volume),0.,0.
    if previous is not None and dirty is not None and not dirty.any():
        return previous
    tick=perf_counter()
    g=world.airspace.geometry
    h=g.upper_xyz_m[2]-g.origin_xyz_m[2]
    pitch=g.resolution_m/2 if h<=.75 else g.resolution_m
    volume=estimate_flight_volume(world,clearance,probe_spacing_m=pitch,
                                  previous=previous[0] if previous else None,dirty_voxels=dirty)
    if previous is not None and np.array_equal(volume.valid_xyz,previous[0].valid_xyz):
        return previous
    shape=fit_flight_shape(volume)
    runs=np.count_nonzero(volume.valid_xyz,axis=2)
    span=float(np.quantile(runs[runs>0],.25)*volume.pitch_xyz_m[2]) if runs.any() else 0.
    return volume,shape,span,perf_counter()-tick


@dataclass(frozen=True)
class CombinedUpdate:
    revision: object
    graph: object
    ground: object
    flight: object
    context: tuple
    timings: dict
    work: dict


class MultimodalMaintainer:
    def __init__(self, ground, flight_method, resolve_flight, policy):
        self.ground=ground
        self.method=flight_method
        self.resolve_flight=resolve_flight
        self.policy=policy
        self.publisher=Publisher()
        self._world=None
        self._last=None
        self._context=None
        self._safety={}
        self._streams={}
        self._limits=None

    @property
    def snapshot(self):
        return self.publisher.current

    def update(self, world, walk, clearance, takeoff, land, *, map_revision):
        with self.publisher.lock:
            self.publisher.begin(map_revision)
            limits=(walk,clearance,takeoff,land)
            times={}
            tick=perf_counter()
            cache=SafetyReuse(world,self._world,self._safety)
            times["change_detection_s"]=perf_counter()-tick
            clean=cache.ground is not None and not cache.ground.any() and (cache.air is None or not cache.air.any())
            unchanged=self._last is not None and clean and limits==self._limits
            if unchanged:
                tick=perf_counter()
                revision=self.publisher.commit(self._last.graph,map_revision,unchanged=True)
                times["publication_s"]=perf_counter()-tick
                self._last=replace(self._last,revision=revision,timings=times,work={"noop":True})
                return self._last
            old=self._context if self._limits is not None and self._limits[1]==clearance else None
            tick=perf_counter()
            context=flight_context(world,clearance,old,cache.air)
            config=self.resolve_flight(world,context,clearance)
            times["flight_calibration_resolution_s"]=perf_counter()-tick
            tick=perf_counter()
            # Fork only the internal ground checkpoint. Commit it after the
            # complete revision succeeds, so retries cannot see a partial pair.
            staged=self.ground.fork(self.ground.resolve)
            ground=staged.update(world,walk)
            times["ground_update_s"]=perf_counter()-tick
            streams=self._streams.copy()

            def stream(method,count,seed,lower,upper):
                # One deterministic prefix per sampler and fixed seed. Mission
                # 5's generator is recreated from that seed only on extension.
                key=(method,config.seed,lower,upper)
                current=streams.get(key,())
                if len(current)<count:
                    current=tuple(_candidates(method,count,seed,lower,upper))
                    streams[key]=current
                return iter(current[:count])

            tick=perf_counter()
            air_unchanged=cache.air is None or not cache.air.any()
            flight_reused=self._last is not None and air_unchanged and self._last.flight.config==config
            if flight_reused:
                flight=replace(self._last.flight,world=world)
            else:
                flight=build_flight_graph(world,config,self.method,position_check=cache.position,
                                          motion_check=cache.flight,sample_stream=stream)
            times["flight_build_s"]=perf_counter()-tick
            tick=perf_counter()
            graph=compose(world,ground.graph,flight,self.policy,takeoff,land,fly_check=cache.flight,
                          transition_check=cache.transition)
            times["compose_s"]=perf_counter()-tick
            tick=perf_counter()
            revision=self.publisher.commit(graph,map_revision)
            times["publication_s"]=perf_counter()-tick
            # An unchanged flight component does not walk its validation
            # trace. Drop entries not touched by this revision instead of
            # carrying potentially stale data.
            self._world,self._context,self._safety,self._streams,self._limits=world,context,cache.entries,streams,limits
            self.ground=staged
            self._last=CombinedUpdate(revision,graph,ground.graph,flight,context,times, dict(
                noop=False, ground_checks=ground.work.validated_motions,
                air_changed=int(cache.air.sum()) if cache.air is not None else 0,
                ground_changed=int(cache.ground.sum()) if cache.ground is not None else 0,
                reused_safety=cache.hits,new_safety=cache.misses,flight_graph_reused=flight_reused,
                flight_calibration_reused=context is old))
            return self._last
