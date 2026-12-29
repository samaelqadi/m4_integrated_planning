"""Serialized event interface. One instance per unique graph and fixed frame."""
from types import MappingProxyType

from m4_planning_core.generation import GraphGenerator, Profile
from m4_planning_core.tuned_profiles import tuned_generator
from .m4_costfunction import CostFunction, PythonKernel, timestamp, uid, text
from ._native import Bridge

PROFILE = Profile.DEFAULT
PRIMITIVES = {'FORWARD': 0, 'TAKEOFF': 2, 'FLY': 3, 'LAND': 4, 'ROTATE': 5}
RESULTS = ('IN_PROGRESS', 'SUCCEEDED', 'FAILED', 'STOPPED_EARLY', 'CANCELLED', 'DEFERRED')


def cost_record(i, motion):
    dz = motion.delta_z_m
    kind = motion.movement.value
    features = dict(path_length_m=motion.length_m, horizontal_length_m=motion.horizontal_length_m,
                    ascent_m=max(dz, 0.), descent_m=max(-dz, 0.))
    if kind == 'ROTATE':
        features['total_abs_yaw_change_rad'] = abs(motion.turn_rad)
    return dict(edge_id=i, movement_type='CRAWL_FORWARD' if kind == 'FORWARD' else kind,
                features=features)


def node_record(i, pose):
    x, y, z, yaw, mode = pose
    return dict(node_id=i, x_m=x, y_m=y, z_m=z, yaw_rad=yaw,
                mode={'WALK': 'CRAWL', 'FLY': 'FLY'}[mode])


class Stack:
    def __init__(self, graph_id, frame, config, authorize_air, *, rotation_cost_per_rad, legacy_places=False, sensor_range=None, near_range=0.,
                 seed=7, profile=None, profile_file=None, kernel=None, rotation_enabled=False,
                 completion_evidence=None):
        import math
        if sensor_range is not None and (legacy_places or not math.isfinite(sensor_range)
                or not 0 <= near_range <= sensor_range or sensor_range == 0):
            raise ValueError("invalid observation model")
        self._range = sensor_range
        self._near = near_range
        self._seen = set()
        self._dirty = False
        self._legacy = legacy_places
        self._coverage = -1
        self._turns = rotation_enabled
        self._evidence = completion_evidence
        self._check_evidence = False
        self.id = text(graph_id, 'graph_id')
        self.frame = text(frame, 'frame')
        if profile_file is None:
            # Legacy streams can deliberately supply different limits for each
            # direction. Generation still validates each transition separately.
            self.generator = GraphGenerator(graph_id, config, profile=PROFILE if profile is None else profile,
                                            seed=seed, rotation_enabled=rotation_enabled,
                                            require_transition_height=False)
        else:
            self.generator = tuned_generator(graph_id, config, profile_file, profile=profile, seed=seed,
                                             rotation_enabled=rotation_enabled)
        self._bridge = Bridge(graph_id, frame)
        if rotation_cost_per_rad is None:
            raise ValueError('explicit rotation coefficient required')
        self._pricing = dict(kernel=kernel if kernel is not None else PythonKernel(),
                             rotation_cost_per_rad=rotation_cost_per_rad)
        self._cost = CostFunction(**self._pricing)
        self._cost.select_graph(self.id)
        self._air = authorize_air
        self.revision = None
        self._weights = {}
        self._allowed = {}
        self._anchor_id = None
        self._latest = -1
        self._seq = 0
        self._pending = None
        self._ready = False
        self._cancelled = False

    def _batch(self, rev, stamp):
        prior = self.revision if self._ready else None
        previous = prior.edges if prior else {}
        states = prior.states if prior else {}
        meta = dict(graph_id=self.id, schema_version='1.0', graph_version=rev.number,
                    coordinate_frame=self.frame, timestamp_ns=stamp)
        nodes, added, changed = [], [], []
        for i, pose in rev.states.items():
            if i not in states:
                nodes.append(node_record(i, pose))
            elif pose != states[i]:
                raise ValueError('stable node ID reassigned')
        for i, item in rev.edges.items():
            if previous.get(i) == item:
                continue
            a, b, m = item
            record = cost_record(i, m)
            record.update(source_id=a, target_id=b, validated_at_ns=stamp)
            (changed if i in previous else added).append(record)
        if not prior:
            return dict(metadata=meta, nodes=nodes, edges=added)
        return dict(metadata=meta, base_graph_version=prior.number, added_nodes=nodes,
                    updated_nodes=[], removed_node_ids=[i for i in states if i not in rev.states],
                    added_edges=added, updated_edges=changed,
                    removed_edge_ids=[i for i in previous if i not in rev.edges])

    def _price(self, rev, stamp):
        result = self._cost.process(self._batch(rev, stamp))
        if (result['status'] != 'APPLY' or result['graph_id'] != self.id
                or result['graph_version'] != rev.number or result['unpriceable']):
            raise ValueError(result.get('reason', 'invalid or unpriceable graph'))
        count = 0
        for p in result['weights']:
            i = p['edge_id']
            if p['operation'] == 'WITHDRAW':
                del self._weights[i]
            else:
                self._weights[i] = (p['weight'], p['cost_lower'], p['cost_upper'])
                count += 1
        return count, result['cache_hits']

    def observe(self, world, map_revision, stamp_ns, *, confirmed_pose=None):
        if uid(map_revision, 'map_revision') <= self._latest:
            raise ValueError('stale observation')
        self._latest = map_revision
        self._bridge.clear_complete()
        if not self._legacy:
            self._bridge.targets(set())
            if self._pending:
                self._cancelled = True
        self._check_evidence = self._evidence is not None
        anchor_conflict = False
        try:
            timestamp(stamp_ns, 'timestamp')
            if world.frame_id is not None and world.frame_id != self.frame:
                raise ValueError('frame changed')
            anchor = self.revision.states.get(self._anchor_id) if self.revision else None
            if confirmed_pose is not None:
                anchor_conflict = anchor is not None and confirmed_pose != anchor
                if self._pending or anchor_conflict:
                    raise ValueError('conflicting anchor or unfinished command')
                anchor = confirmed_pose
            rev = self.generator.update_heading(world, map_revision=map_revision, anchor=anchor).revision
            if self._range is not None:
                if hasattr(self,'_floor'):
                    import numpy as np
                    old_air = self._world.airspace
                    new_air = world.airspace
                    if (self._world.geometry != world.geometry
                            or (old_air is None) != (new_air is None)
                            or np.any((self._floor != -1) & (world.occupancy != self._floor))
                            or (old_air is not None and (old_air.geometry != new_air.geometry
                                 or np.any((self._sky != -1) & (new_air.occupancy != self._sky))))):
                        self._seen.clear()
                self._world = world
                self._floor = world.occupancy
                self._sky = world.airspace.occupancy if world.airspace else None
                self._dirty = True
            if self._ready and rev.number == self.revision.number:
                if rev.edges is not self.revision.edges or rev.states is not self.revision.states:
                    raise ValueError('changed data on unchanged revision')
                self.revision = rev
                return 0, 0
            old = self.revision.edges if self.revision else {}
            counts = self._price(rev, stamp_ns)
            air = self._air(rev, MappingProxyType(self._weights)) if self._air is not None and any(
                p[4] == 'FLY' for p in rev.states.values()) else frozenset()
            if not isinstance(air, (set, frozenset)) or any(type(i) is not int or i not in rev.edges for i in air):
                raise ValueError('expected authorized edge IDs')
            allowed = {}

            def arcs():
                for i, (a, b, m) in rev.edges.items():
                    kind = PRIMITIVES[m.movement.value]
                    if kind == 5 and not self._turns:
                        continue
                    if kind in (2, 3, 4) and i not in air:
                        continue
                    version = self._allowed.get(i, rev.number) if old.get(i) == rev.edges[i] else rev.number
                    allowed[i] = version
                    yield i, a, b, self._weights[i][0], kind, version

            self._bridge.load(rev.number, stamp_ns, rev.states, arcs())
            self._allowed = allowed
            if self._anchor_id not in rev.states:
                self._anchor_id = None
            self.revision = rev
            self._ready = True
            return counts
        except Exception:
            self._cancelled = True
            self._bridge.suspend()
            self._ready = False
            if anchor_conflict:
                self._anchor_id = None
            self._weights.clear()
            # A post-pricing failure may already have advanced V5. Restart with
            # a full trusted publication, even if generation reuses its revision.
            self._cost = CostFunction(**self._pricing)
            self._cost.select_graph(self.id)
            raise

    def feedback(self, graph_id, graph_version, state_sequence, timestamp_ns,
                 confirmed_current_node_id=None, execution_id=None, edge_id=None,
                 edge_revision=None, execution_status=None):
        if not self._ready or graph_id != self.id or uid(state_sequence, 'sequence') <= self._seq:
            return False
        if uid(graph_version, 'version') > self.revision.number:
            return False
        if confirmed_current_node_id is not None:
            uid(confirmed_current_node_id, 'node')
        cmd = (execution_id, edge_id, edge_revision)
        if self._pending:
            if (cmd != self._pending[:3] or graph_version < self._pending[3]
                    or execution_status not in RESULTS or any(type(i) is not int for i in cmd)):
                return False
        elif cmd != (None, None, None) or execution_status is not None or graph_version != self.revision.number:
            return False
        deferred = execution_status == 'DEFERRED'
        if deferred and confirmed_current_node_id != self._anchor_id:
            return False
        status = RESULTS.index(execution_status) if execution_status else None
        if not self._bridge.feedback(graph_version, state_sequence, timestamp(timestamp_ns, 'timestamp'),
                                     confirmed_current_node_id, *cmd, status):
            return False
        self._anchor_id = confirmed_current_node_id
        self._seq = state_sequence
        if self._range is not None and not deferred and execution_status != 'IN_PROGRESS':
            self._dirty = True
        if execution_status != 'IN_PROGRESS':
            self._pending = None
            if not self._legacy and not deferred:
                self._bridge.targets(set())
        return True

    @property
    def confirmed_node_id(self):
        return self._anchor_id

    def refresh_local_exclusions(self):
        """The serialized Local Planner accepted a newer obstacle observation."""
        self._bridge.clear_deferred()

    def has_local_exclusions(self):
        return self._bridge.has_deferred()

    def update_targets(self, graph_id, graph_revision, map_revision, state_sequence,
                       coverage_revision, node_ids):
        """Complete snapshot of outstanding observation viewpoints. No implicit targets."""
        if (self._range is not None or self._legacy or not self._ready or graph_id != self.id or
                uid(graph_revision,'graph_revision') != self.revision.number or
                uid(map_revision,'map_revision') != self.revision.map_revision or
                uid(state_sequence,'state_sequence') != self._seq or
                uid(coverage_revision,'coverage_revision') <= self._coverage):
            return False
        ids = {uid(i,'candidate') for i in node_ids}
        if not ids <= self.revision.states.keys():
            raise ValueError('unknown viewpoint')
        self._coverage = coverage_revision
        self._bridge.targets(ids)
        if self._pending:
            self._cancelled = True
        return True

    def scan(self, graph_revision, map_revision, sequence, floor, sky=None):
        """Optional fresh observation between structural publications."""
        if (not self._ready or self._range is None or self._pending or
                type(graph_revision) is not int or type(map_revision) is not int or type(sequence) is not int or
                (graph_revision,map_revision,sequence)!=(self.revision.number,self.revision.map_revision,self._seq)):
            return False
        import numpy as np
        for old,new in ((self._floor,floor),(self._sky,sky)):
            if old is None and new is None:
                continue
            if old is None or new is None or old.shape!=new.shape or np.any((old!=-1)&(old!=new)):
                raise ValueError('publish structural changes through observe')
        self._bridge.clear_complete()
        self._floor,self._sky=floor,sky
        self._dirty=True
        return True

    def _explore(self):
        from .exploration import candidates
        g=self._world.geometry
        layers=[(self._floor,(g.origin_x_m,g.origin_y_m),g.resolution_m)]
        if self._sky is not None:
            a=self._world.airspace.geometry
            layers.append((self._sky,a.origin_xyz_m,a.resolution_m))
        self._seen.add(self.revision.states[self._anchor_id])
        ids=candidates(self.revision.states,self._seen,layers,self._range,self._near)
        self._bridge.targets(ids)
        self._dirty=False

    def next(self, *, budget_exhausted=False):
        if type(budget_exhausted) is not bool:
            raise ValueError('expected boolean budget status')
        if (self._dirty and self._ready and not self._pending and not budget_exhausted
                and self._anchor_id in self.revision.states):
            self._explore()
        if self._check_evidence and self._ready and not self._pending and self._anchor_id is not None:
            rev = self.revision
            if self._evidence(self.id, rev.number, rev.map_revision) is True:
                self.attest_complete(self.id, rev.number)
            self._check_evidence = False
        decision = self._bridge.next(budget_exhausted)
        if decision['status'] == 'CANCEL':
            self._cancelled = True
        if decision['status'] == 'MOVE':
            self._cancelled = False
            cmd = decision['command']
            first = cmd['movements'][0]
            self._pending = (cmd['execution_id'], first['edge_id'], first['edge_revision'], self.revision.number)
        return decision

    def resolve(self, graph_id, execution_id, edge_id, edge_revision):
        if (not self._ready or self._cancelled or graph_id != self.id or not self._pending or
                type(execution_id) is not int or type(edge_id) is not int or type(edge_revision) is not int or
                self._pending[:3] != (execution_id, edge_id, edge_revision) or
                self._allowed.get(edge_id) != edge_revision):
            raise ValueError('unauthorized movement')
        return self.revision.edges[edge_id][2]

    def attest_complete(self, graph_id, revision):
        """Trusted external observation-completion certificate, never node-count inference.

        The caller must establish that no reachable observable space remains.
        Unvisited heading states are not proof of unobserved space.
        """
        if (not self._ready or self._pending or graph_id != self.id or
                uid(revision, 'revision') != self.revision.number or self._anchor_id is None
                or self._anchor_id not in self.revision.states):
            return False
        self._dirty = False
        self._bridge.complete(revision)
        return True
