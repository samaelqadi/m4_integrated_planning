"""M4 cost-only interface. No map access, graph storage or route selection.
Python adapter uses exact rational arithmetic; optional compiled Dafny kernel.
"""
from __future__ import annotations
from collections import OrderedDict
from dataclasses import dataclass
from fractions import Fraction as Q
from math import isfinite, isqrt, lcm, nextafter, inf
from pathlib import Path
import importlib, json, sys, threading

WEIGHTS_TEXT = ('1.0','3.6800955107383198','0.4931611874530956',
                '4.031114364130641','5.198919461390942','4.021114364130641',
                '3.3206293149596426','1.8958495755651545','3.3429331556028936')
SCALE = 10**16
WEIGHTS = tuple(Q(x) for x in WEIGHTS_TEXT)
WEIGHT_INTS = tuple(int(w*SCALE) for w in WEIGHTS)
CRAWL = {'CRAWL_FORWARD','CRAWL_BACKWARD'}
AIR = {'TAKEOFF','FLY','LAND'}
MOVES = CRAWL | AIR | {'ROTATE'}
MODES = {'CRAWL','FLY'}
MAX_U64 = 2**64-1
MAX_I64 = 2**63-1
DEFAULT_MAX_BATCH_BYTES = 64*1024*1024

class ContractError(ValueError): pass
class EdgeError(ContractError): pass

def check(ok, why):
    if not ok: raise ContractError(why)

def uid(x, field):
    check(type(x) is int and 0 <= x <= MAX_U64, f'{field}: expected uint64')
    return x

def timestamp(x, field):
    check(type(x) is int and 0 <= x <= MAX_I64, f'{field}: expected nonnegative int64 ns')
    return x

def text(x, field):
    check(isinstance(x,str) and bool(x.strip()), f'{field}: expected nonempty string')
    return x

def obj(x, field):
    check(isinstance(x,dict), f'{field}: expected object'); return x

def arr(x, field):
    check(isinstance(x,list), f'{field}: expected array'); return x

def num(x, field):
    check(type(x) in (int,float), f'{field}: expected float64')
    try: y=float(x)
    except (OverflowError,ValueError): raise ContractError(f'{field}: outside float64') from None
    check(isfinite(y), f'{field}: nonfinite'); return Q.from_float(y)

def close(x,y):
    # Scale-relative consistency only. No absolute floor; zero matches only zero.
    return abs(x-y) <= Q('1e-9')*max(abs(x),abs(y))

def sqrt_band(q):
    """Exact square-root enclosure; width <= 1e-20 m, refined for tiny roots."""
    check(q>=0,'negative squared length')
    if not q: return Q(0),Q(0)
    a,b=isqrt(q.numerator),isqrt(q.denominator)
    if a*a==q.numerator and b*b==q.denominator: return Q(a,b),Q(a,b)
    grid=10**20
    if q<1:
        # A fixed absolute grid loses all relative resolution for tiny roots.
        # This shift guarantees a positive lower endpoint and relative width
        # at most 1e-20 for nonzero q<1 (including binary64 subnormals).
        grid <<= max(0,(q.denominator.bit_length()-q.numerator.bit_length()+4)//2)
    k=isqrt((q.numerator*grid*grid)//q.denominator)
    lo,hi=Q(k,grid),Q(k+1,grid)
    assert lo*lo <= q <= hi*hi
    return lo,hi

def plus(x,y): return x[0]+y[0], x[1]+y[1]

def shared(h,v): return min(h,Q(3,2)*v)

def outward(q, upper):
    x=float(q)
    if not isfinite(x): raise ContractError('weight outside float64')
    if (upper and Q.from_float(x)<q) or (not upper and Q.from_float(x)>q):
        x=nextafter(x, inf if upper else -inf)
    check(isfinite(x),'weight bound outside float64')
    return x

class PythonKernel:
    """Executable exact-rational backend for development and simulation."""
    name='python-exact'
    def price(self, values):
        d=lcm(*(x.denominator for x in values)); ints=[int(x*d) for x in values]
        return Q(sum(a*b for a,b in zip(WEIGHT_INTS,ints)), SCALE*d)
    def gate(self, last, incoming, parent, same):
        if incoming<last: return 0
        if incoming==last: return 1 if same else 2
        return 3 if parent==last else 4

class DafnyKernel(PythonKernel):
    """No fallback. Uses the compiled integer cost and batch gate from Dafny."""
    name='dafny-compiled'
    def __init__(self):
        folder=Path(__file__).resolve().parent/'M4Kernel-py'
        if not (folder/'M4Core.py').is_file():
            raise RuntimeError('Compiled Dafny module missing. Run BUILD_DAFNY.cmd first.')
        sys.path.insert(0,str(folder)); self.core=importlib.import_module('M4Core').Kernel
    def price(self, values):
        d=lcm(*(x.denominator for x in values)); ints=[int(x*d) for x in values]
        return Q(self.core.PriceNumerator(*ints), SCALE*d)
    def gate(self,last,incoming,parent,same):
        return self.core.Gate(last,incoming,parent,same)

@dataclass(frozen=True)
class Prepared:
    move: str
    length: Q
    horizontal: Q
    ascent: Q
    descent: Q
    xyz: tuple | None
    rotation_rad: Q = Q(0)
    def key(self):
        if self.move in CRAWL: return ('CRAWL',self.length,self.ascent,self.descent)
        if self.move=='ROTATE': return ('ROTATE',self.rotation_rad)
        return (self.move,self.length,self.horizontal,self.ascent,self.descent,self.xyz)

def prepare(edge, max_poses):
    m=edge.get('movement_type'); check(isinstance(m,str) and m in MOVES,'unknown movement_type')
    f=obj(edge.get('features'),'features')
    L,H,A,D=(num(f.get(k),k) for k in ('path_length_m','horizontal_length_m','ascent_m','descent_m'))
    check(min(L,H,A,D)>=0,'negative distance')
    check((L==0)==(H+A+D==0),'inconsistent zero translation')
    # Horizontal length is a direct physical upper-bound check, with no slack.
    # Summed and norm-derived totals retain scale-relative rounding tolerance.
    check(H<=L,'horizontal length exceeds path length')
    check(A+D<=L or close(A+D,L),'vertical travel exceeds path length')
    check(L<=H+A+D or close(L,H+A+D),'path length exceeds component sum')
    lower,upper=sqrt_band(H*H+(A+D)*(A+D))
    check(L>=lower or close(L,lower),'path length too small for cumulative components')
    check(not ('geometry' in edge and 'geometry' in f),'geometry supplied twice')
    geo=edge.get('geometry',f.get('geometry'))
    xyz=None
    if geo is not None:
        geo=arr(geo,'geometry'); check(2<=len(geo)<=max_poses,'geometry pose count outside limit')
        pts=[]
        for p in geo:
            check(isinstance(p,list) and len(p)==4,'pose must be [x_m,y_m,z_m,yaw_rad]')
            vals=tuple(num(v,'pose component') for v in p); pts.append(vals[:3])
        xyz=tuple(pts)
    rotation_rad=Q(0)
    if m=='ROTATE':
        rotation_rad=num(f.get('total_abs_yaw_change_rad'),'total_abs_yaw_change_rad')
        check(rotation_rad>0,'ROTATE requires positive angular travel')
        check(L==H==A==D==0,'ROTATE must have zero translation')
        if xyz is not None: check(all(p==xyz[0] for p in xyz),'ROTATE geometry translates')
    if m in CRAWL:
        check(L>0,'zero-length crawl')
        check(H>0 or A+D==0,'vertical-only crawl is invalid')
    if m=='FLY': check(L>0,'zero-length FLY')
    if m in AIR and xyz is None:
        # Contract: omission of geometry means straight represented translation.
        check(A==0 or D==0,'flight with both ascent and descent requires geometry')
        check(close(L,lower) or close(L,upper),'nonstraight flight requires geometry')
    return Prepared(m,L,H,A,D,xyz,rotation_rad)

def flight_geometry(p):
    """Bounds on H, L, S; exact A and D of represented binary64 poses."""
    H=L=S=(Q(0),Q(0)); A=D=Q(0)
    for a,b in zip(p.xyz,p.xyz[1:]):
        dx,dy,dz=(j-i for i,j in zip(a,b)); q=dx*dx+dy*dy
        h=sqrt_band(q); length=sqrt_band(q+dz*dz)
        H=plus(H,h); L=plus(L,length)
        S=plus(S,(shared(h[0],abs(dz)),shared(h[1],abs(dz))))
        A+=max(Q(0),dz); D+=max(Q(0),-dz)
    for label, supplied, actual in [('horizontal',p.horizontal,H),('path',p.length,L),
                                     ('ascent',p.ascent,(A,A)),('descent',p.descent,(D,D))]:
        check(actual[0]<=supplied<=actual[1] or close(supplied,actual[0]) or close(supplied,actual[1]),
              f'{label} aggregate inconsistent with geometry')
    check(p.move!='FLY' or H[1]+A+D>0,'zero-length FLY geometry')
    return H,S,A,D

def bounds(p,kernel,rotation_cost_per_rad=None):
    z=Q(0); one=Q(1)
    if p.move=='ROTATE':
        check(rotation_cost_per_rad is not None,'rotation cost coefficient not configured')
        check(rotation_cost_per_rad>0,'rotation cost coefficient must be positive')
        # Existing flat-crawl coefficient is exactly one. Price the equivalent
        # normalized crawl distance through the unchanged nine-term kernel.
        c=kernel.price((p.rotation_rad*rotation_cost_per_rad,z,z,z,z,z,z,z,z))
        check(c>0 and isfinite(float(c)) and float(c)>0,'rotation cost outside positive float64 range')
        return c,c
    if p.move in CRAWL:
        # Small downward rounding of L vs D is handled by the original max.
        # Valid physical paths have L>=D, so this equals sum of legacy pieces.
        f=(max(z,p.length-p.descent),p.ascent,p.descent,z,z,z,z,z,z)
        c=kernel.price(f); return c,c
    if p.xyz is None:
        H=(p.horizontal,p.horizontal); s=shared(p.horizontal,p.ascent+p.descent); S=(s,s)
        A,D=p.ascent,p.descent
    else:
        H,S,A,D=flight_geometry(p)
    t=one if p.move=='TAKEOFF' else z; land=one if p.move=='LAND' else z
    # H-S is monotone per segment, as is S. Summed endpoints use corresponding
    # lower/upper H and S values, not independent subtractive interval bounds.
    lo=(z,z,z,H[0]-S[0],A,D,t,land,S[0]); hi=(z,z,z,H[1]-S[1],A,D,t,land,S[1])
    check(min(*lo,*hi)>=0,'negative flight feature')
    a,b=kernel.price(lo),kernel.price(hi); check(0<=a<=b,'invalid computed interval'); return a,b

def poses_in_key(key):
    return len(key[-1]) if isinstance(key[-1],tuple) else 0

def edge_header(e):
    obj(e,'edge'); eid=uid(e.get('edge_id'),'edge_id')
    uid(e.get('source_id'),'source_id'); uid(e.get('target_id'),'target_id')
    timestamp(e.get('validated_at_ns'),'validated_at_ns'); return eid

def node_header(n):
    obj(n,'node'); nid=uid(n.get('node_id'),'node_id')
    for k in ('x_m','y_m','z_m','yaw_rad'): num(n.get(k),k)
    check(n.get('mode') in MODES,'invalid node mode'); return nid

class CostFunction:
    """One mission at a time. Stores one last batch, bounded calculation cache.
    No active graph, per-edge ledger, node registry, or route decisions.
    Calls are serialized. Caller must apply output atomically in graph revision order.
    """
    def __init__(self, *, kernel=None, cache_capacity=1024, max_batch_bytes=DEFAULT_MAX_BATCH_BYTES, max_poses=4096, cache_pose_budget=32768, rotation_cost_per_rad=None):
        check(type(cache_capacity) is int and cache_capacity>=0,'invalid cache capacity')
        check(type(max_batch_bytes) is int and max_batch_bytes>0,'invalid batch limit')
        check(type(max_poses) is int and max_poses>=2,'invalid pose limit')
        check(type(cache_pose_budget) is int and cache_pose_budget>=0,'invalid cache pose budget')
        self.cache_pose_budget=cache_pose_budget
        self._rotation_cost_per_rad=None if rotation_cost_per_rad is None else num(rotation_cost_per_rad,'rotation_cost_per_rad')
        check(self._rotation_cost_per_rad is None or self._rotation_cost_per_rad>0,'rotation cost coefficient must be positive')
        self.kernel=kernel if kernel is not None else PythonKernel()
        self.cap=cache_capacity; self.max_batch_bytes=max_batch_bytes; self.max_poses=max_poses
        self._lock=threading.RLock(); self.cache=OrderedDict(); self.graph_id=None
        self.revision=None; self.last_batch=None; self.frame=None; self.desynced=False; self.observed_revision=None

    def select_graph(self, graph_id):
        """Trusted lifecycle control ONLY. Never called implicitly by a data packet.
        Graph IDs must be unique across missions; the owner authorizes changes.
        """
        with self._lock:
            text(graph_id,'graph_id'); check(graph_id!=self.graph_id,'use resync for same graph')
            self.graph_id=graph_id; self.revision=None; self.last_batch=None; self.frame=None; self.observed_revision=None
            self.desynced=False; self.cache.clear()

    def _response(self,status,**kw):
        return dict(status=status,graph_id=self.graph_id,graph_version=self.revision,
                    backend=self.kernel.name,**kw)

    def _fault(self,why):
        self.desynced=True
        # No local weighted graph to delete. Consumer must block current weights
        # until an authorized full replacement snapshot is applied.
        return self._response('RESYNC_REQUIRED',reason=why,invalidate_graph_weights=True)

    def transport_fault(self, why):
        """Fail closed if the active stream loses an unclassifiable message.

        The rejected revision may be unknown. A trusted controller must obtain
        a fresh full snapshot from the producer before authorizing recovery.
        """
        with self._lock:
            if self.graph_id is None:
                return self._response('INPUT_ERROR',reason=why,invalidate_graph_weights=False)
            return self._fault(why)

    def process(self,message,*,authorized_resync=False):
        with self._lock:
            if self.graph_id is None: return self._response('IGNORE',reason='no authorized graph selected')
            # Ignore only positively identified foreign graphs and valid stale
            # revisions. An unreadable scope/revision could hide a withdrawal
            # for the active graph; suspend its weights until trusted resync.
            try:
                m=obj(message,'message'); meta=obj(m.get('metadata'),'metadata')
                gid=text(meta.get('graph_id'),'graph_id')
            except (ContractError,TypeError,ValueError) as e:
                return self._fault(str(e))
            if gid!=self.graph_id: return self._response('IGNORE',reason='foreign graph_id')
            try:
                v=uid(meta.get('graph_version'),'graph_version')
            except (ContractError,TypeError,ValueError) as e:
                return self._fault(str(e))
            if self.revision is not None and v<self.revision: return self._response('IGNORE',reason='stale revision')
            self.observed_revision=v if self.observed_revision is None else max(v,self.observed_revision)
            initial='base_graph_version' not in m
            if self.desynced and not authorized_resync: return self._fault('awaiting authorized newer full snapshot')
            if authorized_resync and (not initial or v<self.observed_revision or (self.revision is not None and v<=self.revision)):
                return self._fault('resync requires a full snapshot newer than accepted revision and not older than observed revision')
            try:
                # Exact canonical content comparison, bounded by message limit.
                # NaN/Inf in an identified edge are handled as unpriceable below.
                raw=json.dumps(m,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=True).encode()
                check(len(raw)<=self.max_batch_bytes,'batch exceeds configured byte limit')
                check(meta.get('schema_version') in ('1.0','V1.0'),'unsupported schema_version')
                frame=text(meta.get('coordinate_frame'),'coordinate_frame')
                timestamp(meta.get('timestamp_ns'),'timestamp_ns')
                check(self.frame is None or self.frame==frame or authorized_resync,'coordinate frame changed')
                if self.revision is not None and not authorized_resync:
                    parent=uid(m.get('base_graph_version'),'base_graph_version') if not initial else -1
                    action=self.kernel.gate(self.revision,v,parent,raw==self.last_batch)
                    if action==0: return self._response('IGNORE',reason='stale revision')
                    if action==1: return self._response('DUPLICATE',reason='identical last batch; no republish')
                    if action==2: return self._fault('conflicting contents at same revision')
                    if action==4: return self._fault('missing or misordered predecessor')
                    check(action==3,'invalid gate result')
                    check(not initial,'unexpected full snapshot')
                elif self.revision is None:
                    check(initial,'initial full graph required')
                if initial:
                    edges=arr(m.get('edges'),'edges'); nodes=arr(m.get('nodes'),'nodes')
                    check(not any(k in m for k in ('added_edges','updated_edges','removed_edge_ids','added_nodes','updated_nodes','removed_node_ids')),'mixed snapshot/delta')
                    gone=[]
                    nids=[node_header(n) for n in nodes]
                else:
                    check('edges' not in m and 'nodes' not in m,'mixed snapshot/delta')
                    added=arr(m.get('added_edges'),'added_edges'); updated=arr(m.get('updated_edges'),'updated_edges')
                    edges=added+updated; gone=[uid(x,'removed_edge_ids') for x in arr(m.get('removed_edge_ids'),'removed_edge_ids')]
                    nids=[node_header(n) for n in arr(m.get('added_nodes'),'added_nodes')+arr(m.get('updated_nodes'),'updated_nodes')]
                    nids += [uid(x,'removed_node_ids') for x in arr(m.get('removed_node_ids'),'removed_node_ids')]
                check(len(nids)==len(set(nids)),'duplicate/conflicting node operation')
                ids=[edge_header(e) for e in edges]+gone
                check(len(ids)==len(set(ids)),'duplicate/conflicting edge operation')
                # Transactional cache copy, bounded by capacity. No publish until full batch ready.
                cache=OrderedDict() if authorized_resync else self.cache.copy()
                updates=[]; hits=0; cached_poses=sum(poses_in_key(k) for k in cache)
                for e in edges:
                    eid=e['edge_id']
                    try:
                        p=prepare(e,self.max_poses); key=p.key()
                        # Ground optional geometry is not a cost dependency; owner validates it.
                        if key in cache:
                            a,b=cache[key]; cache.move_to_end(key); hits+=1
                        else:
                            a,b=bounds(p,self.kernel,self._rotation_cost_per_rad)
                        weight=float((a+b)/2)
                        check(isfinite(weight) and weight>0,'weight outside positive float64 range')
                        publication=dict(edge_id=eid,operation='PUBLISH',weight=weight,
                                         cost_lower=outward(a,False),cost_upper=outward(b,True))
                        if key not in cache and self.cap and poses_in_key(key)<=self.cache_pose_budget:
                            size=poses_in_key(key)
                            while cache and (len(cache)>=self.cap or cached_poses+size>self.cache_pose_budget):
                                evicted,_=cache.popitem(last=False); cached_poses-=poses_in_key(evicted)
                            cache[key]=(a,b); cached_poses+=size
                        updates.append(publication)
                    except (ContractError,OverflowError) as ex:
                        updates.append(dict(edge_id=eid,operation='WITHDRAW',reason='UNPRICEABLE',detail=str(ex)))
                updates.extend(dict(edge_id=eid,operation='WITHDRAW',reason='REMOVED') for eid in gone)
            except (ContractError,TypeError,ValueError,OverflowError,RecursionError) as e:
                return self._fault(str(e))
            # All accepted changes become visible together. No topology is kept.
            self.cache=cache; self.revision=v; self.last_batch=raw; self.frame=frame; self.desynced=False
            return self._response('APPLY',base_graph_version=None if initial else m['base_graph_version'],
                                  replace_all_weights=initial,atomic=True,weights=updates,cache_hits=hits,
                                  cache_entries=len(cache),cached_poses=cached_poses,unpriceable=sum(u.get('reason')=='UNPRICEABLE' for u in updates))
