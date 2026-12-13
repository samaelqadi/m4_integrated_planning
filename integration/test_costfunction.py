import unittest, os, math, json, random, copy, subprocess, sys
from pathlib import Path
from fractions import Fraction as Q
from m4_costfunction import (CostFunction,PythonKernel,DafnyKernel,WEIGHTS,prepare,bounds,sqrt_band,shared,DEFAULT_MAX_BATCH_BYTES)

def kernel(): return DafnyKernel() if os.getenv('M4_TEST_BACKEND')=='dafny' else PythonKernel()
def edge(i=1,move='CRAWL_FORWARD',L=5,H=5,A=0,D=0,geo=None):
    e={'edge_id':i,'source_id':0,'target_id':1,'movement_type':move,'validated_at_ns':100,
       'features':{'path_length_m':L,'horizontal_length_m':H,'ascent_m':A,'descent_m':D,'total_abs_yaw_change_rad':0}}
    if geo is not None:e['geometry']=geo
    return e

def meta(v,g='mission-1'): return {'schema_version':'1.0','graph_id':g,'graph_version':v,'coordinate_frame':'map','timestamp_ns':100+v}
def snapshot(v=1,edges=None,g='mission-1'):return {'metadata':meta(v,g),'nodes':[],'edges':[] if edges is None else edges}
def delta(v,parent,added=(),updated=(),removed=(),g='mission-1'):
    return {'metadata':meta(v,g),'base_graph_version':parent,'added_nodes':[],'updated_nodes':[],'removed_node_ids':[],
            'added_edges':list(added),'updated_edges':list(updated),'removed_edge_ids':list(removed)}
def poses(*p):return [[x,0,z,0] for x,z in p]

class TestCost(unittest.TestCase):
    def setUp(self):self.k=kernel();self.s=CostFunction(kernel=self.k,cache_capacity=3);self.s.select_graph('mission-1')
    def price(self,e):return bounds(prepare(e,4096),self.k)
    def test_crawl_direction_and_slopes(self):
        for L,H,A,D in [(5,5,0,0),(5,4,3,0),(5,4,0,3),(12,8,4,4)]:
            f=self.price(edge(move='CRAWL_FORWARD',L=L,H=H,A=A,D=D)); b=self.price(edge(move='CRAWL_BACKWARD',L=L,H=H,A=A,D=D)); exp=Q(L-D)+WEIGHTS[1]*A+WEIGHTS[2]*D
            self.assertEqual(f,b);self.assertEqual(f,(exp,exp))
    def test_flight_straight(self):
        for H,A,D,L in [(4,3,0,5),(4,0,3,5),(2,0,0,2),(0,2,0,2),(0,0,2,2)]:
            s=min(Q(H),Q(3,2)*(A+D)); c=WEIGHTS[3]*(H-s)+WEIGHTS[4]*A+WEIGHTS[5]*D+WEIGHTS[8]*s
            self.assertEqual(self.price(edge(move='FLY',H=H,A=A,D=D,L=L)),(c,c))
    def test_equal_aggregates_different_flight(self):
        # Two 3-4-5 diagonals followed by unit steps. Same totals, different S.
        a=edge(move='FLY',L=6,H=4,A=4,geo=poses((0,0),(4,3),(4,4)))
        b=edge(move='FLY',L=6,H=4,A=4,geo=poses((0,0),(3,4),(4,4)))
        self.assertEqual(self.price(a),(4*WEIGHTS[8]+4*WEIGHTS[4],)*2)
        self.assertEqual(self.price(b),(3*WEIGHTS[8]+WEIGHTS[3]+4*WEIGHTS[4],)*2)
        self.assertLess(self.price(a)[1],self.price(b)[0])
        a.pop('geometry');self.assertRaises(ValueError,self.price,a)
    def test_transition_once_and_rotation(self):
        c=self.price(edge(move='FLY',L=5,H=4,A=3))[0]
        self.assertEqual(self.price(edge(move='TAKEOFF',L=5,H=4,A=3))[0],c+WEIGHTS[6])
        self.assertEqual(self.price(edge(move='LAND',L=5,H=4,A=3))[0],c+WEIGHTS[7])
        self.assertEqual(self.price(edge(move='TAKEOFF',L=0,H=0)),(WEIGHTS[6],)*2)
        self.assertEqual(self.price(edge(move='LAND',L=0,H=0)),(WEIGHTS[7],)*2)
        r=edge(move='ROTATE',L=0,H=0);r['features']['total_abs_yaw_change_rad']=1.5
        self.assertEqual(bounds(prepare(r,4096),self.k,Q(1,2)),(Q(3,4),)*2)
        self.assertRaises(ValueError,self.price,r)
        self.assertRaises(ValueError,self.price,edge(move='ROTATE'))
    def test_rotation_angle_cache_and_updates(self):
        s=CostFunction(kernel=self.k,rotation_cost_per_rad=0.5);s.select_graph('mission-1')
        def rot(i,a):
            e=edge(i,move='ROTATE',L=0,H=0);e['features']['total_abs_yaw_change_rad']=a;return e
        r=s.process(snapshot(edges=[rot(1,1.),rot(2,2.),rot(3,1.)]))
        self.assertEqual([x['weight'] for x in r['weights']],[0.5,1.,0.5]);self.assertEqual(r['cache_hits'],1)
        r=s.process(delta(2,1,updated=[rot(1,3.)]));self.assertEqual(r['weights'][0]['weight'],1.5);self.assertEqual(r['cache_hits'],0)
        r=s.process(delta(3,2,updated=[rot(1,0.)]));self.assertEqual(r['weights'][0]['operation'],'WITHDRAW')
        r=s.process(delta(4,3,updated=[rot(1,1.)]));self.assertEqual(r['weights'][0]['weight'],0.5);self.assertEqual(r['cache_hits'],1)
    def test_rotation_invalid_inputs_and_configuration(self):
        e=edge(move='ROTATE',L=0,H=0)
        for bad in (0,-1,True,None,float('nan'),float('inf')):
            e['features']['total_abs_yaw_change_rad']=bad
            self.assertRaises(ValueError,prepare,e,4096)
            if bad is not None:self.assertRaises(ValueError,CostFunction,rotation_cost_per_rad=bad)
        del e['features']['total_abs_yaw_change_rad'];self.assertRaises(ValueError,prepare,e,4096)
        e['features']['total_abs_yaw_change_rad']=1.
        p=prepare(e,4096);self.assertRaises(ValueError,bounds,p,self.k)
        self.assertRaises(ValueError,bounds,p,self.k,Q(0))
        e['geometry']=[[0,0,0,0],[1,0,0,1]];self.assertRaises(ValueError,prepare,e,4096)
    def test_degenerate_crawl_never_published(self):
        r=self.s.process(snapshot(edges=[edge(move='CRAWL_FORWARD',L=0,H=0),edge(2,move='CRAWL_BACKWARD',L=0,H=0)]))
        self.assertEqual([x['operation'] for x in r['weights']],['WITHDRAW','WITHDRAW'])
    def test_rotation_additivity_and_extremes(self):
        def price(a,k):
            e=edge(move='ROTATE',L=0,H=0);e['features']['total_abs_yaw_change_rad']=a
            return bounds(prepare(e,4096),self.k,k)[0]
        for a,b in [(0.25,0.5),(1.,2.),(4.,8.)]:
            self.assertEqual(price(a+b,Q(1,2)),price(a,Q(1,2))+price(b,Q(1,2)))
        self.assertRaises(ValueError,price,5e-324,Q(1,2))
        with self.assertRaises((ValueError,OverflowError)):price(1e308,Q(10))
    def test_subdivision(self):
        a=edge(move='TAKEOFF',L=5,H=4,A=3,geo=poses((0,0),(4,3)))
        b=edge(move='TAKEOFF',L=5,H=4,A=3,geo=poses((0,0),(2,1.5),(4,3)))
        self.assertEqual(self.price(a),self.price(b))
    def test_geometry_consistency(self):
        a=edge(move='FLY',L=5,H=4,A=3,geo=poses((0,0),(4,3)))
        self.assertEqual(self.price(a),self.price(edge(move='FLY',L=5,H=4,A=3)))
        a['features']['ascent_m']=2;self.assertRaises(ValueError,self.price,a)
    def test_initial_and_withdraw_restore(self):
        r=self.s.process(snapshot(edges=[edge()])); self.assertEqual(r['weights'][0]['weight'],5);self.assertTrue(r['replace_all_weights'])
        r=self.s.process(delta(2,1,removed=[1]));self.assertEqual(r['weights'],[{'edge_id':1,'operation':'WITHDRAW','reason':'REMOVED'}])
        self.assertEqual(self.s.process(delta(1,0,added=[edge()]))['status'],'IGNORE')
        r=self.s.process(delta(3,2,added=[edge()]));self.assertEqual(r['weights'][0]['weight'],5);self.assertEqual(r['cache_hits'],1)
    def test_conflict_and_recovery(self):
        self.s.process(snapshot(edges=[edge()])); d=delta(2,1,removed=[1]);self.s.process(d)
        self.assertEqual(self.s.process(d)['status'],'DUPLICATE')
        r=self.s.process(delta(2,1,updated=[edge()]));self.assertTrue(r['invalidate_graph_weights']);self.assertEqual(r['status'],'RESYNC_REQUIRED')
        self.assertEqual(self.s.process(delta(3,2,added=[edge()]))['status'],'RESYNC_REQUIRED')
        self.assertEqual(self.s.process(snapshot(2,[edge()]),authorized_resync=True)['status'],'RESYNC_REQUIRED')
        r=self.s.process(snapshot(4,[edge()],),authorized_resync=True);self.assertTrue(r['replace_all_weights']);self.assertEqual(r['status'],'APPLY')
    def test_out_of_order_batches(self):
        self.s.process(snapshot(edges=[edge(1)]));r=self.s.process(delta(3,2,added=[edge(2)]));self.assertEqual(r['status'],'RESYNC_REQUIRED');self.assertEqual(self.s.revision,1)
        self.assertEqual(self.s.process(delta(2,1,removed=[1]))['status'],'RESYNC_REQUIRED')
        r=self.s.process(snapshot(4,[edge(2)]),authorized_resync=True);self.assertTrue(r['replace_all_weights']);self.assertEqual([x['edge_id'] for x in r['weights']],[2])
    def test_ordered_cross_edge(self):
        self.s.process(snapshot(edges=[edge(1)]));self.assertEqual(self.s.process(delta(2,1,removed=[1]))['weights'][0]['operation'],'WITHDRAW')
        self.assertEqual(self.s.process(delta(3,2,added=[edge(2)]))['weights'][0]['edge_id'],2)
    def test_bad_geometry_withdrawal(self):
        self.s.process(snapshot(edges=[edge()]));r=self.s.process(delta(2,1,updated=[edge(L=float('nan'))]));self.assertEqual(r['status'],'APPLY');self.assertEqual(r['weights'][0]['operation'],'WITHDRAW');self.assertEqual(self.s.revision,2)
        self.assertEqual(self.s.process(delta(3,2,updated=[edge()]))['weights'][0]['operation'],'PUBLISH')
    def test_atomic_conflicting_operations(self):
        self.s.process(snapshot(edges=[edge()]));old=self.s.cache.copy();r=self.s.process(delta(2,1,updated=[edge(L=6,H=6)],removed=[1]));self.assertEqual(r['status'],'RESYNC_REQUIRED');self.assertEqual(self.s.cache,old);self.assertEqual(self.s.revision,1);self.assertNotIn('weights',r)
    def test_reset_and_foreign_messages(self):
        self.s.process(snapshot(edges=[edge()]));self.s.select_graph('mission-2');self.assertEqual(len(self.s.cache),0);self.assertIsNone(self.s.revision)
        self.assertEqual(self.s.process(snapshot(9,[edge()]))['status'],'IGNORE');self.assertEqual(self.s.process(snapshot(0,[edge()],g='mission-2'))['status'],'APPLY')
        self.assertEqual(self.s.process(delta(10,9,removed=[1]))['status'],'IGNORE')
    def test_bounded_cache_long_mission(self):
        self.s.process(snapshot());
        for v in range(2,1002):
            r=self.s.process(delta(v,v-1,added=[edge(v,L=v,H=v)],removed=[v-1]));self.assertEqual(r['status'],'APPLY');self.assertLessEqual(len(self.s.cache),3)
        self.assertFalse(hasattr(self.s,'revisions'));self.assertLess(len(self.s.last_batch),2000)
    def test_cache_pose_budget(self):
        s=CostFunction(kernel=self.k,cache_capacity=10,cache_pose_budget=4);s.select_graph('mission-1')
        a=edge(1,'FLY',L=6,H=4,A=4,geo=poses((0,0),(4,3),(4,4)))
        b=edge(2,'FLY',L=6,H=4,A=4,geo=poses((0,0),(3,4),(4,4)))
        r=s.process(snapshot(edges=[a,b]));self.assertEqual(r['cache_entries'],1);self.assertEqual(r['cached_poses'],3)
    def test_resync_not_older_than_seen(self):
        self.s.process(snapshot(edges=[edge()]));self.s.process(delta(5,4))
        self.assertEqual(self.s.process(snapshot(4,[edge()]),authorized_resync=True)['status'],'RESYNC_REQUIRED')
        self.assertEqual(self.s.process(snapshot(5,[edge()]),authorized_resync=True)['status'],'APPLY')
    def test_bad_revision_or_unknown_scope_fails_closed(self):
        for bad in (-1, 2**64, None, True, '2', 2.0):
            for field in ('graph_version','base_graph_version'):
                with self.subTest(revision=bad,field=field):
                    self.s=CostFunction(kernel=self.k);self.s.select_graph('mission-1');self.s.process(snapshot(edges=[edge()]))
                    d=delta(2,1,removed=[1]);target=d['metadata'] if field=='graph_version' else d;target[field]=bad
                    r=self.s.process(d);self.assertEqual(r['status'],'RESYNC_REQUIRED');self.assertTrue(r['invalidate_graph_weights']);self.assertEqual(self.s.revision,1)
                    self.assertNotIn('weights',r);self.assertEqual(self.s.process(delta(2,1))['status'],'RESYNC_REQUIRED')
        for bad in ({}, {'metadata':{}}, {'metadata':{'graph_id':None}}, None):
            self.s=CostFunction(kernel=self.k);self.s.select_graph('mission-1');self.s.process(snapshot(edges=[edge()]))
            self.assertTrue(self.s.process(bad)['invalidate_graph_weights'])
        self.s=CostFunction(kernel=self.k);self.s.select_graph('mission-1');self.s.process(snapshot(edges=[edge()]))
        foreign=delta(2,1,g='other');foreign['metadata']['graph_version']='invalid'
        self.assertEqual(self.s.process(foreign)['status'],'IGNORE');self.assertFalse(self.s.desynced)
        self.assertEqual(self.s.process(delta(0,0,removed=[1]))['status'],'IGNORE');self.assertFalse(self.s.desynced)

    def test_cache_zero(self):
        s=CostFunction(kernel=self.k,cache_capacity=0);s.select_graph('mission-1');s.process(snapshot(edges=[edge()]));r=s.process(delta(2,1,updated=[edge()]));self.assertEqual(r['cache_hits'],0);self.assertEqual(len(s.cache),0)
    def test_cache_cost_dependencies(self):
        self.s.process(snapshot(edges=[edge()]));r=self.s.process(delta(2,1,updated=[edge(move='CRAWL_BACKWARD')]));self.assertEqual(r['cache_hits'],1)
        r=self.s.process(delta(3,2,updated=[edge(L=6,H=6)]));self.assertEqual(r['cache_hits'],0);self.assertEqual(r['weights'][0]['weight'],6)
    def test_missing_fields_invalid_types(self):
        for bad in [edge(L=-1),edge(L=float('inf')),edge(L=True),edge(move='FLY',L=0,H=0),edge(move='CRAWL_FORWARD',L=1,H=0,A=1),edge(move='INVALID')]:
            with self.assertRaises(ValueError):self.price(bad)
        e=edge();del e['features']['ascent_m'];self.assertRaises(ValueError,self.price,e)
    def test_randomized_geometry_and_legacy_formula(self):
        rng=random.Random(15)
        for i in range(2000):
            pts=[(0,0,0)]; H=L=A=D=S=0.; expected=0.
            for j in range(rng.randint(1,7)):
                dx,dy,dz=[rng.randint(-10,10) for _ in range(3)]
                if dx==dy==dz==0:dx=1
                x,y,z=pts[-1];pts.append((x+dx,y+dy,z+dz));h=math.hypot(dx,dy);v=abs(dz);a=max(dz,0);d=max(-dz,0);s=min(h,1.5*v)
                H+=h;L+=math.hypot(h,dz);A+=a;D+=d;S+=s
                expected+=float(WEIGHTS[3])*(h-s)+float(WEIGHTS[4])*a+float(WEIGHTS[5])*d+float(WEIGHTS[8])*s
            move=rng.choice(['FLY','TAKEOFF','LAND']);expected+=float(WEIGHTS[6] if move=='TAKEOFF' else WEIGHTS[7] if move=='LAND' else 0)
            lo,hi=self.price(edge(move=move,L=L,H=H,A=A,D=D,geo=[[x,y,z,0] for x,y,z in pts]));self.assertLessEqual(lo,hi);self.assertTrue(math.isclose(float((lo+hi)/2),expected,rel_tol=2e-14));self.assertLess(hi-lo,Q('1e-17'))
    def test_roots(self):
        rng=random.Random(9)
        for _ in range(1000):
            x=Q(rng.randrange(0,10**10),rng.randrange(1,10000));a,b=sqrt_band(x);self.assertLessEqual(a*a,x);self.assertLessEqual(x,b*b);self.assertLessEqual(b-a,Q('1e-20'))

    def test_tiny_impossible_horizontal_withdrawal(self):
        self.s.process(snapshot(edges=[edge()]))
        r=self.s.process(delta(2,1,updated=[edge(L=1e-15,H=1e-13)]))
        self.assertEqual(r['status'],'APPLY')
        self.assertEqual(r['weights'][0]['operation'],'WITHDRAW')
        self.assertIn('horizontal length exceeds',r['weights'][0]['detail'])
        self.assertEqual(self.s.process(delta(3,2,updated=[edge()]))['weights'][0]['operation'],'PUBLISH')

    def test_strict_horizontal_and_relative_consistency_at_all_scales(self):
        for scale in (1e-300,1e-100,1e-15,1e-9,1.,1e100,1e300):
            with self.subTest(scale=scale):
                for move in ('CRAWL_FORWARD','FLY','TAKEOFF','LAND'):
                    with self.assertRaises(ValueError): self.price(edge(move=move,L=scale,H=100*scale))
                    with self.assertRaises(ValueError): self.price(edge(move=move,L=scale,H=math.nextafter(scale,math.inf)))
                    with self.assertRaises(ValueError): self.price(edge(move=move,L=scale,H=scale,A=scale))
                    with self.assertRaises(ValueError): self.price(edge(move=move,L=scale,H=scale/100))
                    lo,hi=self.price(edge(move=move,L=scale,H=scale))
                    self.assertGreater(lo,0); self.assertLessEqual(lo,hi)
                # Rounded valid diagonal geometry remains admissible.
                h=4*scale; a=3*scale; length=math.hypot(h,a)
                self.assertGreater(self.price(edge(move='FLY',L=length,H=h,A=a))[0],0)

    def test_tiny_root_relative_resolution_and_pose_consistency(self):
        for scale in (1e-300,1e-100,1e-25,1e-15):
            v=Q.from_float(scale); q=2*v*v; lo,hi=sqrt_band(q)
            self.assertGreater(lo,0); self.assertLessEqual(lo*lo,q);self.assertLessEqual(q,hi*hi)
            self.assertLessEqual(hi-lo,lo*Q('1e-20'))
            geo=[[0,0,0,0],[scale,scale,scale,0]]
            L=math.hypot(scale,scale,scale);H=math.hypot(scale,scale)
            self.assertGreater(self.price(edge(move='FLY',L=L,H=H,A=scale,geo=geo))[0],0)
            # Same feasible aggregate shape, but 100x smaller than the poses.
            with self.assertRaises(ValueError): self.price(edge(move='FLY',L=L/100,H=H/100,A=scale/100,geo=geo))

    def test_transport_fault_latches_until_resync(self):
        self.s.process(snapshot(edges=[edge()]))
        old=self.s.cache.copy()
        r=self.s.transport_fault('lost record');self.assertTrue(r['invalidate_graph_weights'])
        self.assertEqual(r['status'],'RESYNC_REQUIRED');self.assertEqual(self.s.revision,1)
        self.assertEqual(self.s.cache,old)
        self.assertEqual(self.s.process(delta(2,1,removed=[1]))['status'],'RESYNC_REQUIRED')
        r=self.s.process(snapshot(3,[]),authorized_resync=True)
        self.assertTrue(r['replace_all_weights']);self.assertEqual(r['weights'],[])

class TestTransport(unittest.TestCase):
    def run_cli(self,records,limit=1024):
        backend='dafny' if os.getenv('M4_TEST_BACKEND')=='dafny' else 'python'
        data=b''.join(x if isinstance(x,bytes) else (json.dumps(x)+'\n').encode('utf-8') for x in records)
        cmd=[sys.executable,'run_costfunction.py','--backend',backend]
        if limit is not None: cmd+=['--max-batch-bytes',str(limit)]
        r=subprocess.run(cmd,input=data,capture_output=True,cwd=Path(__file__).parent)
        self.assertEqual(r.returncode,0,r.stderr.decode(errors='replace'))
        return [json.loads(line) for line in r.stdout.splitlines()]

    def test_rotation_cli(self):
        backend='dafny' if os.getenv('M4_TEST_BACKEND')=='dafny' else 'python'
        e=edge(move='ROTATE',L=0,H=0);e['features']['total_abs_yaw_change_rad']=2.
        data='\n'.join(map(json.dumps,[{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[e])]))+'\n'
        for args,operation in [([], 'WITHDRAW'),(['--rotation-cost-per-rad','0.5'],'PUBLISH')]:
            r=subprocess.run([sys.executable,'run_costfunction.py','--backend',backend]+args,input=data,text=True,capture_output=True,cwd=Path(__file__).parent,check=True)
            w=json.loads(r.stdout.splitlines()[1])['weights'][0];self.assertEqual(w['operation'],operation)
            if operation=='PUBLISH':self.assertEqual(w['weight'],1.)
    def test_actual_cli_oversized_withdrawal_and_recovery(self):
        oversized=delta(2,1,removed=[1]);oversized['padding']='x'*10000
        r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),oversized,
                        delta(3,2,added=[edge(2)]),{'control':'RESYNC','snapshot':snapshot(4,[])},delta(5,4,added=[edge(2)])])
        self.assertEqual([x['status'] for x in r],['GRAPH_SELECTED','APPLY','RESYNC_REQUIRED','RESYNC_REQUIRED','APPLY','APPLY'])
        self.assertEqual(r[1]['weights'][0]['weight'],5)
        self.assertTrue(r[2]['invalidate_graph_weights']);self.assertTrue(r[3]['invalidate_graph_weights'])
        self.assertEqual(r[2]['graph_id'],'mission-1');self.assertEqual(r[2]['graph_version'],1)
        self.assertTrue(r[4]['replace_all_weights']);self.assertEqual(r[4]['weights'],[])
        self.assertEqual(r[5]['weights'][0]['edge_id'],2)

    def test_actual_cli_tiny_inconsistent_distance_withdrawal(self):
        r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),
                        delta(2,1,updated=[edge(L=1e-15,H=1e-13)]),delta(3,2,updated=[edge()])])
        self.assertEqual(r[1]['weights'][0]['weight'],5)
        self.assertEqual(r[2]['status'],'APPLY')
        self.assertEqual(r[2]['weights'][0]['operation'],'WITHDRAW')
        self.assertEqual(r[2]['weights'][0]['reason'],'UNPRICEABLE')
        self.assertEqual(r[3]['weights'][0]['weight'],5)

    def test_cli_invalid_encoding_and_json(self):
        for bad in (b'not json\n', b'\xff\n', b'[]\n'):
            r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),bad,delta(2,1)])
            self.assertEqual(r[2]['status'],'RESYNC_REQUIRED');self.assertTrue(r[2]['invalidate_graph_weights'])
            self.assertEqual(r[3]['status'],'RESYNC_REQUIRED')

    def test_cli_malformed_active_revision_withdrawal(self):
        for bad in (-1, 2**64, None, True, '2', 2.0):
            with self.subTest(revision=bad):
                update=delta(2,1,removed=[1]);update['metadata']['graph_version']=bad
                r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),update,
                                delta(2,1,removed=[1]),{'control':'RESYNC','snapshot':snapshot(3,[])},delta(4,3,added=[edge(2)])])
                self.assertEqual([x['status'] for x in r],['GRAPH_SELECTED','APPLY','RESYNC_REQUIRED','RESYNC_REQUIRED','APPLY','APPLY'])
                self.assertEqual(r[1]['weights'][0]['weight'],5)
                self.assertTrue(r[2]['invalidate_graph_weights']);self.assertEqual(r[2]['graph_version'],1)
                self.assertTrue(r[4]['replace_all_weights']);self.assertEqual(r[4]['weights'],[])
                self.assertEqual(r[5]['weights'][0]['edge_id'],2)

    def assert_duplicate_fault_and_recovery(self, ambiguous):
        r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),ambiguous,
                        delta(2,1,removed=[1]),{'control':'RESYNC','snapshot':snapshot(3,[])},delta(4,3,added=[edge(2)])],limit=4096)
        self.assertEqual([x['status'] for x in r],['GRAPH_SELECTED','APPLY','RESYNC_REQUIRED','RESYNC_REQUIRED','APPLY','APPLY'])
        self.assertEqual(r[1]['weights'][0]['weight'],5)
        self.assertEqual(r[2]['reason'],'duplicate JSON field name')
        self.assertTrue(r[2]['invalidate_graph_weights'])
        self.assertEqual(r[2]['graph_id'],'mission-1')
        self.assertEqual(r[2]['graph_version'],1)
        self.assertNotIn('weights',r[2])
        self.assertTrue(r[3]['invalidate_graph_weights'])
        self.assertTrue(r[4]['replace_all_weights']);self.assertEqual(r[4]['weights'],[])
        self.assertEqual(r[5]['weights'][0]['edge_id'],2)

    def test_cli_duplicate_removal_fields(self):
        raw=json.dumps(delta(2,1,removed=[1]),separators=(',',':')).encode()
        for replacement in (b'"removed_edge_ids":[1],"removed_edge_ids":[]',
                            b'"removed_edge_ids":[],"removed_edge_ids":[1]',
                            b'"removed_edge_ids":[1],"removed_edge_ids":[1]'):
            with self.subTest(replacement=replacement):
                self.assert_duplicate_fault_and_recovery(raw.replace(b'"removed_edge_ids":[1]',replacement)+b'\n')

    def test_cli_duplicate_graph_scope(self):
        raw=json.dumps(delta(2,1,removed=[1]),separators=(',',':')).encode()
        for replacement in (b'"graph_id":"mission-1","graph_id":"foreign"',
                            b'"graph_id":"foreign","graph_id":"mission-1"'):
            with self.subTest(replacement=replacement):
                self.assert_duplicate_fault_and_recovery(raw.replace(b'"graph_id":"mission-1"',replacement)+b'\n')

    def test_cli_duplicate_nested_and_control_fields(self):
        raw=json.dumps(delta(2,1,updated=[edge()]),separators=(',',':')).encode()
        cases=[raw.replace(b'"path_length_m":5',b'"path_length_m":5,"path_length_m":5'),
               raw.replace(b'"graph_version":2',b'"graph_version":2,"graph_version":1'),
               raw[:-1]+b',"extra":[{"a":{"b":1,"b":2}}]}',
               raw.replace(b'"path_length_m":5',b'"path_length_m":5,"path_length_\\u006d":5'),
               b'{"control":"SELECT_GRAPH","control":"RESYNC","graph_id":"foreign","snapshot":{}}',
               json.dumps({'control':'RESYNC','snapshot':snapshot(3,[edge()])},separators=(',',':')).encode().replace(b'"edge_id":1',b'"edge_id":1,"edge_id":2')]
        for data in cases:
            with self.subTest(data=data): self.assert_duplicate_fault_and_recovery(data+b'\n')

    def test_cli_duplicate_before_graph_selected(self):
        r=self.run_cli([b'{"control":"SELECT_GRAPH","graph_id":"mission-1","graph_id":"foreign"}\n',
                        {'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()])])
        self.assertEqual(r[0]['status'],'INPUT_ERROR');self.assertFalse(r[0]['invalidate_graph_weights'])
        self.assertEqual(r[0]['reason'],'duplicate JSON field name');self.assertIsNone(r[0]['graph_id'])
        self.assertEqual(r[2]['status'],'APPLY')

    def test_cli_default_large_recovery(self):
        # Real 200,000-edge snapshot with actual schema; no CLI limit override.
        recovery=snapshot(3,[edge(i,L=1+i%31,H=1+i%31) for i in range(200000)])
        control={'control':'RESYNC','snapshot':recovery}
        # Compact wire encoding, including envelope; deliberately exceeds old default.
        line=(json.dumps(control,separators=(',',':'))+'\n').encode()
        self.assertGreater(len(line),32*1024*1024)
        self.assertLessEqual(len(line),DEFAULT_MAX_BATCH_BYTES)
        r=self.run_cli([{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()]),
                        delta(3,2,removed=[1]),line,delta(4,3,removed=[1],updated=[edge(2,L=9,H=9)])],limit=None)
        self.assertEqual([x['status'] for x in r],['GRAPH_SELECTED','APPLY','RESYNC_REQUIRED','APPLY','APPLY'])
        self.assertTrue(r[2]['invalidate_graph_weights']);self.assertTrue(r[3]['replace_all_weights'])
        self.assertEqual(len(r[3]['weights']),200000);self.assertEqual(r[3]['unpriceable'],0)
        for i,w in enumerate(r[3]['weights']):
            self.assertEqual((w['edge_id'],w['operation'],w['weight'],w['cost_lower'],w['cost_upper']),(i,'PUBLISH',1+i%31,1+i%31,1+i%31))
        self.assertEqual(r[4]['weights'][0]['weight'],9)
        self.assertEqual(r[4]['weights'][1],{'edge_id':1,'operation':'WITHDRAW','reason':'REMOVED'})
        print(f'\n200000-edge recovery wire size: {len(line)} bytes; incorrect weights: 0')

    def test_cli_fault_without_active_graph(self):
        r=self.run_cli([b'x'*3000+b'\n',{'control':'SELECT_GRAPH','graph_id':'mission-1'},snapshot(edges=[edge()])])
        self.assertEqual(r[0]['status'],'INPUT_ERROR');self.assertFalse(r[0]['invalidate_graph_weights'])
        self.assertEqual(r[2]['status'],'APPLY')

if __name__=='__main__': unittest.main()
