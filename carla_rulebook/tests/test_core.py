"""Offline unit/regression tests for the canonical package: no CARLA required."""
import csv
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from shapely.geometry import box,Point
from carla_rulebook import project
from carla_rulebook import carla_view
from carla_rulebook import geometry
from carla_rulebook import planning

class CoreTests(unittest.TestCase):
    def setUp(self):
        self.route=[(float(x),float(x),0.) for x in range(0,101)]
        self.road=box(-5,-4,104,4)
        self.config=replace(planning.Model(),horizon_steps=2,beam_width=25)
    def test_bicycle_integrator_straight(self):
        q=planning.State(0,0,0,1.,0.)
        q=planning.rk4_step(q,0,0,.1,2.7)
        self.assertAlmostEqual(q.x,.1,9);self.assertAlmostEqual(q.y,0.,9)
    def test_bicycle_integrator_steer(self):
        q=planning.State(0,0,0,5.,math.radians(3))
        new=planning.rk4_step(q,0,0,.1,2.7)
        self.assertGreater(new.yaw,0)
        self.assertGreater(new.y,0)
    def test_geometry_projection(self):
        s,d,yaw=geometry.route_projection(self.route,23,2)
        self.assertAlmostEqual(s,23);self.assertAlmostEqual(d,2);self.assertAlmostEqual(yaw,0)
    def test_model_reject_bad(self):
        with self.assertRaises(ValueError):planning.model_from_dict({'speed_min_mps':4,'speed_initial_mps':0})
        with self.assertRaises(ValueError):planning.model_from_dict({'unknown_field':4})
    def test_sampling_collision_is_hard_constraint(self):
        parent=planning.Node(0,0,planning.State(-1.35,0,0,0,0),None,None,0,0,0,(0,0,0),[])
        from shapely.prepared import prep
        outcome,why=planning.primitive(parent,0,0,self.config,self.route,self.road,prep(self.road),box(-1,-1,1,1))
        self.assertIsNone(outcome);self.assertEqual(why,'invalid_source_hard_obstacle_collision')
    def test_diverse_pruning(self):
        cfg=replace(self.config,beam_width=2)
        rows=[planning.Node(i,1,planning.State(i,0,0,1,0),0,(0,0),float(i),0,0,(0,0,0),[]) for i in range(1,20)]
        got=planning.select_diverse_candidates(rows,cfg)
        self.assertLessEqual(len(got),2)
    def test_selection_opposed_priorities(self):
        a=planning.Node(1,2,planning.State(1,0,0,2,0),0,(0,0),2,0,0,(0.,4.,0.),[])
        b=planning.Node(2,2,planning.State(1,0,0,2,0),0,(0,0),2,0,0,(2.,0.,0.),[])
        nodes={0:planning.Node(0,0,planning.State(0,0,0,0,0),None,None,0,0,0,(0,0,0),[]),1:a,2:b}
        self.assertEqual(planning.select_path(nodes,[a,b],'safety_first',0)[-1].node_id,1)
        self.assertEqual(planning.select_path(nodes,[a,b],'corridor_first',0)[-1].node_id,2)
    def test_motion_search_runs(self):
        start=planning.State(-1.35,0,0,0,0)
        nodes,term,layers,rejected=planning.search(self.route,self.road,self.config,start,box(57,-1,58,1))
        self.assertEqual(len(layers),2)
        self.assertLessEqual(len(term),25)
        for p in ('safety_first','corridor_first'):
            path=planning.select_path(nodes,term,p,.25)
            trace=planning.samples_of(path,self.config,p)
            self.assertAlmostEqual(trace[0]['t_s'],0.)
            self.assertAlmostEqual(trace[-1]['t_s'],2.)
    def test_replay_interpolation(self):
        rows=[{'t_s':'0','x_m':'0','y_m':'1','yaw_rad':'0'},{'t_s':'1','x_m':'2','y_m':'1','yaw_rad':'0'}]
        mid=carla_view.interpolate(rows,.5)
        self.assertAlmostEqual(mid.x,1.)
        self.assertFalse(carla_view.sequence(rows,1.)[-1].original)
    def test_commonroad_xml_and_csv(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td);road=path/'road.xml';csv_path=path/'route.csv'
            parts=['<commonRoad>']
            for n in (39,38,40,58,60):
                x=n-39
                left=''.join(f'<point><x>{xx}</x><y>2</y></point>' for xx in (x,x+1))
                right=''.join(f'<point><x>{xx}</x><y>-2</y></point>' for xx in (x,x+1))
                parts.append(f'<lanelet id="{n}"><leftBound>{left}</leftBound><rightBound>{right}</rightBound></lanelet>')
            road.write_text(''.join(parts)+'</commonRoad>')
            poly,count=geometry.read_road(road)
            self.assertEqual(count,5)
            self.assertFalse(poly.is_empty)
            with csv_path.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=['x_m','y_m','s_m']);w.writeheader();w.writerow({'x_m':0,'y_m':0,'s_m':0});w.writerow({'x_m':2,'y_m':0,'s_m':2})
            self.assertEqual(len(geometry.read_route(csv_path)),2)
    def test_plan_writes_two_provenanced_csvs(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);data=root/'data';data.mkdir();scen=root/'scenarios';scen.mkdir()
            csvfile=data/'route.csv'
            with csvfile.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=['x_m','y_m','s_m']);w.writeheader()
                for i in range(105):w.writerow({'x_m':i,'y_m':0.,'s_m':i})
            mapfile=data/'road.xml'
            parts=['<commonRoad>']
            for id in (39,38,40,58,60):
                left='<point><x>-5</x><y>4</y></point><point><x>104</x><y>4</y></point>'
                right='<point><x>-5</x><y>-4</y></point><point><x>104</x><y>-4</y></point>'
                parts.append(f'<lanelet id="{id}"><leftBound>{left}</leftBound><rightBound>{right}</rightBound></lanelet>')
            mapfile.write_text(''.join(parts)+'</commonRoad>')
            model=planning.Model(horizon_steps=2,beam_width=25)
            (scen/'test.json').write_text(json.dumps({'model':{**model.__dict__},'start_state':{'x':-1.35,'y':0,'yaw':0,'v':0,'steer':0},'min_progress_m':.1,'obstacle_polygon_cr_xy_m':[[60,-1],[61,-1],[61,1],[60,1]],'obstacle_center_cr_xy_m':[60.5,0.], 'hard_margin_m':.1}))
            old=project.DATA,project.SCENARIOS,project.RUNS,project.ROUTE_HASH,project.MAP_HASH
            try:
                project.DATA=data;project.SCENARIOS=scen;project.RUNS=root/'runs'
                project.ROUTE_HASH=project.sha256(csvfile);project.MAP_HASH=project.sha256(mapfile)
                output,report=project.plan('test')
                self.assertTrue((output/'safety_first.csv').exists())
                self.assertTrue((output/'corridor_first.csv').exists())
                self.assertFalse(report['original_rulebook_planner_used'])
                d,r,traces=project.last_plan('test')
                self.assertEqual(d,output);self.assertTrue(traces['safety_first'])
            finally:
                project.DATA,project.SCENARIOS,project.RUNS,project.ROUTE_HASH,project.MAP_HASH=old

if __name__=='__main__':unittest.main()

class ObservationTests(unittest.TestCase):
    def test_stability_gate(self):
        from carla_rulebook.capture import StableGate
        gate=StableGate()
        v={'xyz':(0.,0.,0.),'yaw':0.,'velocity':(0.,0.,0.)}
        o={'xyz':(4.,0.,0.),'yaw':0.,'velocity':(0.,0.,0.)}
        good=False
        for i in range(35):
            good=gate.update(i+1,i*.05,v,o)
        self.assertTrue(good)
    def test_stability_gate_rejects_motion(self):
        from carla_rulebook.capture import StableGate
        gate=StableGate()
        v={'xyz':(0.,0.,0.),'yaw':0.,'velocity':(0.25,0.,0.)}
        o={'xyz':(4.,0.,0.),'yaw':0.,'velocity':(0.,0.,0.)}
        self.assertFalse(any(gate.update(i+1,i*.05,v,o) for i in range(35)))
    def test_coordinate_transform(self):
        from carla_rulebook.capture import _origin_from_center,_body_center
        class O:pass
        bb=O();bb.location=O();bb.location.x=.03;bb.location.y=.02
        x,y=_origin_from_center(100,-4,180,bb)
        p={'xyz':(x,y,0.),'yaw':180}
        a,b=_body_center(p,bb)
        self.assertAlmostEqual(a,100,8);self.assertAlmostEqual(b,-4,8)
