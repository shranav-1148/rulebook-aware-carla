"""Offline contract tests for the actual upstream solver adapter.

These do not claim to test RPPSolver numerics (not installed in this test env).
"""
from pathlib import Path
import math
import tempfile
import unittest
from unittest.mock import patch

from carla_rulebook import original,project


class OriginalBackendContractTests(unittest.TestCase):
    def test_no_original_solver_without_installed_checkout(self):
        with tempfile.TemporaryDirectory() as empty:
            with patch.dict('os.environ', {'RULEBOOK_UPSTREAM_HOME': empty}):
                with patch.object(Path, 'home', return_value=Path(empty)):
                    with patch.object(project, 'ROOT', Path(empty)):
                        with self.assertRaises(FileNotFoundError):
                            original.find_upstream()

    def test_priority_changes_only_r9_r5_relationship(self):
        a=original.priority_text(True)
        b=original.priority_text(False)
        self.assertIn('R9_Safety_Distance R5_Corridor',a)
        self.assertIn('R5_Corridor R9_Safety_Distance',b)
        self.assertNotIn('R5_Corridor R9_Safety_Distance',a)
        self.assertNotIn('R9_Safety_Distance R5_Corridor',b)
        self.assertIn('R1_Collision_Avoidance R8_Road_Boundaries',a)
        self.assertEqual(a.splitlines()[0],b.splitlines()[0])
        self.assertEqual(a.splitlines()[-1],b.splitlines()[-1])

    def test_measured_cone_bounding_box(self):
        box=original.obstacle_rectangle([[1.,2.],[2.,2.],[2.,4.],[1.,4.],[1.,2.]])
        self.assertEqual(box['center'],[1.5,3.])
        self.assertEqual(box['length_m'],1.)
        self.assertEqual(box['width_m'],2.)

    def test_invalid_cone_rejected(self):
        with self.assertRaises(ValueError):original.obstacle_rectangle([[1.,2.],[1.,3.]])

    def test_goal_from_route(self):
        route=[(0.,0.,0.),(10.,10.,0.),(25.,25.,0.),(60.,60.,0.)]
        options=original.rulebook_options({'original_rulebook':{'steps':40,'goal_ahead_m':30}})
        goal=original.goal_spec(route,{'x':3.,'y':0.},options)
        self.assertAlmostEqual(goal['station_m'],33.)
        self.assertAlmostEqual(goal['x'],33.)
        self.assertEqual(goal['time_step'],150)

    def test_safety_distance_parameter_defaults_and_override(self):
        defaults = original.rulebook_options({})
        self.assertEqual(defaults['safety_distance_m'], 1.6)
        custom = original.rulebook_options({'original_rulebook': {
            'corridor_width_m': 0.6, 'safety_distance_m': 2.4}})
        self.assertEqual(custom['corridor_width_m'], 0.6)
        self.assertEqual(custom['safety_distance_m'], 2.4)

    def test_safety_distance_rejects_invalid_values(self):
        for value in (-1.0, 0.0, float('nan'), float('inf'), 5.1):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    original.rulebook_options({'original_rulebook': {
                        'safety_distance_m': value}})

    def test_solver_receives_scenario_safety_distance(self):
        import sys
        import types
        from types import SimpleNamespace
        cfg = SimpleNamespace(
            planning=SimpleNamespace(), rulebook=SimpleNamespace(),
            debug=SimpleNamespace())
        builder = types.ModuleType('rpp_solver.common.configuration_builder')
        builder.ConfigurationBuilder = SimpleNamespace(
            build_configuration=lambda *args, **kwargs: cfg)
        modules = {
            'rpp_solver': types.ModuleType('rpp_solver'),
            'rpp_solver.common': types.ModuleType('rpp_solver.common'),
            'rpp_solver.common.configuration_builder': builder,
        }
        opts = original.rulebook_options({'original_rulebook': {
            'safety_distance_m': 2.4, 'corridor_width_m': 0.6}})
        with patch.dict(sys.modules, modules):
            returned = original.configure_solver(Path('/not/used'), opts)
        self.assertIs(returned, cfg)
        self.assertEqual(cfg.rulebook.safety_distance, 2.4)
        self.assertEqual(cfg.rulebook.corridor_width, 0.6)
        self.assertEqual(cfg.rulebook.trajectory_comparison_method, 2)

    def test_options_reject_invalid(self):
        with self.assertRaises(ValueError):original.rulebook_options({'original_rulebook':{'steps':0}})
        with self.assertRaises(ValueError):original.rulebook_options({'original_rulebook':{'planning_horizon_steps':6}})

    def test_state_row_maps_rear_to_center(self):
        class C:
            planning=type('P',(),{'dt':.1})()
            vehicle=type('V',(),{'wb_rear_axle':1.35})()
        class S:
            position=(10.,0.)
            orientation=math.pi
            velocity=1.0
            acceleration=0.
            steering_angle=0.
        route=[(0.,12.,0.),(4.,8.,0.)]
        row=original.state_row(S(),0,'safety_first',route,C())
        self.assertAlmostEqual(row['x_m'],8.65)
        self.assertAlmostEqual(row['y_m'],0.)
        self.assertAlmostEqual(row['rear_axle_x_m'],10.)

    def test_commonroad_obstacle_uses_typed_initial_state(self):
        """Exercise the real scenario adapter against strict API-compatible stubs.

        In current CommonRoad versions, State is a generic base with no
        ``position=`` constructor, whereas InitialState supports that field.
        """
        import sys
        import types
        import numpy as np

        class GenericState:
            def __init__(self):
                pass

        class InitialState(GenericState):
            def __init__(self, *, position, orientation, velocity, acceleration,
                         yaw_rate, slip_angle, time_step):
                self.position = np.asarray(position)
                self.orientation = orientation
                self.velocity = velocity
                self.acceleration = acceleration
                self.yaw_rate = yaw_rate
                self.slip_angle = slip_angle
                self.time_step = time_step

        class CustomState:
            def __init__(self, **values):
                self.__dict__.update(values)

        class Interval:
            def __init__(self, start, end):
                self.start, self.end = start, end

        class Rectangle:
            def __init__(self, length, width, center=None, orientation=0.):
                self.length, self.width = length, width
                self.center, self.orientation = center, orientation

        class GoalRegion:
            def __init__(self, states):
                self.states = states

        class PlanningProblem:
            def __init__(self, problem_id, initial_state, goal_region):
                self.initial_state = initial_state
                self.goal_region = goal_region

        class FakeScenario:
            dt = None
            def __init__(self):
                self.obstacles = []
            def generate_object_id(self):
                return 99
            def add_objects(self, obstacle):
                self.obstacles.append(obstacle)

        scenario = FakeScenario()

        class CommonRoadFileReader:
            def __init__(self, path):
                self.path = path
            def open(self):
                return scenario, None

        class StaticObstacle:
            def __init__(self, obstacle_id, obstacle_type, shape, initial_state):
                if not isinstance(initial_state, InitialState):
                    raise TypeError('Static obstacle must receive a typed InitialState')
                self.obstacle_id = obstacle_id
                self.initial_state = initial_state

        def fake_module(name, **values):
            mod = types.ModuleType(name)
            mod.__dict__.update(values)
            return mod

        modules = {
            'commonroad': fake_module('commonroad'),
            'commonroad.common': fake_module('commonroad.common'),
            'commonroad.common.file_reader': fake_module('commonroad.common.file_reader', CommonRoadFileReader=CommonRoadFileReader),
            'commonroad.common.util': fake_module('commonroad.common.util', Interval=Interval),
            'commonroad.geometry': fake_module('commonroad.geometry'),
            'commonroad.geometry.shape': fake_module('commonroad.geometry.shape', Rectangle=Rectangle),
            'commonroad.planning': fake_module('commonroad.planning'),
            'commonroad.planning.goal': fake_module('commonroad.planning.goal', GoalRegion=GoalRegion),
            'commonroad.planning.planning_problem': fake_module('commonroad.planning.planning_problem', PlanningProblem=PlanningProblem),
            'commonroad.scenario': fake_module('commonroad.scenario'),
            'commonroad.scenario.obstacle': fake_module('commonroad.scenario.obstacle', StaticObstacle=StaticObstacle,
                ObstacleType=types.SimpleNamespace(PARKED_VEHICLE='PARKED_VEHICLE')),
            'commonroad.scenario.state': fake_module('commonroad.scenario.state', State=GenericState,
                InitialState=InitialState, CustomState=CustomState),
        }
        route = [(0., 0., 0.), (80., 80., 0.)]
        doc = {'start_state': {'x': 3., 'y': 0., 'yaw': 0., 'v': 0.},
               'obstacle_polygon_cr_xy_m': [[11., 1.], [12., 1.], [12., 2.], [11., 2.]]}
        options = original.rulebook_options({'original_rulebook': {'goal_ahead_m': 20.}})
        with patch.dict(sys.modules, modules):
            out_scenario, problem, obstacle_id, box, goal = original.build_commonroad_problem(
                Path('test.xml'), doc, route, options)
        self.assertIs(out_scenario, scenario)
        self.assertIsInstance(problem.initial_state, InitialState)
        self.assertEqual(obstacle_id, 99)
        self.assertEqual(len(scenario.obstacles), 1)
        obstacle_state = scenario.obstacles[0].initial_state
        self.assertIsInstance(obstacle_state, InitialState)
        self.assertEqual(obstacle_state.time_step, 0)
        self.assertEqual(obstacle_state.velocity, 0.)
        np.testing.assert_allclose(obstacle_state.position, [11.5, 1.5])

    def test_source_package_no_legacy_milestone_import(self):
        src=(Path(original.__file__).read_text())
        self.assertNotIn('from integration.',src)
        self.assertNotIn('import integration.',src)
        self.assertIn('from rpp_solver.rpp_solver import RPPSolver',src)

    def test_wsl_portable_result_pointer_loader(self):
        src=Path(project.__file__).read_text()
        self.assertIn('if not path.is_absolute():path=ROOT/path',src)


    def test_two_priorities_get_independent_commonroad_inputs(self):
        """A solver may delete slip_angle; the next profile must start clean."""
        import json
        from contextlib import nullcontext
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / 'scenarios'
            scenarios.mkdir()
            (scenarios / 'preview.json').write_text('{}')
            run_dir = root / 'runs' / 'preview' / 'run_001'
            inputs = []

            def build(*_args):
                scenario = SimpleNamespace(own_token=object())
                problem = SimpleNamespace(initial_state=SimpleNamespace(velocity=0., slip_angle=0.))
                inputs.append((scenario, problem))
                return scenario, problem, 33, {'center': [0., 0.]}, {'station_m': 42.}

            configs = []
            def configure(*_args):
                cfg = SimpleNamespace(vehicle=SimpleNamespace(length=4.5, width=2., wb_rear_axle=1.3), rulebook=SimpleNamespace(corridor_width=2., safety_distance=1.6))
                configs.append(cfg)
                return cfg

            def solve(_name, profile, scenario, problem, _obstacle_id, _route,
                      cfg, _priority_path, _options):
                self.assertTrue(hasattr(problem.initial_state, 'slip_angle'))
                self.assertIs(scenario, inputs[-1][0])
                self.assertIs(cfg, configs[-1])
                # Replicate the destructive conversion performed upstream.
                del problem.initial_state.slip_angle
                return ([{'t_s': 0., 'x_m': 0., 'y_m': 0.},
                         {'t_s': .1, 'x_m': 1., 'y_m': 0.}],
                        [{'profile': profile, 'step': 1}],
                        {'final_upstream_rule_costs': {'R9': 0.}})

            route = [(0., 0., 0.), (100., 100., 0.)]
            with (patch.object(project, 'ROOT', root),
                  patch.object(project, 'RUNS', root / 'runs'),
                  patch.object(project, 'SCENARIOS', scenarios),
                  patch.object(project, 'load', return_value={'start_state': {'v': 0.}}),
                  patch.object(project, 'assets', return_value=(route, (None, 300), {'route_sha256': 'a', 'map_sha256': 'b'})),
                  patch.object(project, 'next_run', return_value=run_dir),
                  patch.object(original, 'find_upstream', return_value=root),
                  patch.object(original, 'source_commit', return_value='test-hash'),
                  patch.object(original, 'upstream_environment', return_value=nullcontext()),
                  patch.object(original, 'build_commonroad_problem', side_effect=build),
                  patch.object(original, 'configure_solver', side_effect=configure),
                  patch.object(original, 'solve_profile', side_effect=solve),
                  patch.object(original, 'separation', return_value={'max_time_aligned_separation_m': 0.}),
                  patch('carla_rulebook.figure.plot', return_value=None)):
                saved, result = original.execute('preview')
            self.assertEqual(saved, run_dir)
            self.assertEqual(result['status'], 'complete')
            self.assertEqual(result['completed_profiles'], ['safety_first', 'corridor_first'])
            self.assertEqual(len(inputs), 2)
            self.assertIsNot(inputs[0][0], inputs[1][0])
            self.assertIsNot(inputs[0][1], inputs[1][1])
            self.assertIsNot(configs[0], configs[1])
            self.assertTrue((run_dir / 'safety_first.csv').is_file())
            self.assertTrue((run_dir / 'corridor_first.csv').is_file())
            self.assertTrue(json.loads((run_dir / 'result.json').read_text())['original_rulebook_planner_used'])

    def test_failed_second_priority_preserves_first_checkpoint(self):
        """An interrupted two-profile run must report its completed first profile."""
        import json
        from contextlib import nullcontext
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / 'runs' / 'preview' / 'run_001'
            scenarios = root / 'scenarios'
            scenarios.mkdir()
            (scenarios / 'preview.json').write_text('{}')

            def build(*_args):
                return (object(), SimpleNamespace(initial_state=SimpleNamespace(velocity=0., slip_angle=0.)),
                        33, {'center': [0., 0.]}, {'station_m': 42.})

            def solve(_name, profile, *_args):
                if profile == 'corridor_first':
                    raise RuntimeError('simulated second-profile failure')
                return ([{'t_s': 0., 'x_m': 0., 'y_m': 0.}],
                        [{'step': 1}], {'mean_sample_count': 5.})

            cfg = SimpleNamespace(vehicle=SimpleNamespace(length=4.5, width=2., wb_rear_axle=1.3), rulebook=SimpleNamespace(corridor_width=2., safety_distance=1.6))
            with (patch.object(project, 'ROOT', root),
                  patch.object(project, 'RUNS', root / 'runs'),
                  patch.object(project, 'SCENARIOS', scenarios),
                  patch.object(project, 'load', return_value={'start_state': {'v': 0.}}),
                  patch.object(project, 'assets', return_value=([(0., 0., 0.)], (None, 300), {})),
                  patch.object(project, 'next_run', return_value=run_dir),
                  patch.object(original, 'find_upstream', return_value=root),
                  patch.object(original, 'source_commit', return_value='test-hash'),
                  patch.object(original, 'upstream_environment', return_value=nullcontext()),
                  patch.object(original, 'build_commonroad_problem', side_effect=build),
                  patch.object(original, 'configure_solver', return_value=cfg),
                  patch.object(original, 'solve_profile', side_effect=solve)):
                with self.assertRaisesRegex(RuntimeError, 'simulated second-profile failure'):
                    original.execute('preview')
            report = json.loads((run_dir / 'result.json').read_text())
            self.assertEqual(report['status'], 'failed')
            self.assertEqual(report['completed_profiles'], ['safety_first'])
            self.assertEqual(report['profiles']['safety_first']['mean_sample_count'], 5.)
            self.assertTrue((run_dir / 'safety_first.csv').is_file())
            self.assertFalse((run_dir / 'corridor_first.csv').exists())


if __name__=='__main__':unittest.main()


class CandidateRuleAuditTests(unittest.TestCase):
    def test_cached_costs_are_distinct_from_not_evaluated(self):
        from types import SimpleNamespace
        s1 = SimpleNamespace(id=10, costs={'R9_Safety_Distance': 0., 'R5_Corridor': None}, r9=0., r5=1.5)
        s2 = SimpleNamespace(id=20, costs={'R9_Safety_Distance': None, 'R5_Corridor': 0.}, r9=2., r5=0.)
        sol = SimpleNamespace(samples=[s1, s2], dominating_samples=[s1], selected_sample=s1)
        class Rule:
            def __init__(self, field): self.field = field
            def evaluate(self, sample): return getattr(sample, self.field)
        solver = SimpleNamespace(rulebook=SimpleNamespace(used_rules={
            'R9_Safety_Distance': Rule('r9'), 'R5_Corridor': Rule('r5')}))
        snapshot = [dict(s.costs) for s in sol.samples]
        cached = original.candidate_rule_diagnostics(sol, solver, full=False)
        self.assertEqual(cached['cached_rule_evaluations']['R5_Corridor']['unevaluated'], 1)
        self.assertNotIn('r9_r5_candidates', cached)
        full = original.candidate_rule_diagnostics(sol, solver, full=True)
        self.assertEqual(full['r9_r5_candidates']['positive_r9'], 1)
        self.assertEqual(full['r9_r5_candidates']['positive_r5'], 1)
        self.assertTrue(full['r9_r5_candidates']['tradeoff_pair_exists'])
        self.assertEqual(full['non_dominated_ids'], [10])
        self.assertEqual(snapshot, [dict(s.costs) for s in sol.samples])
        self.assertEqual(sol.selected_sample.id, 10)

    def test_full_audit_does_not_use_our_proxy_costs(self):
        from types import SimpleNamespace
        sample = SimpleNamespace(id=7, costs={'R9_Safety_Distance': None, 'R5_Corridor': None}, r9=0., r5=0.)
        sol = SimpleNamespace(samples=[sample], dominating_samples=[sample])
        class Rule:
            def __init__(self, value):self.value = value
            def evaluate(self, sample):return self.value
        solver = SimpleNamespace(rulebook=SimpleNamespace(used_rules={
            'R9_Safety_Distance': Rule(.015), 'R5_Corridor': Rule(.345)}))
        result = original.candidate_rule_diagnostics(sol, solver, full=True)
        self.assertEqual(result['r9_r5_candidates']['max_r9'], .01)
        self.assertEqual(result['r9_r5_candidates']['max_r5'], .34)
        self.assertIsNone(sample.costs['R9_Safety_Distance'])


class DecisionAuditTests(unittest.TestCase):
    """The focused audit must not become a second planning algorithm."""

    def test_decision_audit_requires_valid_step_and_two_ids(self):
        opts=original.rulebook_options({'original_rulebook':{
            'steps':80,'decision_audit':{'step':34,'candidate_ids':[15,105]}}})
        self.assertEqual(opts['decision_audit'],{'step':34,'candidate_ids':[15,105]})
        self.assertIsNone(original.rulebook_options({})['decision_audit'])
        for bad in ({'step':80,'candidate_ids':[15,105]},
                    {'step':True,'candidate_ids':[15,105]},
                    {'step':34,'candidate_ids':[15,15]},
                    {'step':34,'candidate_ids':[15,-1]},
                    {'step':34,'candidate_ids':[15]},
                    {'step':34,'candidate_ids':[]},
                    {'step':'34','candidate_ids':[15,105]}):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    original.rulebook_options({'original_rulebook':{'decision_audit':bad}})

    @staticmethod
    def _fixture():
        from types import SimpleNamespace as NS
        class Rule:
            def __init__(self, rule_name):self.rule_name=rule_name
            def evaluate(self, sample):return sample.values[self.rule_name]
        class FakeRulebook:
            def __init__(self, priority):
                self.used_rules_names=list(original.RULE_NAMES)
                self.used_rules={name:Rule(name) for name in self.used_rules_names}
                self.rule_comparison_method=2
                self.priority=priority
            def _compare_samples(self, a, b):
                for name in self.priority:
                    x,y=a.costs[name],b.costs[name]
                    if x<y:return 1
                    if x>y:return -1
                return 0
        def trajectory(x):
            return NS(state_list=[NS(position=(x,0.),orientation=0.,velocity=4.,time_step=0),
                                  NS(position=(x+1.,.1),orientation=0.01,velocity=4.1,time_step=1)])
        zero={name:0. for name in original.RULE_NAMES}
        values_a={**zero, 'R9_Safety_Distance':0., 'R5_Corridor':.4}
        values_b={**zero, 'R9_Safety_Distance':.2, 'R5_Corridor':.1}
        a=NS(id=15,costs={name:None for name in original.RULE_NAMES},values=values_a,
             traj_cart=trajectory(0.),traj_cvln=trajectory(10.))
        b=NS(id=105,costs={name:None for name in original.RULE_NAMES},values=values_b,
             traj_cart=trajectory(2.),traj_cvln=trajectory(12.))
        solution=NS(samples=[a,b],selected_sample=a,dominating_samples=[a])
        start=NS(position=(0.,0.),orientation=0.,velocity=4.,time_step=34)
        safe=FakeRulebook(list(original.RULE_NAMES))
        corridor=FakeRulebook(['R5_Corridor','R9_Safety_Distance']+
                              [name for name in original.RULE_NAMES if name not in ('R5_Corridor','R9_Safety_Distance')])
        return NS(solution=solution,safe=NS(rulebook=safe),corridor=NS(rulebook=corridor),
                  start=start,a=a,b=b)

    def test_audit_uses_actual_rule_costs_and_leaves_samples_unchanged(self):
        fixture=self._fixture()
        cached=[dict(s.costs) for s in fixture.solution.samples]
        selected=fixture.solution.selected_sample
        safe=original.audit_first_decision(fixture.solution,fixture.safe,fixture.start,[15,105],34)
        corridor=original.audit_first_decision(fixture.solution,fixture.corridor,fixture.start,[15,105],34)
        self.assertEqual(safe['pair_comparison']['first_versus_second'],1)
        self.assertEqual(corridor['pair_comparison']['first_versus_second'],-1)
        self.assertEqual(safe['candidate_costs']['15']['all_upstream_rules']['R5_Corridor'],.4)
        self.assertEqual(safe['candidate_costs']['105']['all_upstream_rules']['R9_Safety_Distance'],.2)
        self.assertEqual([dict(s.costs) for s in fixture.solution.samples],cached)
        self.assertIs(fixture.solution.selected_sample,selected)
        combined=original.compare_decision_audits(safe,corridor)
        self.assertTrue(combined['fully_comparable'])
        self.assertTrue(combined['pairwise_preference_reverses'])
        self.assertTrue(combined['same_candidate_id_to_trajectory_mapping'])
        self.assertEqual(combined['different_sample_trajectory_ids'],[])

    def test_audit_rejects_unmatched_candidate_trajectories(self):
        f=self._fixture()
        left=original.audit_first_decision(f.solution,f.safe,f.start,[15,105],34)
        # Same ID, but a different trajectory in the other run.
        f.b.traj_cart.state_list[1].position=(999.,0.)
        right=original.audit_first_decision(f.solution,f.corridor,f.start,[15,105],34)
        report=original.compare_decision_audits(left,right)
        self.assertFalse(report['fully_comparable'])
        self.assertFalse(report['pairwise_preference_reverses'])
        self.assertEqual(report['different_sample_trajectory_ids'],['105'])

    def test_missing_sample_is_reported_not_silently_compared(self):
        f=self._fixture()
        snapshot=original.audit_first_decision(f.solution,f.safe,f.start,[15,777],34)
        self.assertEqual(snapshot['missing_candidate_ids'],[777])
        self.assertIsNone(snapshot['pair_comparison'])

    def test_execute_writes_focused_decision_comparison(self):
        import json
        from contextlib import nullcontext
        from types import SimpleNamespace as NS
        fixture=self._fixture()
        safe=original.audit_first_decision(fixture.solution,fixture.safe,fixture.start,[15,105],34)
        corridor=original.audit_first_decision(fixture.solution,fixture.corridor,fixture.start,[15,105],34)
        corridor['chosen_sample_id']=105
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            scenarios=root/'scenarios'
            scenarios.mkdir()
            (scenarios/'corridor_stress.json').write_text('{}')
            output=root/'runs'/'corridor_stress'/'run_003'
            def build(*_):
                return object(),NS(initial_state=NS(velocity=4.)),1,{'center':[0.,0.]},{'station_m':40.}
            def solver(_name,profile,*_):
                detail=safe if profile=='safety_first' else corridor
                rows=[{'t_s':0.,'x_m':0.,'y_m':0.},{'t_s':.1,'x_m':1.,'y_m':0.}]
                return rows,[{'step':34,'decision_audit':detail}],{'mean_sample_count':122.}
            cfg=NS(vehicle=NS(length=4.5,width=1.6,wb_rear_axle=1.4),
                   rulebook=NS(corridor_width=.6,safety_distance=1.6))
            doc={'start_state':{'v':4.},'original_rulebook':{
                'decision_audit':{'step':34,'candidate_ids':[15,105]}}}
            with (patch.object(project,'ROOT',root),
                  patch.object(project,'RUNS',root/'runs'),
                  patch.object(project,'SCENARIOS',scenarios),
                  patch.object(project,'load',return_value=doc),
                  patch.object(project,'assets',return_value=([(0.,0.,0.)],(None,300),{})),
                  patch.object(project,'next_run',return_value=output),
                  patch.object(original,'find_upstream',return_value=root),
                  patch.object(original,'source_commit',return_value='test-commit'),
                  patch.object(original,'upstream_environment',return_value=nullcontext()),
                  patch.object(original,'build_commonroad_problem',side_effect=build),
                  patch.object(original,'configure_solver',return_value=cfg),
                  patch.object(original,'solve_profile',side_effect=solver),
                  patch.object(original,'separation',return_value={'max_time_aligned_separation_m':1.2}),
                  patch('carla_rulebook.figure.plot',return_value=None)):
                out,report=original.execute('corridor_stress')
            self.assertEqual(out,output)
            self.assertTrue((output/'decision_comparison.json').is_file())
            self.assertTrue((output/'safety_first_decision_audit.json').is_file())
            self.assertTrue((output/'corridor_first_decision_audit.json').is_file())
            comp=json.loads((output/'decision_comparison.json').read_text())
            self.assertTrue(comp['fully_comparable'])
            self.assertTrue(comp['pairwise_preference_reverses'])
            self.assertTrue(report['decision_audit_fully_comparable'])
