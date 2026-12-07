"""Original (upstream, unmodified) CommonRoad Rulebook planner backend.

This project-owned adapter constructs an in-memory CommonRoad planning problem
from canonical Town01 assets and runs the upstream RPPSolver directly in WSL.
No historical experiment modules are imported, no upstream files are changed,
and no proxy rankings are used.
"""
from __future__ import annotations

from contextlib import contextmanager
from copy import deepcopy
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import random
import subprocess
import sys
import time

from . import project
from .geometry import pose_at, route_projection, vehicle_rectangle
from .planning import separation

# These are names used by the original research implementation, not proxy rules.
RULE_NAMES = (
    'R1_Collision_Avoidance', 'R8_Road_Boundaries',
    'R6_Simple_Speed_Limit', 'R9_Safety_Distance',
    'R5_Corridor', 'R4_Comfort', 'R7_Progress',
)


def priority_text(safety_first: bool) -> str:
    """Project-owned strict-priority DAG with hard/speed constraints held fixed.

    The upstream Rulebook parses this text through its own comparison engine.
    A directed line represents a priority predecessor followed by successors.
    R9 and R5 swap order; every other relation is identical.
    """
    preferred, secondary = ('R9_Safety_Distance','R5_Corridor') if safety_first else ('R5_Corridor','R9_Safety_Distance')
    return '\n'.join((
        'R1_Collision_Avoidance R8_Road_Boundaries R6_Simple_Speed_Limit',
        'R8_Road_Boundaries ' + preferred,
        'R6_Simple_Speed_Limit ' + preferred,
        preferred + ' ' + secondary,
        secondary + ' R4_Comfort',
        'R4_Comfort R7_Progress',
    ))+'\n'


def source_commit(root) -> str:
    """Read-only upstream commit provenance; no Git dependency at runtime."""
    try:
        run=subprocess.run(['git','-C',str(root),'rev-parse','HEAD'],capture_output=True,text=True,timeout=5)
        return run.stdout.strip() if run.returncode==0 else 'unavailable'
    except (FileNotFoundError,subprocess.TimeoutExpired):
        return 'unavailable'


def find_upstream() -> Path:
    """Find an installed upstream checkout, without downloading or altering it."""
    guesses=[]
    env=os.environ.get('RULEBOOK_UPSTREAM_HOME')
    if env:guesses.append(Path(env).expanduser())
    guesses.extend((Path.home()/'commonroad-rb-planner',project.ROOT/'external'/'commonroad-rb-planner'))
    for root in guesses:
        ad=root/'autonomous_driving'
        if (ad/'rpp_solver'/'rpp_solver.py').is_file() and (ad/'configurations'/'defaults'/'planning.yaml').is_file() and (root/'rulebook').is_dir():
            return root.resolve()
    raise FileNotFoundError('Original CommonRoad Rulebook checkout not found. Set RULEBOOK_UPSTREAM_HOME to its directory (e.g. ~/commonroad-rb-planner). The original planner must be installed in WSL rpp_solver.')


@contextmanager
def upstream_environment(root):
    """Protect upstream's relative YAML reads, and restore caller cwd/sys.path."""
    original_cwd=Path.cwd()
    original_path=list(sys.path)
    ad=root/'autonomous_driving'
    try:
        for path in (str(ad),str(root/'rulebook')):
            if path not in sys.path:sys.path.insert(0,path)
        os.chdir(ad)  # upstream's reactive_planner.yaml is a relative path
        yield
    finally:
        os.chdir(original_cwd)
        sys.path[:]=original_path


def rulebook_options(doc):
    """Scenario-specific options are data, not a long list of CLI switches."""
    opts=doc.get('original_rulebook',{})
    total=int(opts.get('steps',80))
    required=int(opts.get('required_samples',100))
    horizon=int(opts.get('planning_horizon_steps',30))
    dt=float(opts.get('dt_s',.1))
    # A soft-rule parameter, not a physical road-width or collision constraint.
    # Default 2.0 m matches upstream rulebook.yaml and previous canonical runs.
    corridor_width=float(opts.get('corridor_width_m',2.0))
    # Soft rule preference only; physical collision and road constraints are unchanged.
    safety_distance=float(opts.get('safety_distance_m',1.6))
    if not (1<=total<=300 and 1<=required<=10000 and 10<=horizon<=60 and .01<=dt<=.2):
        raise ValueError('Invalid original_rulebook configuration')
    if not math.isfinite(corridor_width) or not (0.4<=corridor_width<=10.0):
        raise ValueError('original_rulebook.corridor_width_m must be between 0.4 and 10 meters')
    if not math.isfinite(safety_distance) or not (0.1<=safety_distance<=5.0):
        raise ValueError('original_rulebook.safety_distance_m must be between 0.1 and 5 meters')
    # Optional, read-only decision audit. Configured in a scenario; no new CLI.
    # Example: {"step": 34, "candidate_ids": [15, 105]}
    decision_audit=opts.get('decision_audit')
    if decision_audit is not None:
        if not isinstance(decision_audit,dict):
            raise ValueError('original_rulebook.decision_audit must be an object')
        step=decision_audit.get('step')
        ids=decision_audit.get('candidate_ids')
        if type(step) is not int or not 0<=step<total:
            raise ValueError('decision_audit.step must be an integer within MPC steps')
        if not isinstance(ids,list) or len(ids)!=2 or any(type(i) is not int or i<0 for i in ids) or ids[0]==ids[1]:
            raise ValueError('decision_audit.candidate_ids must be two distinct nonnegative integers')
        decision_audit={'step':step,'candidate_ids':ids}
    return dict(steps=total,required_samples=required,planning_horizon_steps=horizon,dt_s=dt,
                corridor_width_m=corridor_width,safety_distance_m=safety_distance,decision_audit=decision_audit,
                seed=int(opts.get('seed',0)),
                goal_ahead_m=float(opts.get('goal_ahead_m',45.)),
                goal_length_m=float(opts.get('goal_length_m',6.)),
                goal_width_m=float(opts.get('goal_width_m',3.)),
                goal_time_step=int(opts.get('goal_time_step',150)))


def obstacle_rectangle(polygon):
    """Axis-aligned enclosing rectangle of the measured small CARLA prop.

    The upstream predictor requires a rectangular, vehicle-category obstacle;
    this is a declared surrogate classification, not a claim that a cone is a car.
    """
    xs=[float(v[0]) for v in polygon]
    ys=[float(v[1]) for v in polygon]
    if not xs or not ys or any(not math.isfinite(v) for v in xs+ys):
        raise ValueError('Invalid measured obstacle polygon')
    length=max(xs)-min(xs)
    width=max(ys)-min(ys)
    if length<=0 or width<=0:raise ValueError('Obstacle rectangle has zero area')
    return {'center':[.5*(max(xs)+min(xs)),.5*(max(ys)+min(ys))],
            'length_m':length,'width_m':width,'yaw_rad':0.}


def goal_spec(route,start,opts):
    """Goal corridor selected from canonical route station (not guessed coordinates)."""
    s,_,_=route_projection(route,float(start['x']),float(start['y']))
    target=min(route[-1][0]-2.,s+opts['goal_ahead_m'])
    if target<=s+5.:raise ValueError('Reference route is too short for original planner goal')
    x,y,heading=pose_at(route,target)
    return dict(station_m=target,x=x,y=y,yaw_rad=heading,
                length_m=opts['goal_length_m'],width_m=opts['goal_width_m'],
                time_step=opts['goal_time_step'])


def build_commonroad_problem(map_file, doc, route, opts):
    """Adapt measured canonical state + cone to upstream CommonRoad objects.

    Heavy dependencies are imported only in the WSL environment.
    """
    import numpy as np
    from commonroad.common.file_reader import CommonRoadFileReader
    from commonroad.common.util import Interval
    from commonroad.geometry.shape import Rectangle
    from commonroad.planning.goal import GoalRegion
    from commonroad.planning.planning_problem import PlanningProblem
    from commonroad.scenario.obstacle import StaticObstacle,ObstacleType
    from commonroad.scenario.state import InitialState,CustomState

    scenario,_=CommonRoadFileReader(str(map_file)).open()
    scenario.dt=opts['dt_s']
    start=doc['start_state']
    initial=InitialState(position=np.array([float(start['x']),float(start['y'])]),
                         orientation=float(start['yaw']),velocity=float(start['v']),
                         acceleration=0.,yaw_rate=0.,slip_angle=0.,time_step=0)
    goal=goal_spec(route,start,opts)
    region=Rectangle(length=goal['length_m'],width=goal['width_m'],
                     center=np.array([goal['x'],goal['y']]),orientation=goal['yaw_rad'])
    goal_state=CustomState(time_step=Interval(goal['time_step'],goal['time_step']+50),position=region)
    problem=PlanningProblem(1,initial,GoalRegion([goal_state]))

    # upstream getPredictionsFromScenario rejects CONSTRUCTION_ZONE, UNKNOWN.
    # Model cone as a geometry-accurate but semantically surrogate PARKED_VEHICLE.
    box=obstacle_rectangle(doc['obstacle_polygon_cr_xy_m'])
    shape=Rectangle(length=box['length_m'],width=box['width_m'])
    state=InitialState(position=np.array(box['center']),orientation=box['yaw_rad'],time_step=0,
                       velocity=0.,acceleration=0.,yaw_rate=0.,slip_angle=0.)
    obstacle_id=scenario.generate_object_id()
    cone=StaticObstacle(obstacle_id,ObstacleType.PARKED_VEHICLE,shape,state)
    scenario.add_objects(cone)
    return scenario,problem,obstacle_id,box,goal


def configure_solver(root,opts):
    """Read upstream YAML defaults, preventing CLI arguments becoming YAML overrides."""
    from rpp_solver.common.configuration_builder import ConfigurationBuilder
    # build_configuration normally merges OmegaConf.from_cli(); use the actual
    # upstream config object but remove project command words from that parse.
    before=list(sys.argv)
    try:
        sys.argv=[before[0] if before else 'carla_rulebook']
        cfg=ConfigurationBuilder.build_configuration('canonical_town01',path_root=str(root/'autonomous_driving'))
    finally:
        sys.argv=before
    cfg.planning.dt=opts['dt_s']
    cfg.planning.time_steps_computation=opts['steps']
    cfg.planning.planning_horizon=opts['planning_horizon_steps']
    cfg.planning.replanning_frequency=1
    cfg.planning.nof_required_samples=opts['required_samples']
    cfg.planning.extrapolate_obstacle_prediction=True
    cfg.rulebook.trajectory_comparison_method=2
    cfg.rulebook.rule_comparison_method=2
    # Keep the original R5 implementation unchanged. Adjust only its documented
    # corridor-width parameter for matched priority experiments.
    cfg.rulebook.corridor_width=opts['corridor_width_m']
    # Explicitly use source-defined rules, rather than proxy distances.
    cfg.rulebook.safety_distance=opts['safety_distance_m']
    cfg.debug.plot_solution=False
    cfg.debug.plot_rulebook=False
    cfg.debug.plot_scenario=False
    cfg.debug.create_video=False
    cfg.debug.safe_reference_trajectory=False
    cfg.debug.solver_verbose=False
    return cfg


def state_row(state,step,profile,route,cfg,prev=None):
    """Canonical replay coordinates: upstream Cartesian state is rear-axle based."""
    rx,ry=map(float,state.position)
    yaw=float(state.orientation)
    bx=rx+float(cfg.vehicle.wb_rear_axle)*math.cos(yaw)
    by=ry+float(cfg.vehicle.wb_rear_axle)*math.sin(yaw)
    s,d,ref_yaw=route_projection(route,bx,by)
    steering=float(getattr(state,'steering_angle',0.))
    accel=float(getattr(state,'acceleration',0.))
    rate=0. if prev is None else math.degrees(steering-float(getattr(prev,'steering_angle',0.)))/cfg.planning.dt
    return dict(profile=profile,t_s=round(step*cfg.planning.dt,9),x_m=bx,y_m=by,
                rear_axle_x_m=rx,rear_axle_y_m=ry,yaw_rad=yaw,
                speed_mps=float(state.velocity),steering_deg=math.degrees(steering),
                station_m=s,offset_m=d,
                heading_error_deg=math.degrees(math.atan2(math.sin(yaw-ref_yaw),math.cos(yaw-ref_yaw))),
                acceleration_mps2=accel,steering_rate_deg_s=rate)



def candidate_rule_diagnostics(solution, solver, full=False):
    """Read-only audit of upstream R5/R9 sample costs AFTER Rulebook selection.

    Upstream comparison method 2 may leave costs as None. We record cached
    coverage at every step; at selected steps independently ask upstream rules
    to evaluate all feasible samples. Do not update sample.costs, change solver
    selection, or run another comparison. These two costs alone cannot establish
    whether a candidate is globally non-dominated under the full Rulebook.
    """
    names = ('R9_Safety_Distance', 'R5_Corridor')
    samples = solution.samples
    winners = solution.dominating_samples
    out = {
        'candidate_count': len(samples),
        'non_dominated_ids': sorted(int(sample.id) for sample in winners),
        'cached_rule_evaluations': {},
        'full_r9_r5_evaluation': bool(full),
    }
    for name in names:
        available = [float(sample.costs[name]) for sample in samples
                     if sample.costs.get(name) is not None]
        out['cached_rule_evaluations'][name] = {
            'evaluated': len(available),
            'unevaluated': len(samples) - len(available),
            'positive': sum(value > 0 for value in available),
            'max': max(available) if available else None,
        }
    if not full:
        return out

    # Evaluate upstream's own rules on the existing trajectory objects. These
    # methods only return numbers; no candidate cost cache or Rulebook comparison
    # is altered. Use upstream's two-decimal rounding for comparable values.
    rules = solver.rulebook.used_rules
    costs = []
    for sample in samples:
        values = {name: round(float(rules[name].evaluate(sample)), 2)
                  for name in names}
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError('Upstream candidate audit returned a nonfinite R5/R9 value')
        costs.append((int(sample.id), values[names[0]], values[names[1]]))

    # A trade-off means one candidate improves R9 but worsens R5 relative to
    # another. It is NOT proof the full Rulebook makes those two incomparable.
    tradeoff = any(a[1] < b[1] and a[2] > b[2]
                   for a in costs for b in costs)
    non_dominated_ids = set(out['non_dominated_ids'])
    out['r9_r5_candidates'] = {
        'positive_r9': sum(r9 > 0 for _, r9, _ in costs),
        'positive_r5': sum(r5 > 0 for _, _, r5 in costs),
        'positive_both': sum(r9 > 0 and r5 > 0 for _, r9, r5 in costs),
        'min_r9': min((v[1] for v in costs), default=None),
        'max_r9': max((v[1] for v in costs), default=None),
        'min_r5': min((v[2] for v in costs), default=None),
        'max_r5': max((v[2] for v in costs), default=None),
        'tradeoff_pair_exists': tradeoff,
        'non_dominated_positive_r9': sum(r9 > 0 for i, r9, _ in costs if i in non_dominated_ids),
        'non_dominated_positive_r5': sum(r5 > 0 for i, _, r5 in costs if i in non_dominated_ids),
        'examples': {
            'minimum_r9': ({'id': min(costs, key=lambda v: (v[1], v[0]))[0],
                            'r9': min(costs, key=lambda v: (v[1], v[0]))[1],
                            'r5': min(costs, key=lambda v: (v[1], v[0]))[2]} if costs else None),
            'minimum_r5': ({'id': min(costs, key=lambda v: (v[2], v[0]))[0],
                            'r9': min(costs, key=lambda v: (v[2], v[0]))[1],
                            'r5': min(costs, key=lambda v: (v[2], v[0]))[2]} if costs else None),
        },
    }
    return out



def _vehicle_state_signature(state):
    """Small deterministic representation of one upstream sampled vehicle state."""
    result={'position':[float(v) for v in state.position]}
    for name in ('time_step','orientation','velocity','acceleration','steering_angle',
                 'yaw_rate','slip_angle'):
        value=getattr(state,name,None)
        if value is not None:
            result[name]=float(value)
    return result


def _sha256_object(value):
    """Hash numeric state records without saving hundreds of full trajectories."""
    raw=json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)
    return hashlib.sha256(raw.encode('utf-8')).hexdigest()


def _sample_signature(sample):
    # Include both Cartesian and curvilinear trajectories: the latter drives R5.
    return _sha256_object({
        'cart':[_vehicle_state_signature(v) for v in sample.traj_cart.state_list],
        'cvln':[_vehicle_state_signature(v) for v in sample.traj_cvln.state_list],
    })


def audit_first_decision(solution,solver,state,requested_ids,step):
    """After selection: audit two candidates with the ORIGINAL upstream rules.

    All rule evaluations are performed on original trajectory objects, but the
    resulting numbers are stored ONLY in separate audit records. The original
    sample.costs caches and chosen sample are not changed. For comparisons we
    pass temporary fully evaluated cost objects to upstream _compare_samples.
    """
    samples={int(sample.id):sample for sample in solution.samples}
    chosen_id=int(solution.selected_sample.id)
    hashes={str(k):_sample_signature(v) for k,v in sorted(samples.items())}
    out={
        'step':int(step),
        'starting_state_sha256':_sha256_object(_vehicle_state_signature(state)),
        'candidate_count':len(samples),
        'sample_trajectory_sha256':hashes,
        'requested_candidate_ids':list(requested_ids),
        'chosen_sample_id':chosen_id,
        'non_dominated_ids':sorted(int(v.id) for v in solution.dominating_samples),
        'missing_candidate_ids':[int(i) for i in requested_ids if i not in samples],
        'upstream_comparison_method':int(solver.rulebook.rule_comparison_method),
        'candidate_costs':{},
        'pair_comparison':None,
    }
    rules=solver.rulebook.used_rules
    for sample_id in requested_ids:
        sample=samples.get(sample_id)
        if sample is None:
            continue
        # The real upstream comparison rounds each rule value to 2 decimals.
        values={}
        for name in solver.rulebook.used_rules_names:
            value=round(float(rules[name].evaluate(sample)),2)
            if not math.isfinite(value):
                raise ValueError('Decision audit returned nonfinite cost for '+name)
            values[name]=value
        out['candidate_costs'][str(sample_id)]={
            'all_upstream_rules':values,
            'cached_before_audit':{str(k):(None if v is None else float(v))
                                   for k,v in sample.costs.items()},
            'trajectory_sha256':hashes[str(sample_id)],
        }
    if not out['missing_candidate_ids']:
        left,right=requested_ids
        # Fresh wrappers ensure upstream _compare_samples cannot write to the
        # planning samples' cost dictionaries, even when it skips some rules.
        a=SimpleNamespace(id=left,costs=dict(out['candidate_costs'][str(left)]['all_upstream_rules']))
        b=SimpleNamespace(id=right,costs=dict(out['candidate_costs'][str(right)]['all_upstream_rules']))
        comparison=solver.rulebook._compare_samples(a,b)
        out['pair_comparison']={
            'first_candidate_id':left,'second_candidate_id':right,
            'first_versus_second':comparison,
            'meaning':({1:'first_better',-1:'second_better',0:'equal',None:'incomparable'}[comparison]),
            'source':'upstream Rulebook._compare_samples with full upstream-rule costs',
        }
    return out


def compare_decision_audits(a,b):
    """Compare matched priority runs without assuming sample IDs are portable."""
    if a is None or b is None:
        return {'available':False,'reason':'Both profiles need an enabled decision audit'}
    same_step=a['step']==b['step']
    same_state=a['starting_state_sha256']==b['starting_state_sha256']
    same_candidates=a['sample_trajectory_sha256']==b['sample_trajectory_sha256']
    ids_equal=a['requested_candidate_ids']==b['requested_candidate_ids']
    hashes_a=a['sample_trajectory_sha256'];hashes_b=b['sample_trajectory_sha256']
    mismatches=[k for k in sorted(set(hashes_a)|set(hashes_b),key=int)
                if hashes_a.get(k)!=hashes_b.get(k)]
    pairs=(a.get('pair_comparison'),b.get('pair_comparison'))
    comparable=same_step and same_state and same_candidates and ids_equal and all(p is not None for p in pairs)
    if comparable:
        # Full rule values should agree for identical candidate paths and data.
        for candidate_id in a['requested_candidate_ids']:
            ca=a['candidate_costs'][str(candidate_id)]['all_upstream_rules']
            cb=b['candidate_costs'][str(candidate_id)]['all_upstream_rules']
            if ca!=cb:
                comparable=False
                break
    x,y=(p['first_versus_second'] if p else None for p in pairs)
    flips=comparable and x in (-1,1) and y==-x
    return {
        'available':True,'step':a['step'],
        'same_initial_state':same_state,'same_step':same_step,
        'same_candidate_id_to_trajectory_mapping':same_candidates,
        'different_sample_trajectory_ids':mismatches[:20],
        'same_requested_candidate_ids':ids_equal,
        'fully_comparable':comparable,
        'safety_first_selected':a['chosen_sample_id'],
        'corridor_first_selected':b['chosen_sample_id'],
        'safety_first_pair_result':x,'corridor_first_pair_result':y,
        'pairwise_preference_reverses':bool(flips),
        'interpretation':(
            'Same inputs; the upstream pairwise preference reverses between the two rulebooks.' if flips
            else 'Same inputs and comparable costs, but the requested pair does not reverse its preference.' if comparable
            else 'Inputs/candidate costs do not fully match or the requested candidates are absent; do not claim a causal pairwise priority reversal.'),
    }


def solve_profile(name,profile,scenario,problem,obstacle_id,route,cfg,priority_file,opts):
    """Run actual upstream Rulebook comparisons through repeated MPC steps."""
    import numpy as np
    from rpp_solver.common.data import InputDataHandler
    from rpp_solver.rpp_solver import RPPSolver
    random.seed(opts['seed'])
    np.random.seed(opts['seed'])
    solver=RPPSolver(str(priority_file),scenario,cfg)
    data_handler=InputDataHandler(scenario,problem,cfg)
    solver.initialize_reactive_planner(data_handler)
    state=deepcopy(solver.reactive_planner.x_0)
    rows=[state_row(state,0,profile,route,cfg)]
    telemetry=[]
    last_costs=None
    used_obstacle_once=False
    initial_state=state
    for step in range(opts['steps']):
        data=data_handler.get(step,state)
        if obstacle_id in data.obstacles.get('used',[]):used_obstacle_once=True
        elif step==0:
            raise RuntimeError('Original Rulebook predictor did not consider the measured obstacle; refusing a misleading run')
        start=time.perf_counter()
        solution=solver.plan(state,data)
        elapsed=time.perf_counter()-start
        # Upstream's MPC reference advances along the selected sample by one tick.
        selected=solution.selected_sample
        states=selected.traj_cart.state_list
        if len(states)<2:raise RuntimeError('Upstream selected trajectory has fewer than two states')
        next_state=deepcopy(states[1])
        if not all(math.isfinite(float(v)) for v in (*next_state.position,next_state.velocity,next_state.orientation)):
            raise RuntimeError('Upstream produced a non-finite vehicle state')
        rows.append(state_row(next_state,step+1,profile,route,cfg,state))
        last_costs={str(k):(None if v is None else float(v)) for k,v in selected.costs.items()}
        # The audit follows selection and never changes the chosen trajectory.
        # Audit every fifth step plus the final step to keep runtime bounded.
        audit_started = time.perf_counter()
        candidate_audit = candidate_rule_diagnostics(
            solution, solver, full=(step % 5 == 0 or step == opts['steps'] - 1))
        decision_config=opts.get('decision_audit')
        decision_record=(audit_first_decision(solution,solver,state,
                        decision_config['candidate_ids'],step)
                        if decision_config is not None and step==decision_config['step'] else None)
        audit_elapsed = time.perf_counter() - audit_started
        telemetry.append(dict(step=step,solve_time_s=elapsed,
                              post_selection_audit_time_s=audit_elapsed,
                              sample_count=len(solution.samples),
                              non_dominated_count=len(solution.dominating_samples),
                              rule_evaluation_time_s=float(solution.rule_evaluation_time),
                              chosen_sample_id=int(selected.id),costs=last_costs,
                              candidate_audit=candidate_audit,
                              **({'decision_audit':decision_record} if decision_record is not None else {}),
                              obstacle_considered=obstacle_id in data.obstacles.get('used',[])))
        state=next_state
        if (step+1)%10==0 or step==0:
            print(f'  {name}/{profile}: {step+1}/{opts["steps"]} upstream MPC steps, '
                  f'{telemetry[-1]["sample_count"]} candidates',flush=True)
    if not used_obstacle_once:raise RuntimeError('Obstacle was never considered by original Rulebook solver')
    full_audits = [(t['step'], t['candidate_audit']['r9_r5_candidates'])
                   for t in telemetry if t['candidate_audit']['full_r9_r5_evaluation']]
    return rows,telemetry,dict(final_upstream_rule_costs=last_costs,
                               candidate_audit_summary={
                                   'full_audit_steps': [step for step, _ in full_audits],
                                   'steps_with_positive_r9_candidates': [step for step, a in full_audits if a['positive_r9'] > 0],
                                   'steps_with_positive_r5_candidates': [step for step, a in full_audits if a['positive_r5'] > 0],
                                   'steps_with_r9_r5_tradeoff_pairs': [step for step, a in full_audits if a['tradeoff_pair_exists']],
                                   'note': 'Rule evaluations after upstream selection; pair tradeoffs ignore higher-priority constraints'},
                               mean_sample_count=sum(d['sample_count'] for d in telemetry)/len(telemetry),
                               mean_non_dominated_count=sum(d['non_dominated_count'] for d in telemetry)/len(telemetry),
                               total_planning_time_s=sum(d['solve_time_s'] for d in telemetry),
                               obstacle_considered=True,solver='upstream RPPSolver')


def execute(name='encounter',output=None):
    """Canonical real-Rulebook entry point. No proxy fallback on errors."""
    doc=project.load(name)
    route,(road,n_lanelets),hashes=project.assets()
    opts=rulebook_options(doc)
    root=find_upstream()
    dest=Path(output).resolve() if output else project.next_run(name)
    if not dest.is_relative_to(project.ROOT):
        raise ValueError('Canonical original Rulebook results must be saved under the project root for WSL/Windows portability')
    if dest.exists():raise FileExistsError(f'Result already exists: {dest}')
    dest.mkdir(parents=True)
    status={'status':'started','scenario':name,'planner':'original upstream CommonRoad RPPSolver',
            'original_rulebook_planner_used':False,'actual_carla_driving':False,
            'source_hashes':hashes,'scenario_sha256':project.sha256(project.SCENARIOS/(name+'.json')),
            'upstream_repository':str(root),'upstream_git_commit':source_commit(root),
            'scenario_options':opts}
    # Save truthful partial status in case a 1st solver run fails.
    def write_report():
        (dest/'result.json').write_text(json.dumps(status,indent=2)+'\n',encoding='utf-8')
    write_report()
    try:
        with upstream_environment(root):
            sample_sets={};profiles={};priority_hashes={};decision_records={}
            for profile in ('safety_first','corridor_first'):
                # The upstream ReactivePlannerState constructor removes
                # slip_angle from planning_problem.initial_state IN PLACE.
                # Recreate every mutable input for each priority run, rather
                # than reusing objects already touched by the previous solver.
                # This also prevents scenario/config changes leaking between
                # scientifically matched priority experiments.
                scenario,problem,obstacle_id,obstacle_box,goal=build_commonroad_problem(
                    project.DATA/'road.xml',doc,route,opts)
                cfg=configure_solver(root,opts)
                if not sample_sets:
                    status.update(obstacle_adapter={
                        'source':'measured static CARLA construction cone polygon',
                        'surrogate_commonroad_type':'PARKED_VEHICLE',
                        'why':'Original upstream obstacle prediction accepts vehicle-like types only',
                        'approximation':'axis-aligned bounding rectangle without hard-margin inflation',
                        'rectangle':obstacle_box},
                        generated_goal=goal,
                        initial_speed_mps=float(problem.initial_state.velocity),
                        upstream_rule_parameters={
                            'corridor_width_m':float(cfg.rulebook.corridor_width),
                            'corridor_positive_boundary_m':float(cfg.rulebook.corridor_width)/2,
                            'safety_distance_m':float(cfg.rulebook.safety_distance),
                            'r5_one_sided_positive_offset':True},
                        upstream_vehicle_model={'type':'CommonRoad BMW 320i (ID=2) defaults',
                                                'length_m':float(cfg.vehicle.length),'width_m':float(cfg.vehicle.width),
                                                'rear_axle_to_center_m':float(cfg.vehicle.wb_rear_axle)})
                    write_report()
                priority_path=(dest/(profile+'_priorities.txt')).resolve()
                priority_path.write_text(priority_text(profile=='safety_first'),encoding='utf-8')
                priority_hashes[profile]=project.sha256(priority_path)
                rows,telemetry,profile_report=solve_profile(name,profile,scenario,problem,obstacle_id,route,
                                                              cfg,priority_path,opts)
                project.save_csv(dest/(profile+'.csv'),rows)
                (dest/(profile+'_rule_evaluations.json')).write_text(json.dumps(telemetry,indent=2)+'\n',encoding='utf-8')
                sample_sets[profile]=rows
                profiles[profile]=profile_report
                decision=next((e['decision_audit'] for e in telemetry if 'decision_audit' in e),None)
                if decision is not None:
                    filename=profile+'_decision_audit.json'
                    (dest/filename).write_text(json.dumps(decision,indent=2)+'\n',encoding='utf-8')
                    decision_records[profile]=decision
                # Retain a truthful checkpoint if a later priority run fails.
                status.update(completed_profiles=list(sample_sets),profiles=profiles,
                              priority_sha256=priority_hashes)
                write_report()
            if opts.get('decision_audit') is not None:
                comparison=compare_decision_audits(
                    decision_records.get('safety_first'),decision_records.get('corridor_first'))
                (dest/'decision_comparison.json').write_text(
                    json.dumps(comparison,indent=2)+'\n',encoding='utf-8')
                status['decision_audit_file']='decision_comparison.json'
                status['decision_audit_fully_comparable']=comparison.get('fully_comparable',False)
                status['decision_audit_pairwise_preference_reverses']=comparison.get('pairwise_preference_reverses',False)
            status.update(status='complete',original_rulebook_planner_used=True,
                          original_rulebook_evaluations=True,
                          selected_trajectories_from='Upstream RPPSolver.selected_sample.traj_cart',
                          profile_names=['safety_first','corridor_first'],
                          original_upstream_source_changed=False,
                          profiles=profiles,priority_sha256=priority_hashes,divergence=separation(sample_sets['safety_first'],sample_sets['corridor_first']),
                          lanelet_count=n_lanelets,
                          limitations=['Sampling based; no global optimality guarantee',
                                       'Simulated MPC output, not CARLA physics driving',
                                       'CARLA cone mapped to surrogate parked-vehicle category',
                                       'CommonRoad BMW default reactive dynamics, not calibrated Tesla Model 3',
                                       'Original upstream R1/R5/R9 costs, not previous project proxy costs'])
            try:
                from .figure import plot
                from .project import _obstacle
                plot(dest/'routes.png',route,road,_obstacle(doc),sample_sets,name,source='original')
                status['route_plot_generated']=True
            except Exception as ex:
                status['route_plot_generated']=False
                status['route_plot_error']=str(ex)
            write_report()
        latest=project.RUNS/name/'latest.json'
        latest.parent.mkdir(parents=True,exist_ok=True)
        latest.write_text(json.dumps({'result_directory':str(dest.relative_to(project.ROOT))},indent=2)+'\n',encoding='utf-8')
        return dest,status
    except BaseException as exc:
        status.update(status='failed',error_type=type(exc).__name__,error=str(exc),
                      original_rulebook_planner_used=False)
        write_report()
        raise



def audit_existing(name='encounter'):
    """Summarize an ALREADY-SAVED Rulebook run, without calling the solver.

    This reports what was actually evaluated among feasible candidate samples.
    Missing and unevaluated information remains missing, not silently zero.
    """
    run_dir, report, _ = project.last_plan(name)
    if report.get('status') != 'complete' or not report.get('original_rulebook_planner_used'):
        raise ValueError('The latest result is not a completed original-Rulebook run')

    profiles = ('safety_first', 'corridor_first')
    per_profile = {}
    telemetry_by_profile = {}
    for profile in profiles:
        path = run_dir / (profile + '_rule_evaluations.json')
        if not path.is_file():
            raise FileNotFoundError('No candidate audit results: ' + str(path))
        telemetry = json.loads(path.read_text(encoding='utf-8'))
        telemetry_by_profile[profile] = telemetry
        full = [(row['step'], row['candidate_audit']['r9_r5_candidates'])
                for row in telemetry
                if row.get('candidate_audit', {}).get('full_r9_r5_evaluation') and
                'r9_r5_candidates' in row['candidate_audit']]
        if not full:
            raise ValueError('This run predates the candidate audit. No rerun is performed.')
        per_profile[profile] = {
            'total_planning_steps': len(telemetry),
            'fully_audited_steps': len(full),
            'steps_with_positive_r9_candidates': [int(i) for i,a in full if a['positive_r9'] > 0],
            'steps_with_positive_r5_candidates': [int(i) for i,a in full if a['positive_r5'] > 0],
            'steps_with_r9_r5_tradeoff_pairs': [int(i) for i,a in full if a['tradeoff_pair_exists']],
            'max_candidate_r9_cost': max((a['max_r9'] for _,a in full if a['max_r9'] is not None), default=None),
            'max_candidate_r5_cost': max((a['max_r5'] for _,a in full if a['max_r5'] is not None), default=None),
            'last_selected_rule_costs': telemetry[-1].get('costs') if telemetry else None,
        }

    a, b = (telemetry_by_profile[p] for p in profiles)
    if len(a) != len(b):
        raise ValueError('Priority-run step counts differ')
    max_separation = report.get('divergence', {}).get('max_time_aligned_separation_m')
    # Sample IDs only correspond across configurations when the state histories
    # match; otherwise the ID numbers refer to different sampled trajectories.
    sets_comparable = max_separation is not None and abs(float(max_separation)) < 1e-8
    nondominated_different = None
    if sets_comparable:
        nondominated_different = [int(x['step']) for x, y in zip(a,b)
            if set(x.get('candidate_audit', {}).get('non_dominated_ids', [])) !=
               set(y.get('candidate_audit', {}).get('non_dominated_ids', []))]
    outcome = {
        'run': str(run_dir),
        'maximum_selected_trajectory_separation_m': max_separation,
        'profiles': per_profile,
        'nondominated_sets_comparable': sets_comparable,
        'steps_with_different_nondominated_ids': nondominated_different,
        'interpretation': ('Candidate audit shows possible R9/R5 trade-offs; inspect higher-priority rules before claiming priority causality.'
                            if any(per_profile[p]['steps_with_r9_r5_tradeoff_pairs'] for p in profiles)
                            else 'No R9/R5 cost trade-off detected in the fully audited candidate samples; this does not establish one is impossible in other scenarios.'),
        'cautions': ['Full candidate costs are audited only every fifth step and the final step.',
                     'Costs come from the original upstream R9/R5 implementations.',
                     'A two-rule trade-off does not imply different Rulebook selections.',
                     'No planning or file changes were performed by this command.'],
    }
    print(json.dumps(outcome, indent=2))
    return outcome
