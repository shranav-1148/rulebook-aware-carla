"""Capture Town01 observations and run shadow or closed-loop planning."""
from __future__ import annotations
from dataclasses import dataclass,asdict
from pathlib import Path
import json
import math
from .project import load,SCENARIOS,assets
from .geometry import route_projection, world_xy
from .planning import body_center,model_from_dict,State

@dataclass(frozen=True)
class StableLimits:
    """Frozen dataclass containing thresholds that determine whether
    two actors are sufficiently stable. 
    Defines:
    warmup_s: Minimum warm-up period before sampling
    dwell_s: How long the actors must remain stable
    min_samples: Minimum number of stable snapshots

    Speed limits for the ego vehicle, cone and verticle movement
    Maximum allowed position, cone-position and rotation shift
    """
    warmup_s:float=.6
    dwell_s:float=.45
    min_samples:int=8
    max_vehicle_speed_mps:float=.05
    max_vertical_speed_mps:float=.05
    max_obstacle_speed_mps:float=.02
    max_position_drift_m:float=.05
    max_obstacle_drift_m:float=.02
    max_rotation_drift_deg:float=1.

class StableGate:
    """State-ful stability detector"""


    def __init__(self,limits=StableLimits()):
        self.limits=limits;self.first=None;self.last_frame=None;self.last_t=None
        self.anchor=None;self.begin=None;self.count=0


    def update(self,frame,t,vehicle,obstacle):
        """Receives a frame number, timetamp, vehicle snapshot, and obstacle snapshot
        Rejects snapshots with a repeated frame or timestamp

        """
        # Rejects snapshots with repeated frame or timestamp
        if self.last_frame is not None and (frame<=self.last_frame or t<=self.last_t):
            raise RuntimeError('CARLA snapshot frame/time not increasing')
        self.last_frame=frame;self.last_t=t


        if self.first is None:self.first=t
        c=self.limits
        a=vehicle['velocity'];b=obstacle['velocity']

        # Obtain speed and still condition
        speed=math.hypot(a[0],a[1]);obj_speed=math.sqrt(sum(v*v for v in b))
        still=(t-self.first>=c.warmup_s and speed<=c.max_vehicle_speed_mps and
               abs(a[2])<=c.max_vertical_speed_mps and obj_speed<=c.max_obstacle_speed_mps)

        # If anchor information is available
        if self.anchor is not None:
            # for every entry update distance, rotation and still condition
            for obj,ref,max_dr in [(vehicle,self.anchor[0],c.max_position_drift_m),
                                   (obstacle,self.anchor[1],c.max_obstacle_drift_m)]:
                dist=math.sqrt(sum((x-y)**2 for x,y in zip(obj['xyz'],ref['xyz'])))
                rot=abs((obj['yaw']-ref['yaw']+180)%360-180)
                still=still and dist<=max_dr and rot<=c.max_rotation_drift_deg
        # If not still then set begin, anchor and snapshot count to 1
        if not still:self.begin=None;self.anchor=None;self.count=0
        else:
            # Else if begin is none set begin to current timestamp and set anchor
            if self.begin is None:self.begin=t;self.anchor=(vehicle,obstacle)
            self.count+=1
        # Return once enough stable samples have accumulated for the configured dwell time
        return self.count>=c.min_samples and self.begin is not None and t-self.begin>=c.dwell_s

"""Snapshot measurement"""
def measure_snapshot(snap,actor_id):
    # Extracts a useful snapshot from a CARLA actor
    # actor position as xyz, actor yaw angle, velocity as (x,y,z)
    # Returns none if the actor is absent from the snapshot

    a=snap.find(actor_id)
    if a is None:return None
    t=a.get_transform();v=a.get_velocity()
    return {'xyz':(float(t.location.x),float(t.location.y),float(t.location.z)),
            'yaw':float(t.rotation.yaw),
            'velocity':(float(v.x),float(v.y),float(v.z))}


"""CARLA Cetnering and CommonRoad Centering Functions"""
def _body_center(actor_data,bbox):
    # Transforms a CARLA bounding-box location into the actor's rotated world position
    # Resulting in bounding-box center in CARLA/CommonRoad-compatible horizontal coordinates
    a=math.radians(actor_data['yaw']);x,y,_=actor_data['xyz']
    return (x+bbox.location.x*math.cos(a)-bbox.location.y*math.sin(a),
            y+bbox.location.x*math.sin(a)+bbox.location.y*math.cos(a))


def _bbox_polygon_cr(actor_data,bbox):
    # Converts a CARLA actor bounding box into a four-point polygon

    # Reads box extents, computes rotated box center, creates four corners around center
    # Rotates corners by actor yaw, Flips CARLA Y coordinate into CommonRoad Y
    a=math.radians(actor_data['yaw']);ex,ey=bbox.extent.x,bbox.extent.y
    cx,cy=_body_center(actor_data,bbox)
    pts=[]
    for sx,sy in ((1,1),(1,-1),(-1,-1),(-1,1)):
        lx,ly=sx*ex,sy*ey
        x=cx+lx*math.cos(a)-ly*math.sin(a)
        y=cy+lx*math.sin(a)+ly*math.cos(a)
        pts.append([float(x),float(-y)])
    return pts


def _origin_from_center(cx,cy,yaw,bbox):
    # Caculates an actor transform origin from a desired bounding-box center
    # Reverses the boy-center transform so the requested final bounding-box center
    # is placed correctly when the actor transform is assigned.

    # Used to compensate for CARLA offsets in the vehicle's bounding box.
    a=math.radians(yaw)
    return cx-bbox.location.x*math.cos(a)+bbox.location.y*math.sin(a),\
           cy-bbox.location.x*math.sin(a)-bbox.location.y*math.cos(a)



"""CAPTURE"""

def plan_frame(world, scenario, solver, profile='safety_first'):
    from .planning_planner_run import solve_scenario

    frame = scenario['observed_frame']
    rows, count, progress = solve_scenario(scenario, solver, profile)
    if world.get_snapshot().frame != frame:
        raise RuntimeError('World advanced during planning; discard this decision')
    center = scenario['measured_body_center_cr_xy_m']
    error = math.dist((rows[0]['x_m'], rows[0]['y_m']), center)
    if not math.isfinite(error) or error > 0.10:
        raise RuntimeError(f'Frame {frame}: trajectory start differs from measured center by {error:.3f} m')
    scenario.update(name=f'shadow_frame_{frame}', feasible_maneuvers=count,
                    progress_m=progress, trajectory_start_error_m=error)
    for row in rows:
        row['source_frame'] = frame
    print(f'Frame {frame} | ego {scenario["ego_actor_id"]}, cone {scenario["obstacle_actor_id"]} | '
          f'measured speed {scenario["start_state"]["v"]:.3f} m/s | '
          f'{count} feasible maneuvers | {progress:.2f} m progress | start error {error:.4f} m')
    return scenario, rows


def save_decisions(decisions, tracking=None):
    from tempfile import TemporaryDirectory
    from . import project

    paired = len(decisions) == 2
    group = 'planning_replan' if paired else 'planning_shadow'
    folder = project.next_run('planning_closed_loop' if tracking else group)
    folder.parent.mkdir(parents=True, exist_ok=True)
    paths = []
    with TemporaryDirectory(dir=folder.parent) as staging:
        result = Path(staging) / 'result'
        result.mkdir()
        for label, (scenario, rows) in zip(('A', 'B'), decisions):
            dest = result / label if paired else result
            dest.mkdir(exist_ok=True)
            record = dest / 'scenario.json'
            record.write_text(json.dumps(scenario, indent=2), encoding='utf-8')
            csv_path = dest / f'safety_first_frame_{scenario["observed_frame"]}.csv'
            project.save_csv(csv_path, rows)
            paths.extend((record.relative_to(result), csv_path.relative_to(result)))
        if tracking:
            commands, summary = tracking
            project.save_csv(result / 'controls.csv', commands)
            (result / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        result.rename(folder)
    for path in paths:
        print(folder / path)
    return folder


def draw_decisions(carla, world, ego, cone, decisions):
    import time

    ego.set_simulate_physics(False)
    cone.set_simulate_physics(False)
    z = ego.get_location().z + 1.3
    spectator = world.get_spectator()
    previous = spectator.get_transform()
    try:
        for i, (_, rows) in enumerate(decisions):
            color = carla.Color(30, 210, 255) if i == 0 else carla.Color(255, 145, 25)
            points = [carla.Location(x=row['x_m'], y=-row['y_m'], z=z+i*0.04) for row in rows]
            for a, b in zip(points, points[1:]):
                world.debug.draw_line(a, b, thickness=0.14 if i == 0 else 0.06,
                                      color=color, life_time=7.0)
            world.debug.draw_point(points[0], size=0.30, color=color, life_time=7.0)
        mid = points[len(points)//2]
        spectator.set_transform(carla.Transform(
            carla.Location(mid.x, mid.y, z+27), carla.Rotation(pitch=-90)))
        for _ in range(120):
            world.tick(12.)
            time.sleep(0.05)
    finally:
        spectator.set_transform(previous)


def read_frame(carla, world, ego, cone, cfg, template, target, frame):
    from shapely.geometry import MultiPoint
    from .planning import footprint

    snap = world.get_snapshot()
    if snap.frame != frame:
        raise RuntimeError('Another client advanced the capture frame')
    vehicle = measure_snapshot(snap, ego.id)
    obstacle = measure_snapshot(snap, cone.id)
    if vehicle is None or obstacle is None:
        raise RuntimeError('Actor missing from capture frame')
    yaw = -math.radians(vehicle['yaw'])
    vx, vy, _ = vehicle['velocity']
    speed = vx * math.cos(yaw) - vy * math.sin(yaw)
    min_speed = (0. if 'goal_station_m' in template else
                 template['min_progress_m'] / (cfg.dt_s * cfg.horizon_steps))
    if not (min_speed <= speed <= cfg.speed_max_mps):
        raise RuntimeError(f'Measured speed {speed:.3f} m/s outside encounter range')
    angles = [ego.get_wheel_steer_angle(wheel) for wheel in
              (carla.VehicleWheelLocation.FL_Wheel, carla.VehicleWheelLocation.FR_Wheel)]
    cx, cy = _body_center(vehicle, ego.bounding_box)
    state = State(cx - cfg.wheelbase_m / 2 * math.cos(yaw),
                  -cy - cfg.wheelbase_m / 2 * math.sin(yaw), yaw, speed,
                  -math.radians(sum(angles) / 2))
    model = dict(template['model'], length_m=2*ego.bounding_box.extent.x,
                 width_m=2*ego.bounding_box.extent.y, speed_initial_mps=speed)
    modeled = footprint(state, model_from_dict(model))

    def measured_polygon(actor):
        transform = snap.find(actor.id).get_transform()
        points = actor.bounding_box.get_world_vertices(transform)
        return MultiPoint([(p.x, -p.y) for p in points]).convex_hull

    actual = measured_polygon(ego)
    obstacle_shape = measured_polygon(cone)
    error = modeled.boundary.hausdorff_distance(actual.boundary)
    if not math.isfinite(error) or error > 0.10:
        raise RuntimeError(f'Planner and measured footprint differ by {error:.3f} m')
    if world.get_snapshot().frame != frame:
        raise RuntimeError('Capture frame changed while reading wheel angles')
    return dict(description='Moving Town01 encounter captured from CARLA',
                ego_actor_id=ego.id, obstacle_actor_id=cone.id,
                measured_body_center_cr_xy_m=list(actual.centroid.coords[0]),
                captured_from_carla=True, observed_frame=frame,
                elapsed_seconds=snap.timestamp.elapsed_seconds,
                initialized_speed_mps=target, front_wheel_angles_carla_deg=angles,
                model=model, start_state=asdict(state),
                min_progress_m=template['min_progress_m'], hard_margin_m=template['hard_margin_m'],
                obstacle_center_cr_xy_m=list(obstacle_shape.centroid.coords[0]),
                obstacle_polygon_cr_xy_m=list(obstacle_shape.exterior.coords),
                measured_ego_polygon_cr_xy_m=list(actual.exterior.coords),
                planner_ego_polygon_cr_xy_m=list(modeled.exterior.coords),
                footprint_boundary_error_m=error)


def drive_and_replan(carla, world, ego, cone, cfg, template, target, solver, first):
    from . import carla_view as view
    from .track import DT, follow_segment

    route, _, _ = assets()
    frame_a = first[0]['observed_frame']
    z = ego.get_location().z
    spectator = world.get_spectator()
    previous = spectator.get_transform()

    def draw(decision, color):
        poses = [view.Pose(r['x_m'], r['y_m'], r['yaw_rad']) for r in decision[1]]
        view._draw(world, carla, poses, color, 10.)
        return poses[len(poses)//2]

    try:
        mid = draw(first, (30,210,255))
        spectator.set_transform(view._camera(carla, mid, z, True))
        a = follow_segment(carla, world, ego, route, first, frame_a, 10)
        frame_b = a[-1]['frame']
        measured = read_frame(carla, world, ego, cone, cfg, template, target, frame_b)
        elapsed = measured['elapsed_seconds'] - first[0]['elapsed_seconds']
        if frame_b != frame_a+10 or not math.isclose(elapsed, 10*DT, abs_tol=0.001):
            raise RuntimeError('Unexpected handoff frame or simulation time')
        second = plan_frame(world, measured, solver)
        draw(second, (150,255,90))
        b = follow_segment(carla, world, ego, route, second, frame_b,
                           round(second[1][-1]['t_s']/DT))
    finally:
        spectator.set_transform(previous)

    # Each row is a pre-command measurement. B replaces A's terminal-only row.
    controls = a[:-1] + b[:-1]
    for row in controls:
        row['run_time_s'] = (row['frame'] - frame_a)*DT
    summary = dict(ego_actor_id=ego.id, cone_actor_id=cone.id,
                   frame_A=frame_a, frame_B=frame_b, elapsed_A_s=elapsed,
                   measured_displacement_A_m=math.dist(first[0]['measured_body_center_cr_xy_m'],
                                                       measured['measured_body_center_cr_xy_m']),
                   commands_A=len(a)-1, commands_B=len(b)-1,
                   first_B_command_frame=b[0]['frame'], first_B_reference_time_s=b[0]['t_s'],
                   switch_start_error_m=b[0]['position_error_m'],
                   duration_s=(b[-1]['frame']-frame_a)*DT,
                   B_planned_progress_m=measured['progress_m'],
                   B_actual_progress_m=b[-1]['station_m']-b[0]['station_m'],
                   B_max_abs_lateral_error_m=max(abs(r['lateral_error_m']) for r in b),
                   B_final_position_error_m=b[-1]['position_error_m'],
                   B_min_sampled_clearance_m=min(r['clearance_m'] for r in b),
                   B_sampled_intersection=any(r['intersects'] for r in b),
                   terminal_measurement=b[-1])
    folder = save_decisions([first, second], (controls, summary))
    print(json.dumps(summary, indent=2))
    return folder


# Cumulative body-center route station in the canonical Town01 encounter.
GOAL_STATION_M = 45.0
GOAL_TIMEOUT_S = 30.0


def drive_repeated(carla, world, ego, cone, cfg, template, target, solver, start, profile, to_goal=False):
    """Execute 17 half-second prefixes, with a fresh observation at each boundary."""
    import csv
    from . import carla_view as view, project
    from .track import DT, follow_segment

    ticks = 10
    route, _, _ = assets()
    group = 'planning_to_goal' if to_goal else 'planning_repeat'
    name = template.get('encounter_name', 'encounter')
    folder = project.next_run(group if name == 'encounter' else group+'_'+name)
    folder.mkdir(parents=True)
    print('Repeated planning run |', profile, '|', folder)
    spectator = world.get_spectator()
    old_view = spectator.get_transform()
    summary = dict(status='running', profile=profile, ego_actor_id=ego.id, cone_actor_id=cone.id,
                   start_frame=start, decisions=0, completed_segments=0, commands=0,
                   max_abs_lateral_error_m=0., min_sampled_clearance_m=None,
                   sampled_intersection=False)
    finish = template.get('goal_station_m', GOAL_STATION_M) if to_goal else None
    requested = template['obstacle_center_cr_xy_m']
    summary.update(encounter_name=name, requested_cone_cr_xy_m=requested,
                   requested_cone_station_offset_m=route_projection(route, *requested)[:2])
    max_commands = round(GOAL_TIMEOUT_S/DT) if to_goal else 17*ticks
    if to_goal:
        summary.update(goal_station_m=finish, final_station_m=None, timeout_s=GOAL_TIMEOUT_S)
        print(f'Finish station {finish:.2f} m | simulation timeout {GOAL_TIMEOUT_S:.1f} s')
    phase = 'observation'
    first_station = None
    offset_sum = 0.
    try:
        with (folder/'controls.csv').open('x', newline='', encoding='utf-8') as stream:
            writer = None
            while summary['commands'] < max_commands:
                number = summary['completed_segments'] + 1
                frame = start + summary['commands']
                phase = 'observation'
                dest = folder/f'decision_{number:02d}'
                dest.mkdir()
                snap = world.get_snapshot()
                raw = dict(frame=snap.frame, expected_frame=frame,
                           ego=measure_snapshot(snap, ego.id), cone=measure_snapshot(snap, cone.id))
                (dest/'measurement.json').write_text(json.dumps(raw, indent=2), encoding='utf-8')
                frame_template = dict(template, goal_station_m=finish) if to_goal else template
                observation = read_frame(carla, world, ego, cone, cfg, frame_template, target, frame)
                if to_goal:
                    observation['goal_station_m'] = finish
                    summary['final_station_m'] = route_projection(route, *observation['measured_body_center_cr_xy_m'])[0]
                measured = observation['obstacle_center_cr_xy_m']
                placement = route_projection(route, *measured)[:2]
                observation.update(encounter_name=name, requested_cone_cr_xy_m=requested,
                                   measured_cone_station_offset_m=placement)
                if number == 1:
                    summary.update(measured_cone_cr_xy_m=measured, measured_cone_station_offset_m=placement)
                    print(f'{name} | measured cone station {placement[0]:.3f} m, offset {placement[1]:+.3f} m')
                observation['profile'] = profile
                record = dest/'scenario.json'
                record.write_text(json.dumps(observation, indent=2), encoding='utf-8')
                phase = 'planning'
                decision = plan_frame(world, observation, solver, profile)
                rows = decision[1]
                record.write_text(json.dumps(observation, indent=2), encoding='utf-8')
                project.save_csv(dest/f'{profile}_frame_{frame}.csv', rows)
                summary['decisions'] += 1
                phase = 'tracking'
                poses = [view.Pose(r['x_m'], r['y_m'], r['yaw_rad']) for r in rows]
                view._draw(world, carla, poses, (30,210,255), ticks*DT)
                spectator.set_transform(view._camera(carla, poses[len(poses)//2], ego.get_location().z, True))
                steps = min(ticks, max_commands-summary['commands'], round(rows[-1]['t_s']/DT))
                if steps < 1:
                    raise RuntimeError('Reference has no executable control tick')
                segment = follow_segment(carla, world, ego, route, decision, frame, steps)
                reached = to_goal and segment[-1]['station_m'] >= finish
                if ((len(segment) != steps+1 and not reached) or segment[0]['t_s'] != 0 or
                        any(r['frame'] != frame+k or r['source_frame'] != frame
                            for k,r in enumerate(segment))):
                    raise RuntimeError('Controller log does not match this decision and its ten ticks')
                for r in segment[:-1]:
                    command = dict(profile=profile, decision_number=number, run_time_s=(r['frame']-start)*DT, **r)
                    if writer is None:
                        writer = csv.DictWriter(stream, fieldnames=list(command))
                        writer.writeheader()
                    writer.writerow(command)
                stream.flush()
                if first_station is None:
                    first_station = segment[0]['station_m']
                clearance = min(r['clearance_m'] for r in segment)
                previous = summary['min_sampled_clearance_m']
                if previous is None or clearance < previous:
                    closest = min(segment, key=lambda row: row['clearance_m'])
                    summary['signed_centerline_offset_at_min_clearance_m'] = route_projection(
                        route, closest['x_m'], closest['y_m'])[1]
                summary.update(completed_segments=number, commands=segment[-1]['frame']-start,
                               terminal_frame=segment[-1]['frame'], duration_s=(segment[-1]['frame']-start)*DT,
                               actual_route_progress_m=segment[-1]['station_m']-first_station,
                               max_abs_lateral_error_m=max(summary['max_abs_lateral_error_m'],
                                   max(abs(r['lateral_error_m']) for r in segment)),
                               min_sampled_clearance_m=clearance if previous is None else min(previous, clearance),
                               sampled_intersection=summary['sampled_intersection'] or
                                   any(r['intersects'] for r in segment))
                if to_goal:
                    # Count each measured tick once, including the initial and terminal poses.
                    samples = segment if number == 1 else segment[1:]
                    offsets = [abs(route_projection(route, r['x_m'], r['y_m'])[1]) for r in samples]
                    offset_sum += sum(offsets)
                    summary.update(final_station_m=segment[-1]['station_m'],
                                   mean_abs_centerline_offset_m=offset_sum/(summary['commands']+1),
                                   max_abs_centerline_offset_m=max(summary.get('max_abs_centerline_offset_m', 0.),
                                                                   max(offsets, default=0.)))
                if reached or summary['commands'] == max_commands:
                    (folder/'terminal.json').write_text(json.dumps(segment[-1], indent=2), encoding='utf-8')
                if reached:
                    break
        summary['status'] = ('goal_reached' if reached else 'timeout') if to_goal else 'completed'
    except Exception as exc:
        summary.update(status=('planning_failed' if to_goal and phase == 'planning' else 'failed'), failed_decision=summary['completed_segments']+1,
                       phase=phase, error=str(exc))
        print('Repeated planning stopped |', phase, '|', folder)
        raise
    finally:
        try:
            (folder/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        finally:
            spectator.set_transform(old_view)
    print(json.dumps(summary, indent=2))
    return folder


def moving_measurement(carla, world, ego, cone, cfg, template, shadow_solver=None, replan=False, closed_loop=False, repeat=False, profile='safety_first', to_goal=False):
    """Initialize the simulated car at encounter speed and sample one synchronous frame."""
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    try:
        world.apply_settings(settings)
        direction = ego.get_transform().get_forward_vector()
        target = float(template['start_state']['v'])
        ego.set_target_velocity(carla.Vector3D(direction.x * target, direction.y * target,
                                              direction.z * target))
        frame = world.tick(12.)
        if repeat:
            return drive_repeated(carla, world, ego, cone, cfg, template, target, shadow_solver, frame, profile, to_goal)
        observation = read_frame(carla, world, ego, cone, cfg, template, target, frame)
        if shadow_solver is None:
            return observation
        decisions = [plan_frame(world, observation, shadow_solver)]
        if closed_loop:
            return drive_and_replan(carla, world, ego, cone, cfg, template, target, shadow_solver, decisions[0])
        if replan:
            for offset in range(1, 11):
                if world.tick(12.) != frame + offset:
                    raise RuntimeError('Unexpected frame during the ten coasting ticks')
            second = read_frame(carla, world, ego, cone, cfg, template, target, frame + 10)
            elapsed = second['elapsed_seconds'] - observation['elapsed_seconds']
            displacement = math.dist(observation['measured_body_center_cr_xy_m'],
                                     second['measured_body_center_cr_xy_m'])
            if displacement <= 0.01 or not math.isclose(elapsed, 0.5, abs_tol=0.001):
                raise RuntimeError(f'Unexpected coasting interval: {elapsed:.4f} s, {displacement:.4f} m')
            decisions.append(plan_frame(world, second, shadow_solver))
            print(f'A to B: {elapsed:.3f} s | measured displacement {displacement:.3f} m')
        folder = save_decisions(decisions)
        draw_decisions(carla, world, ego, cone, decisions)
        return folder
    finally:
        world.apply_settings(original)


def encounter_template(name, route):
    if name == 'encounter':
        doc = load(name)
    else:
        config = json.loads((Path(__file__).parent / 'encounters' / (name+'.json')).read_text(encoding='utf-8'))
        doc = load(config['base_scenario'])
        station, offset = config['cone_station_m'], config['cone_offset_m']
        finish = config['goal_station_m']
        if not (0 <= station < finish <= route[-1][0] and math.isfinite(offset)):
            raise ValueError('Invalid cone placement or finish station')
        center = world_xy(route, station, offset)
        old = doc['obstacle_center_cr_xy_m']
        doc['obstacle_polygon_cr_xy_m'] = [[center[0]+x-old[0], center[1]+y-old[1]]
                                            for x,y in doc['obstacle_polygon_cr_xy_m']]
        doc.update(obstacle_center_cr_xy_m=list(center), goal_station_m=finish)
        doc['model'].update(obstacle_station_m=station, obstacle_offset_m=offset)
    doc['encounter_name'] = name
    return doc


def capture(moving=False, shadow_solver=None, replan=False, closed_loop=False, repeat=False, profile='safety_first', to_goal=False, scenario_name='encounter'):
    if scenario_name in ('curved_encounter', 'curved_obstacle'):
        if not (moving and closed_loop and repeat and to_goal and shadow_solver):
            raise ValueError('Curved driving requires moving, closed-loop, repeat, to-goal and solver')
        from .curve_drive import run
        return run(Path(shadow_solver), profile, scenario_name)

    # Imports the CARLA Pyhton API and initializes a CARLA Client
    from . import carla_view
    try:import carla
    except ImportError as exc:raise RuntimeError('CARLA 0.9.16 Python API is required') from exc

    # Loads encounter scenario template and planning model
    route,_,_=assets()
    template=encounter_template(scenario_name, route)
    cfg=model_from_dict(template['model'])
    default=template['start_state'];q=State(**default)
    cx,cy=body_center(q,cfg)
    ox,oy=template['obstacle_center_cr_xy_m']

    # Verifies that the client and server are both CARLA 0.9.16
    c=carla.Client('127.0.0.1',2000);c.set_timeout(12.)
    if c.get_client_version().strip()!='0.9.16' or c.get_server_version().strip()!='0.9.16':
        raise RuntimeError('CARLA 0.9.16 client/server required')

    # Get active world and runs it preflight check
    world=c.get_world();carla_view._preflight(world)
    if not moving:
        confirm=input('Capture will temporarily spawn a vehicle and cone (NO driving). Type YES to continue: ')
        # Reuires user to type YES
        if confirm!='YES':raise RuntimeError('Capture cancelled')

    bps=world.get_blueprint_library();ego=cone=None
    accepted=None;ok=False

    try:
        # Spawn temporary Tesla Model 3 and construction cone
        ego_bp=bps.find('vehicle.tesla.model3');cone_bp=bps.find('static.prop.constructioncone')
        yaw=-math.degrees(q.yaw)
        p=carla.Location(x=cx,y=-cy,z=1.)
        wp=world.get_map().get_waypoint(p)
        if wp is None:raise RuntimeError('Cannot locate initial driving waypoint')
        z=float(wp.transform.location.z)

        # Position the vehicle and cone at the templae scenario coordinates
        ego=world.try_spawn_actor(ego_bp,carla.Transform(carla.Location(cx,-cy,z+.5),carla.Rotation(yaw=yaw)))

        if ego is None:raise RuntimeError('Vehicle spawn failed')

        x,y=_origin_from_center(cx,-cy,yaw,ego.bounding_box)
        ego.set_transform(carla.Transform(carla.Location(x,y,z+.5),carla.Rotation(yaw=yaw)))
        obs_wp=world.get_map().get_waypoint(carla.Location(ox,-oy,0),project_to_road=True,lane_type=carla.LaneType.Driving)

        if obs_wp is None:raise RuntimeError('No driving waypoint near obstacle')
        cz=float(obs_wp.transform.location.z)
        cone=world.try_spawn_actor(cone_bp,carla.Transform(carla.Location(ox,-oy,cz+3),carla.Rotation(yaw=0)))
        if cone is None:raise RuntimeError('Cone spawn failed')
        bbox=cone.bounding_box
        if min(bbox.extent.x,bbox.extent.y,bbox.extent.z)<=0 or max(bbox.extent.x,bbox.extent.y,bbox.extent.z)>1:
            raise RuntimeError('Unrecognized cone bounding box geometry')
        cone.set_transform(carla.Transform(carla.Location(
            ox-bbox.location.x,-oy-bbox.location.y,
            cz+.02-(bbox.location.z-bbox.extent.z)),carla.Rotation(yaw=0)))

        # Waits for world ticks and measures snapshots
        # Uses StableGate to wait until both actors have settled
        gate=StableGate();first=None
        for _ in range(2500):
            snap=world.wait_for_tick(12.)
            if snap is None:raise RuntimeError('CARLA world tick timeout')
            a=measure_snapshot(snap,ego.id);b=measure_snapshot(snap,cone.id)
            if a is None or b is None:continue
            if first is None:first=float(snap.timestamp.elapsed_seconds)
            if gate.update(int(snap.frame),float(snap.timestamp.elapsed_seconds),a,b):
                accepted={'frame':int(snap.frame),'vehicle':a,'obstacle':b};break
            if float(snap.timestamp.elapsed_seconds)-first>8.:break

        # Verify actor center match the requested positions, vehicle yas has not drifted
        # and the vehicle handbrake is not unexpectedly enabled
        if accepted is None:raise RuntimeError('Actors did not satisfy passive stability gate')
        vehicle=accepted['vehicle'];obstacle=accepted['obstacle']
        center=_body_center(vehicle,ego.bounding_box)
        obs_center=_body_center(obstacle,cone.bounding_box)
        if math.hypot(center[0]-cx,center[1]+cy)>.05 or math.hypot(obs_center[0]-ox,obs_center[1]+oy)>.02:
            raise RuntimeError('Settled actor center does not match requested scenario')
        actual_yaw=-math.radians(vehicle['yaw'])
        expected_yaw=q.yaw
        if abs((actual_yaw-expected_yaw+math.pi)%(2*math.pi)-math.pi)>math.radians(.5):
            raise RuntimeError('Vehicle yaw drifted during settling')
        if ego.get_control().hand_brake:raise RuntimeError('Unexpected handbrake during passive capture')
        poly=_bbox_polygon_cr(obstacle,cone.bounding_box)
        measured_s,_,_=route_projection(route,center[0],-center[1])
        # Measures vehicle dimensions, vehicle rear or planning origin, cone center,
        # cone polygon, observed CARLA frame

        # Builds a scenario dictionary with captured from CARLA with True
        data={'name':'captured','description':'Passively settled scenario observed from CARLA Town01',
              'model':dict(template['model'],length_m=2.*ego.bounding_box.extent.x,
                           width_m=2.*ego.bounding_box.extent.y),
              'start_state':{'x':center[0]-.5*cfg.wheelbase_m*math.cos(actual_yaw),
                             'y':-center[1]-.5*cfg.wheelbase_m*math.sin(actual_yaw),
                             'yaw':actual_yaw,'v':0.0,'steer':0.0},
              'min_progress_m':template['min_progress_m'],
              'obstacle_center_cr_xy_m':[obs_center[0],-obs_center[1]],
              'obstacle_polygon_cr_xy_m':poly,'hard_margin_m':template['hard_margin_m'],
              'observed_frame':accepted['frame'],'captured_from_carla':True,
              'geometry_limitations':['Bounding box is not verified collision mesh',
                                      'A stopped initial state does not identify full drivetrain dynamics']}
        if moving:
            data = moving_measurement(carla, world, ego, cone, cfg, template, shadow_solver, replan, closed_loop, repeat, profile, to_goal)
        ok=True
    finally:
        # Destroy both temporary actors, even if capture failes
        clean=True
        for actor in (cone,ego):
            if actor is not None:
                try:clean=bool(actor.destroy()) and clean
                except Exception:clean=False
        if not clean:raise RuntimeError('Capture cleanup failed; no scenario written')
    if not ok:raise RuntimeError('No accepted observation')
    if shadow_solver is not None:
        if to_goal:
            print('Goal run results |', data)
        else:
            print('Closed-loop tracking completed |' if closed_loop else 'Shadow overlay completed |', data)
        return data
    for i in range(1,10000):
        name=f'live_encounter_{i:03d}' if moving else f'captured_{i:03d}'
        target=SCENARIOS/(name+'.json')
        if not target.exists():break
    else:raise RuntimeError('All captured scenario names are used')
    data['name']=name
    # Write a uniquely named file
    # Print and return the captured scenario name
    target.write_text(json.dumps(data,indent=2)+'\n',encoding='utf-8')
    if moving:
        print(f"Frame {data['observed_frame']} | measured speed {data['start_state']['v']:.3f} m/s | footprint difference {data['footprint_boundary_error_m']:.3f} m")
    print('Created scenario:',name,'|',target)
    return name


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Capture one Town01 encounter')
    parser.add_argument('--moving', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--closed-loop', action='store_true', help='Drive ten ticks under A, then track B')
    mode.add_argument('--shadow', action='store_true')
    parser.add_argument('--solver', type=Path, default=Path('planner.exe'))
    parser.add_argument('--replan', action='store_true', help='Plan twice, ten coasting ticks apart')
    parser.add_argument('--repeat', action='store_true', help='Replan every ten ticks for 8.5 s')
    parser.add_argument('--profile', choices=('safety_first', 'corridor_first'), default='safety_first')
    parser.add_argument('--to-goal', action='store_true', help='Drive to the scenario finish station')
    parser.add_argument('--scenario', choices=('encounter', 'opposite_side', 'curved_encounter', 'curved_obstacle'), default='encounter')
    args = parser.parse_args()
    if args.scenario != 'encounter' and not args.to_goal:
        parser.error(f'--scenario {args.scenario} requires --to-goal')
    if args.to_goal and not args.repeat:
        parser.error('--to-goal requires --moving --closed-loop --repeat')
    if args.profile == 'corridor_first' and not args.repeat:
        parser.error('corridor_first requires --repeat')
    if args.repeat and not args.closed_loop:
        parser.error('--repeat requires --moving --closed-loop')
    if args.replan and not args.shadow:
        parser.error('--replan requires --moving --shadow')
    if (args.shadow or args.closed_loop) and (not args.moving or not args.solver.is_file()):
        parser.error('Planning requires --moving and an existing --solver executable')
    capture(moving=args.moving, shadow_solver=args.solver if args.shadow or args.closed_loop else None,
            replan=args.replan, closed_loop=args.closed_loop, repeat=args.repeat, profile=args.profile, to_goal=args.to_goal, scenario_name=args.scenario)
