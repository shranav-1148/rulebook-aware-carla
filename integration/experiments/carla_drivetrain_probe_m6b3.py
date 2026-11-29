"""Milestone 6B-3: inspect CARLA Model 3 physics without vehicle driving.

Explicitly spawn a temporary ego in an isolated asynchronous Town01 world; read
physics configuration; destroy only the actor created here. Never apply control,
change world settings, enable autopilot, or call world.tick()/wait_for_tick().
"""
# Import: load annotations for the services and helpers used below.
from __future__ import annotations

# Import: load argparse for the services and helpers used below.
import argparse
# Import: load json for the services and helpers used below.
import json
# Import: load math for the services and helpers used below.
import math
# Import: load Path for the services and helpers used below.
from pathlib import Path

# Import: load preflight, read_stable_observation, actor_origin_for_center, DEFAULT_OBSERVATION for the services and helpers used below.
from integration.carla_calibrate_m6b3 import preflight, read_stable_observation, actor_origin_for_center, DEFAULT_OBSERVATION

# State update: assign the computed value to DEFAULT_OUT for use by later logic.
# Module constant/state binding: define DEFAULT_OUT here so the module and its callers share this configuration or initial value.
DEFAULT_OUT = Path(__file__).resolve().parent / 'output/carla_calibration_6b3/drivetrain_probe_001'


# Function number_or_none: execute this subroutine with value; its body validates inputs, performs the milestone operation, and reports or returns the result.
def number_or_none(value):
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to v for use by later logic.
        v=float(value)
        # Return path: finish this subroutine and return v if math.isfinite(v) else None to the caller.
        return v if math.isfinite(v) else None
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (ValueError, TypeError):
        # Return path: finish this subroutine and return None to the caller.
        return None


# Function vec2: execute this subroutine with v; its body validates inputs, performs the milestone operation, and reports or returns the result.
def vec2(v):
    # Return path: finish this subroutine and return [number_or_none(v.x), number_or_none(v.y)] to the caller.
    return [number_or_none(v.x), number_or_none(v.y)]


# Function vec3: execute this subroutine with v; its body validates inputs, performs the milestone operation, and reports or returns the result.
def vec3(v):
    # Return path: finish this subroutine and return [number_or_none(v.x), number_or_none(v.y), number_or_none(v.z)] to the caller.
    return [number_or_none(v.x), number_or_none(v.y), number_or_none(v.z)]


# Function physics_report: execute this subroutine with p; its body validates inputs, performs the milestone operation, and reports or returns the result.
def physics_report(p):
    """Read-only serialization of vehicle physics. Missing optional fields are null."""
    # State update: assign the computed value to get for use by later logic.
    get=lambda name: number_or_none(getattr(p,name,None))
    # State update: assign the computed value to gears for use by later logic.
    gears=[]
    # Loop: iterate over getattr(p,'forward_gears',[]), assigning each item to g and processing the body once per item.
    for g in getattr(p,'forward_gears',[]):
        # Subroutine or side-effect step: evaluate gears.append({'ratio':number_or_none(getattr(g,'ratio',None)), 'down_ratio':number_or_n... to advance processing or update external state.
        gears.append({'ratio':number_or_none(getattr(g,'ratio',None)),
                      'down_ratio':number_or_none(getattr(g,'down_ratio',None)),
                      'up_ratio':number_or_none(getattr(g,'up_ratio',None))})
    # State update: assign the computed value to wheels for use by later logic.
    wheels=[]
    # Loop: iterate over getattr(p,'wheels',[]), assigning each item to w and processing the body once per item.
    for w in getattr(p,'wheels',[]):
        # State update: assign the computed value to pos for use by later logic.
        pos=getattr(w,'position',None)
        # Subroutine or side-effect step: evaluate wheels.append({'radius':number_or_none(getattr(w,'radius',None)), 'max_steer_angle_deg'... to advance processing or update external state.
        wheels.append({'radius':number_or_none(getattr(w,'radius',None)),
                       'max_steer_angle_deg':number_or_none(getattr(w,'max_steer_angle',None)),
                       'tire_friction':number_or_none(getattr(w,'tire_friction',None)),
                       'position':vec3(pos) if pos is not None else None})
    # Return path: finish this subroutine and return {'mass_kg':get('mass'),'max_rpm':get('max_rpm'), 'use_gear_autobox':bool(p.use_gear_aut... to the caller.
    return {'mass_kg':get('mass'),'max_rpm':get('max_rpm'),
            'use_gear_autobox':bool(p.use_gear_autobox) if hasattr(p,'use_gear_autobox') else None,
            'gear_switch_time_s':get('gear_switch_time'),
            'clutch_strength':get('clutch_strength'),
            'final_ratio':get('final_ratio'),
            'reverse_gear_ratio':get('reverse_gear_ratio'),
            'drag_coefficient':get('drag_coefficient'),
            'torque_curve_rpm_torque': [vec2(q) for q in getattr(p,'torque_curve',[])],
            'forward_gears':gears,'wheels':wheels}


# Function control_report: execute this subroutine with c; its body validates inputs, performs the milestone operation, and reports or returns the result.
def control_report(c):
    # Return path: finish this subroutine and return {'throttle':number_or_none(c.throttle), 'brake':number_or_none(c.brake), 'hand_brake':b... to the caller.
    return {'throttle':number_or_none(c.throttle), 'brake':number_or_none(c.brake),
            'hand_brake':bool(c.hand_brake), 'reverse':bool(c.reverse),
            'manual_gear_shift':bool(c.manual_gear_shift), 'gear_field':int(c.gear)}


# Function write_report: execute this subroutine with out, report; its body validates inputs, performs the milestone operation, and reports or returns the result.
def write_report(out, report):
    # State update: assign the computed value to path for use by later logic.
    path=Path(out)/'drivetrain_report.json'
    # Subroutine or side-effect step: evaluate path.parent.mkdir(parents=True,exist_ok=True) to advance processing or update external state.
    path.parent.mkdir(parents=True,exist_ok=True)
    # Branch: if path.exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if path.exists():
        # Failure path: raise FileExistsError(f'Refusing to overwrite {path}') to signal that the operation could not complete or an invalid state was detected.
        raise FileExistsError(f'Refusing to overwrite {path}')
    # Subroutine or side-effect step: evaluate path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8') to advance processing or update external state.
    path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    # Return path: finish this subroutine and return path to the caller.
    return path


# Function run: execute this subroutine with args; its body validates inputs, performs the milestone operation, and reports or returns the result.
def run(args):
    # Branch: if (Path(args.out)/'drivetrain_report.json').exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if (Path(args.out)/'drivetrain_report.json').exists():
        # Failure path: raise FileExistsError('Refusing to overwrite prior probe output before spawning an actor') to signal that the operation could not complete or an invalid state was detected.
        raise FileExistsError('Refusing to overwrite prior probe output before spawning an actor')
    # State update: assign the computed value to obs for use by later logic.
    obs=read_stable_observation(args.observation)
    # Use the same stringent occupancy / map / waypoint conditions as the drive test.
    # State update: assign the computed value to carla, client, world, bp, waypoint, preflight_report for use by later logic.
    carla, client, world, bp, waypoint, preflight_report = preflight(args,obs,drive=True)
    # Branch: if world.get_settings().synchronous_mode is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if world.get_settings().synchronous_mode:
        # Failure path: raise RuntimeError('World became synchronous; no temporary actor created') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('World became synchronous; no temporary actor created')
    # State update: assign the computed value to report for use by later logic.
    report={'milestone':'6B-3','mode':'temporary_spawn_drivetrain_inspection',
            'status':'not_started','no_vehicle_control_applied':True,
            'no_client_ticks_issued':True,'no_world_settings_changed':True,
            'source_frame':obs['source_frame'], 'preflight':preflight_report,
            'cleanup':{'actor_destroy_returned_success':None},
            'note':'Physics config and last control fields are not measured drivetrain gear engagement.'}
    # State update: assign the computed value to vehicle for use by later logic.
    vehicle=None
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to x, y for use by later logic.
                                        # State update: assign the computed value to yaw for use by later logic.
        x,y=obs['body_center_cr_xy_m']; yaw=-obs['yaw_cr_rad']
        # Provisional Z avoids an intrusive ground-level spawn; no settling requested.
        # State update: assign the computed value to initial for use by later logic.
        initial=carla.Transform(carla.Location(x,-y,waypoint.location.z+0.5),
                                carla.Rotation(yaw=math.degrees(yaw)))
        # State update: assign the computed value to vehicle for use by later logic.
        vehicle=world.try_spawn_actor(bp,initial)
        # Branch: if vehicle is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if vehicle is None:
            # Failure path: raise RuntimeError('Cannot spawn temporary Tesla for physics inspection') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Cannot spawn temporary Tesla for physics inspection')
        # State update: assign the computed value to the selected value for use by later logic.
        report['actor_id']=int(vehicle.id)
        # State update: assign the computed value to the selected value for use by later logic.
        report['actor_type']=str(vehicle.type_id)
        # State update: assign the computed value to the selected value for use by later logic.
        report['physics']=physics_report(vehicle.get_physics_control())
        # State update: assign the computed value to the selected value for use by later logic.
        report['initial_last_control']=control_report(vehicle.get_control())
        # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
        try:
            # State update: assign the computed value to the selected value for use by later logic.
            report['failure_state']=str(vehicle.get_failure_state())
        # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
        except (AttributeError,RuntimeError):
            # State update: assign the computed value to the selected value for use by later logic.
            report['failure_state']='unavailable'
        # State update: assign the computed value to the selected value for use by later logic.
        report['status']='physics_read'
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except Exception as exc:
        # State update: assign the computed value to the selected value for use by later logic.
        report['status']='probe_failed'
        # State update: assign the computed value to the selected value for use by later logic.
        report['error']=type(exc).__name__+': '+str(exc)
    # Cleanup path: always execute this block after the guarded operation to close resources or restore state.
    finally:
        # Branch: if vehicle is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if vehicle is not None:
            # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
            try:
                # State update: assign the computed value to the selected value for use by later logic.
                report['cleanup']['actor_destroy_returned_success']=bool(vehicle.destroy())
            # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
            except Exception as exc:
                # State update: assign the computed value to the selected value for use by later logic.
                report['cleanup']['actor_destroy_returned_success']=False
                # State update: assign the computed value to the selected value for use by later logic.
                report['cleanup']['error']=type(exc).__name__+': '+str(exc)
        # Fallback branch: execute this block when none of the preceding branch conditions selected a path.
        else:
            # State update: assign the computed value to the selected value for use by later logic.
            report['cleanup']['actor_destroy_returned_success']=True
        # Branch: if report['cleanup']['actor_destroy_returned_success'] is not True is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if report['cleanup']['actor_destroy_returned_success'] is not True:
            # State update: assign the computed value to the selected value for use by later logic.
            report['status']='cleanup_unconfirmed'
        # State update: assign the computed value to path for use by later logic.
        path=write_report(args.out,report)
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-3 DRIVETRAIN PROBE:',report['status']) to advance processing or update external state.
        print('MILESTONE 6B-3 DRIVETRAIN PROBE:',report['status'])
        # Subroutine or side-effect step: evaluate print('Autobox:',(report.get('physics') or {}).get('use_gear_autobox')) to advance processing or update external state.
        print('Autobox:',(report.get('physics') or {}).get('use_gear_autobox'))
        # Subroutine or side-effect step: evaluate print('Gear switch time:',(report.get('physics') or {}).get('gear_switch_time_s')) to advance processing or update external state.
        print('Gear switch time:',(report.get('physics') or {}).get('gear_switch_time_s'))
        # Subroutine or side-effect step: evaluate print('Number of forward gears:',len((report.get('physics') or {}).get('forward_gears',... to advance processing or update external state.
        print('Number of forward gears:',len((report.get('physics') or {}).get('forward_gears',[])))
        # Subroutine or side-effect step: evaluate print('Torque curve points:',len((report.get('physics') or {}).get('torque_curve_rpm_to... to advance processing or update external state.
        print('Torque curve points:',len((report.get('physics') or {}).get('torque_curve_rpm_torque',[])))
        # Subroutine or side-effect step: evaluate print('Cleanup returned:',report['cleanup']['actor_destroy_returned_success']) to advance processing or update external state.
        print('Cleanup returned:',report['cleanup']['actor_destroy_returned_success'])
        # Subroutine or side-effect step: evaluate print('Report:',path) to advance processing or update external state.
        print('Report:',path)
    # Return path: finish this subroutine and return 0 if report['status']=='physics_read' else 2 to the caller.
    return 0 if report['status']=='physics_read' else 2


# Function main: execute this subroutine with argv; its body validates inputs, performs the milestone operation, and reports or returns the result.
def main(argv=None):
    # State update: assign the computed value to p for use by later logic.
    p=argparse.ArgumentParser(description=__doc__)
    # Subroutine or side-effect step: evaluate p.add_argument('--observation',type=Path,default=DEFAULT_OBSERVATION) to advance processing or update external state.
    p.add_argument('--observation',type=Path,default=DEFAULT_OBSERVATION)
    # Subroutine or side-effect step: evaluate p.add_argument('--out',type=Path,default=DEFAULT_OUT) to advance processing or update external state.
    p.add_argument('--out',type=Path,default=DEFAULT_OUT)
    # Subroutine or side-effect step: evaluate p.add_argument('--confirm-temporary-spawn',action='store_true', help='Required because ... to advance processing or update external state.
    p.add_argument('--confirm-temporary-spawn',action='store_true',
                   help='Required because this inspection creates and destroys one actor')
    # Subroutine or side-effect step: evaluate p.add_argument('--host',default='127.0.0.1') to advance processing or update external state.
    p.add_argument('--host',default='127.0.0.1')
    # Subroutine or side-effect step: evaluate p.add_argument('--port',type=int,default=2000) to advance processing or update external state.
    p.add_argument('--port',type=int,default=2000)
    # Subroutine or side-effect step: evaluate p.add_argument('--timeout',type=float,default=10.) to advance processing or update external state.
    p.add_argument('--timeout',type=float,default=10.)
    # State update: assign the computed value to args for use by later logic.
    args=p.parse_args(argv)
    # Branch: if not args.confirm_temporary_spawn is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not args.confirm_temporary_spawn:
        # Subroutine or side-effect step: evaluate p.error('Explicit --confirm-temporary-spawn required; this briefly creates an actor') to advance processing or update external state.
        p.error('Explicit --confirm-temporary-spawn required; this briefly creates an actor')
    # Branch: if not math.isfinite(args.timeout) or args.timeout<=0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not math.isfinite(args.timeout) or args.timeout<=0:
        # Subroutine or side-effect step: evaluate p.error('Invalid --timeout') to advance processing or update external state.
        p.error('Invalid --timeout')
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # Return path: finish this subroutine and return run(args) to the caller.
        return run(args)
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except Exception as exc:
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-3 FAILED SAFE:',type(exc).__name__+': '+str(exc)) to advance processing or update external state.
        print('MILESTONE 6B-3 FAILED SAFE:',type(exc).__name__+': '+str(exc))
        # Return path: finish this subroutine and return 2 to the caller.
        return 2


# Branch: if __name__=='__main__' is true, execute this block; otherwise continue with the matching fallback/alternate path.
if __name__=='__main__':
    # Failure path: raise SystemExit(main()) to signal that the operation could not complete or an invalid state was detected.
    raise SystemExit(main())
