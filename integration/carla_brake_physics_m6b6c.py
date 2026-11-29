"""Inspect CARLA 0.9.16 Tesla Model 3 brake/engine physics without driving.

Default: offline stable-observation validation. --review-pulses: compare archived
summary files, no CARLA. --inspect-server: read-only Town01 preflight.
--capture-physics --confirm-temporary-spawn: spawn ONE temporary Model 3,
read get_physics_control(), get_control(), then destroy it. NEVER issue world
or client ticks, VehicleControl, autopilot, physics changes, or world settings.
This is a diagnostic, not a proof of CARLA's internal brake torque mapping.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import carla_calibrate_m6b3 as base

HERE = Path(__file__).resolve().parent
DEFAULT_OUT = HERE / 'output/carla_calibration_6b6c/physics_inspection_001'
BASELINE = HERE / 'output/carla_calibration_6b6b/pulse_b000_001/summary.json'
TRIAL = HERE / 'output/carla_calibration_6b6b/pulse_b002_001/summary.json'
WHEEL_LABELS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def num(o, name):
    try:
        v = float(getattr(o, name))
        return v if math.isfinite(v) else None
    except (ValueError, TypeError, AttributeError, OverflowError):
        return None


def flag(o, name):
    try:
        v = getattr(o, name)
    except AttributeError:
        return None
    return bool(v) if isinstance(v, (bool, int)) else None


def vec(o, n=3):
    if o is None:
        return None
    names = ('x', 'y', 'z')[:n]
    vals = [num(o, field) for field in names]
    return vals if all(x is not None for x in vals) else None


def physics_report(p):
    """Lossless-for-relevant-numerics serialization, missing fields = null.

    0.9.16 documents max_brake_torque (Nm), wheel radius (cm), and
    zero-throttle clutch damping. No call to apply_physics_control() is made.
    """
    names = (
        'mass', 'drag_coefficient', 'max_rpm', 'moi',
        'damping_rate_full_throttle',
        'damping_rate_zero_throttle_clutch_engaged',
        'damping_rate_zero_throttle_clutch_disengaged',
        'gear_switch_time', 'clutch_strength', 'final_ratio',
        'reverse_gear_ratio',
    )
    data = {key: num(p, key) for key in names}
    data.update(use_gear_autobox=flag(p, 'use_gear_autobox'),
                use_sweep_wheel_collision=flag(p, 'use_sweep_wheel_collision'),
                center_of_mass_m=vec(getattr(p, 'center_of_mass', None)),
                torque_curve_rpm_Nm=[vec(q, 2) for q in getattr(p, 'torque_curve', [])],
                steering_curve=[vec(q, 2) for q in getattr(p, 'steering_curve', [])],
                forward_gears=[])
    for g in getattr(p, 'forward_gears', []):
        data['forward_gears'].append({k: num(g, k) for k in ('ratio', 'down_ratio', 'up_ratio')})
    data['wheels'] = []
    for i, w in enumerate(getattr(p, 'wheels', [])):
        d = {key: num(w, key) for key in (
            'max_brake_torque', 'max_handbrake_torque', 'radius',
            'tire_friction', 'damping_rate', 'max_steer_angle',
            'long_stiff_value', 'lat_stiff_max_load', 'lat_stiff_value'
        )}
        # Some builds expose the alternative spelling; record the original
        # separately without guessing which one was used by the simulator.
        d['max_hand_brake_torque_alternative'] = num(w, 'max_hand_brake_torque')
        d['position_raw'] = vec(getattr(w, 'position', None))
        d['wheel_index'] = i
        d['wheel_label'] = WHEEL_LABELS[i] if i < 4 else f'wheel_{i}'
        data['wheels'].append(d)
    return data


def control_report(c):
    return {
        'throttle': num(c, 'throttle'), 'steer': num(c, 'steer'),
        'brake': num(c, 'brake'), 'hand_brake': flag(c, 'hand_brake'),
        'reverse': flag(c, 'reverse'), 'manual_gear_shift': flag(c, 'manual_gear_shift'),
        'gear_field': num(c, 'gear'),
    }


def illustrative_torque_estimate(physics, brake=0.02):
    """Strictly a linear-mapping *hypothesis*, NOT CARLA's verified dynamics."""
    wheels = physics['wheels']
    mass = physics['mass']
    if not wheels or mass is None or mass <= 0:
        return None
    terms = []
    for w in wheels:
        tq = w['max_brake_torque']
        radius_cm = w['radius']
        if tq is None or tq < 0 or radius_cm is None or radius_cm <= 0:
            return None
        terms.append(tq / (radius_cm / 100.0))
    return {
        'brake_command_assumed': brake,
        'sum_max_wheel_torque_Nm': sum(w['max_brake_torque'] for w in wheels),
        'calculated_deceleration_mps2': brake * sum(terms) / mass,
        'IMPORTANT': (
            'HYPOTHETICAL only: assumes wheel brake torque equals command * max_brake_torque, '
            'with no driveline torque, wheel slip, friction limits, control nonlinearities, '
            'solver effects, or engine damping. NOT a prediction or calibrated CARLA model.'
        ),
    }


def load_pulses(control_path, trial_path):
    """Pure offline comparison of previous control and aborted pulse reports."""
    cp, tp = Path(control_path), Path(trial_path)
    a = json.loads(cp.read_text(encoding='utf-8'))
    b = json.loads(tp.read_text(encoding='utf-8'))
    for name, r, expect in (('control', a, 0.), ('trial', b, .02)):
        if r.get('schema_version') != 'm6b6b-brake-pulse-v1':
            raise ValueError(f'{name} schema mismatch')
        if abs(float(r.get('test_brake', float('nan'))) - expect) > 1e-9:
            raise ValueError(f'{name} brake value not expected {expect}')
        if (r.get('collisions') or []):
            raise ValueError(f'{name} reports collisions')
        if not all(r.get('cleanup', {}).get(k) is True for k in (
            'vehicle_destroy_returned_success', 'sensor_destroy_returned_success', 'settings_restored')):
            raise ValueError(f'{name} cleanup not confirmed')
        if abs(float(r['sample_dt_s']) - .05) > 1e-6:
            raise ValueError(f'{name} sample dt mismatch')
    if a.get('status') != 'completed' or b.get('status') != 'aborted':
        raise ValueError('Expected completed zero control and aborted 0.02 trial')
    if a.get('source_hashes') != b.get('source_hashes'):
        raise ValueError('Control and trial source provenance mismatch')
    pa, pb = a['pulse_response'], b['pulse_response']
    if abs(float(pa['t_s']) - float(pb['t_s'])) > 1e-7:
        raise ValueError('Pulse simulation times differ')
    if abs(float(pa['speed_before_mps']) - float(pb['speed_before_mps'])) > 0.03:
        raise ValueError('Pulse starting speeds not comparable')
    if abs(float(pb['applied_brake']) - .02) > .002 or abs(float(pa['applied_brake'])) > .002:
        raise ValueError('Pulse readbacks mismatch')
    return {
        'control_report_sha256': hashlib.sha256(cp.read_bytes()).hexdigest(),
        'trial_report_sha256': hashlib.sha256(tp.read_bytes()).hexdigest(),
        'source_hashes': a['source_hashes'],
        'pulse_time_s': pa['t_s'],
        'baseline_speed_before_mps': pa['speed_before_mps'],
        'baseline_speed_after_mps': pa['speed_after_mps'],
        'baseline_step_accel_mps2': pa['finite_difference_accel_mps2'],
        'trial_speed_before_mps': pb['speed_before_mps'],
        'trial_speed_after_mps': pb['speed_after_mps'],
        'trial_step_accel_mps2': pb['finite_difference_accel_mps2'],
        'observed_step_deceleration_difference_mps2':
            float(pa['finite_difference_accel_mps2']) - float(pb['finite_difference_accel_mps2']),
        'interpretation': 'Observed difference, not the cause of the difference; no Rulebook/Scenic involved.',
    }


def save_json(path, doc):
    path = Path(path)
    # Refuse any overwrite, including a previous aborted run.
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as f:
        json.dump(doc, f, indent=2, allow_nan=False)
        f.write('\n')
    return path


def settings_record(world):
    s = world.get_settings()
    return {k: getattr(s, k, None) for k in (
        'synchronous_mode', 'fixed_delta_seconds', 'no_rendering_mode',
        'substepping', 'max_substep_delta_time', 'max_substeps'
    )}


def capture(args, obs):
    """Only world mutations: try_spawn_actor and destroy for our own actor."""
    report_path = Path(args.out) / 'brake_physics_report.json'
    if report_path.exists():
        raise FileExistsError(f'Refusing to overwrite {report_path}')
    carla, client, world, bp, waypoint, pre = base.preflight(args, obs, drive=True)
    if world.get_settings().synchronous_mode:
        raise RuntimeError('Preflight world unexpectedly became synchronous')
    settings_before = settings_record(world)
    report = {
        'schema_version': 'm6b6c-physics-inspection-v1',
        'status': 'not_started',
        'actor_type_requested': 'vehicle.tesla.model3',
        'observation_sha256': obs['sha256'],
        'stable_observation_frame': obs['source_frame'],
        'preflight': pre,
        'no_vehicle_controls_applied': True,
        'no_physics_configuration_modified': True,
        'no_world_or_client_ticks_issued': True,
        'no_world_settings_modified': True,
        'settings_before': settings_before,
        'cleanup': {'actor_destroy_returned_success': None, 'settings_unchanged': None},
        'limitations': [
            'The temporary vehicle is not driven or allowed a fixed settling interval.',
            'The asynchronous CARLA world can advance on its own during a read-only inspection.',
            'Physics configuration is not proof of the torque generated by a given brake command.',
            'Control readback immediately after spawn is not a frame-locked measurement.',
            'This does not reproduce the 0.02 brake anomaly or establish its root cause.',
        ],
    }
    actor = None
    try:
        x, y = obs['body_center_cr_xy_m']
        yaw_carla = -obs['yaw_cr_rad']
        tf = carla.Transform(
            carla.Location(x, -y, waypoint.location.z + 0.5),
            carla.Rotation(yaw=math.degrees(yaw_carla))
        )
        actor = world.try_spawn_actor(bp, tf)
        if actor is None:
            raise RuntimeError('Temporary Tesla spawn failed; no actor created')
        report['actor_id'] = int(actor.id)
        report['actor_type_actual'] = str(actor.type_id)
        if actor.type_id != 'vehicle.tesla.model3':
            raise RuntimeError('Spawned blueprint type mismatch')
        physics = physics_report(actor.get_physics_control())
        report['physics'] = physics
        report['initial_last_control_readback'] = control_report(actor.get_control())
        report['illustrative_linear_torque_hypothesis'] = illustrative_torque_estimate(physics)
        report['status'] = 'physics_read'
    except BaseException as exc:
        report['status'] = 'inspection_failed'
        report['reason'] = type(exc).__name__ + ': ' + str(exc)
        if isinstance(exc, (KeyboardInterrupt, SystemExit)):
            report['interrupted'] = True
    finally:
        if actor is not None:
            try:
                report['cleanup']['actor_destroy_returned_success'] = bool(actor.destroy())
            except BaseException as exc:
                report['cleanup']['actor_destroy_returned_success'] = False
                report['cleanup']['actor_destroy_error'] = type(exc).__name__ + ': ' + str(exc)
        else:
            report['cleanup']['actor_destroy_returned_success'] = True
        try:
            settings_after = settings_record(world)
            report['settings_after'] = settings_after
            report['cleanup']['settings_unchanged'] = settings_after == settings_before
        except BaseException as exc:
            report['cleanup']['settings_unchanged'] = False
            report['cleanup']['settings_error'] = type(exc).__name__ + ': ' + str(exc)
        if report['cleanup']['actor_destroy_returned_success'] is not True or not report['cleanup']['settings_unchanged']:
            report['status'] = 'cleanup_or_settings_unconfirmed'
        save_json(report_path, report)
        print('CARLA BRAKE PHYSICS:', report['status'], 'output:', report_path)
        if 'physics' in report:
            p = report['physics']
            print('Mass:', p['mass'], 'kg; engine zero-throttle damping:',
                  p['damping_rate_zero_throttle_clutch_engaged'])
            print('Wheel brake torque (Nm):', [w['max_brake_torque'] for w in p['wheels']])
            print('Wheel radii (cm):', [w['radius'] for w in p['wheels']])
        print('Owned actor destroyed:', report['cleanup']['actor_destroy_returned_success'])
        print('World settings unchanged:', report['cleanup']['settings_unchanged'])
    return 0 if report['status'] == 'physics_read' else 2


def make_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation', type=Path, default=base.DEFAULT_OBSERVATION)
    p.add_argument('--out', type=Path, default=DEFAULT_OUT)
    actions = p.add_mutually_exclusive_group()
    actions.add_argument('--review-pulses', action='store_true', help='Compare two archived pulse JSONs offline')
    actions.add_argument('--inspect-server', action='store_true', help='Read-only CARLA preflight; spawn nothing')
    actions.add_argument('--capture-physics', action='store_true', help='Temporarily spawn one vehicle, read physics, destroy')
    p.add_argument('--confirm-temporary-spawn', action='store_true', help='Required with --capture-physics only')
    p.add_argument('--control-summary', type=Path, default=BASELINE)
    p.add_argument('--trial-summary', type=Path, default=TRIAL)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=2000)
    p.add_argument('--timeout', type=float, default=10.)
    return p


def main(argv=None):
    parser = make_parser()
    args = parser.parse_args(argv)
    if args.capture_physics != args.confirm_temporary_spawn:
        parser.error('--capture-physics requires --confirm-temporary-spawn, and confirmation is not valid alone')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Timeout must be positive')
    if args.port <= 0 or args.port > 65535:
        parser.error('Invalid port')
    try:
        if args.review_pulses:
            result = load_pulses(args.control_summary, args.trial_summary)
            path = save_json(Path(args.out) / 'pulse_comparison.json', result)
            print('OFFLINE PULSE COMPARISON:', path)
            print('Observed baseline step acceleration:', result['baseline_step_accel_mps2'], 'm/s²')
            print('Observed 0.02-brake step acceleration:', result['trial_step_accel_mps2'], 'm/s²')
            print('No CARLA connection, no actor, no physics settings change.')
            return 0
        obs = base.read_stable_observation(args.observation)
        if not (args.inspect_server or args.capture_physics):
            print('OFFLINE VALIDATION: stable observation:', obs['source_frame'], obs['sha256'])
            print('No CARLA connection, no actor created, no physics changes.')
            return 0
        if args.inspect_server:
            *_, info = base.preflight(args, obs, drive=False)
            print('READ-ONLY PREFLIGHT:', json.dumps(info, indent=2))
            return 0
        return capture(args, obs)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ImportError) as exc:
        print('BRAKE PHYSICS INSPECTION FAILED SAFE:', type(exc).__name__, str(exc))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
