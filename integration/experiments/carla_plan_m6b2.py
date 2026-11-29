"""Milestone 6B-2: OFFLINE observed-state bicycle search (NO CARLA control).

This project-owned adapter deliberately does not modify Milestone 4E-B or 6A.
It reuses 4E-B's RK4 dynamics, geometry/route conventions, beam pruning,
lexicographic priority ranking, and trajectory serialization, while changing:
  * root state: measured CARLA observation, not route-station-zero constructor;
  * speed bound: explicitly 0..original max, so an observed parked vehicle is valid;
  * ego footprint: observed Model 3 bounding-box dimensions;
  * obstacle: measured 2D bbox polygon + an explicitly configured hard margin.

This is numerical OFFLINE exploration, NOT CARLA driving or certified safety.
"""
# Import: load annotations for the services and helpers used below.
from __future__ import annotations

# Import: load argparse for the services and helpers used below.
import argparse
# Import: load Counter for the services and helpers used below.
from collections import Counter
# Import: load asdict, replace for the services and helpers used below.
from dataclasses import asdict, replace
# Import: load hashlib for the services and helpers used below.
import hashlib
# Import: load json for the services and helpers used below.
import json
# Import: load math for the services and helpers used below.
import math
# Import: load Path for the services and helpers used below.
from pathlib import Path

# Import: load MultiPoint, Point for the services and helpers used below.
from shapely.geometry import MultiPoint, Point
# Import: load prep for the services and helpers used below.
from shapely.prepared import prep

# These are PROJECT-owned prior milestone modules, not external research packages.
# Import: load town01_bicycle_graph for the services and helpers used below.
import town01_bicycle_graph as m
# Import: load load_town01_road for the services and helpers used below.
from town01_feasibility_check import load_town01_road
# Import: load read_route_csv for the services and helpers used below.
from town01_motion_graph import read_route_csv

# State update: assign the computed value to HERE for use by later logic.
# Module constant/state binding: define HERE here so the module and its callers share this configuration or initial value.
HERE = Path(__file__).resolve().parent
# State update: assign the computed value to DEFAULT_OBSERVATION for use by later logic.
# Module constant/state binding: define DEFAULT_OBSERVATION here so the module and its callers share this configuration or initial value.
DEFAULT_OBSERVATION = HERE / 'output/carla_observation_6b1/live_observation.json'
# State update: assign the computed value to DEFAULT_SUMMARY for use by later logic.
# Module constant/state binding: define DEFAULT_SUMMARY here so the module and its callers share this configuration or initial value.
DEFAULT_SUMMARY = HERE / 'output/town01_bicycle_graph_beam800_min40/summary.json'
# State update: assign the computed value to DEFAULT_OUT for use by later logic.
# Module constant/state binding: define DEFAULT_OUT here so the module and its callers share this configuration or initial value.
DEFAULT_OUT = HERE / 'output/carla_plan_6b2'


# Function finite: execute this subroutine with name, value; its body validates inputs, performs the milestone operation, and reports or returns the result.
def finite(name, value):
    # Branch: if isinstance(value, bool) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if isinstance(value, bool):
        # Failure path: raise ValueError(f'{name} cannot be boolean') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(f'{name} cannot be boolean')
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to x for use by later logic.
        x = float(value)
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (TypeError, ValueError) as exc:
        # Failure path: raise ValueError(f'{name} must be numeric') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(f'{name} must be numeric') from exc
    # Branch: if not math.isfinite(x) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not math.isfinite(x):
        # Failure path: raise ValueError(f'{name} must be finite') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(f'{name} must be finite')
    # Return path: finish this subroutine and return x to the caller.
    return x


# Function sha256: execute this subroutine with path; its body validates inputs, performs the milestone operation, and reports or returns the result.
def sha256(path):
    # Return path: finish this subroutine and return hashlib.sha256(Path(path).read_bytes()).hexdigest() to the caller.
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# Function configuration_from_summary: execute this subroutine with summary; its body validates inputs, performs the milestone operation, and reports or returns the result.
def configuration_from_summary(summary, *, horizon_steps=None, beam_width=None):
    """Preserve exact 4E-B config, then explicitly permit nonnegative speed."""
    # State update: assign the computed value to settings for use by later logic.
    settings = dict(summary['settings'])
    # Loop: iterate over ('accelerations_mps2', 'steering_rates_deg_s'), assigning each item to name and processing the body once per item.
    for name in ('accelerations_mps2', 'steering_rates_deg_s'):
        # State update: assign the computed value to the selected value for use by later logic.
        settings[name] = tuple(settings[name])
    # Validates *original* config with its original positive speed lower bound.
    # State update: assign the computed value to original for use by later logic.
    original = replace(m.Config(), **settings)
    # Subroutine or side-effect step: evaluate m.validate_config(original) to advance processing or update external state.
    m.validate_config(original)
    # Branch: if horizon_steps is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if horizon_steps is not None:
        # Branch: if not isinstance(horizon_steps, int) or not 1 <= horizon_steps <= 12 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not isinstance(horizon_steps, int) or not 1 <= horizon_steps <= 12:
            # Failure path: raise ValueError('horizon_steps must be an integer in 1..12') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('horizon_steps must be an integer in 1..12')
    # Branch: if beam_width is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if beam_width is not None:
        # Branch: if not isinstance(beam_width, int) or not 1 <= beam_width <= 2000 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not isinstance(beam_width, int) or not 1 <= beam_width <= 2000:
            # Failure path: raise ValueError('beam_width must be an integer in 1..2000') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('beam_width must be an integer in 1..2000')
    # 4E-B's original validate_config prohibits zero. The adapted primitive below
    # checks every sampled speed in [0, max], including the root state.
    # Return path: finish this subroutine and return replace(original, speed_min_mps=0.0, horizon_steps=horizon_steps or original.horizon_st... to the caller.
    return replace(original, speed_min_mps=0.0,
                   horizon_steps=horizon_steps or original.horizon_steps,
                   beam_width=beam_width or original.beam_width)


# Function _xy_vertices: execute this subroutine with observation, actor; its body validates inputs, performs the milestone operation, and reports or returns the result.
def _xy_vertices(observation, actor):
    # State update: assign the computed value to vertices for use by later logic.
    vertices = observation[actor]['bbox']['vertices_commonroad_xy_m']
    # Branch: if len(vertices) != 8 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if len(vertices) != 8:
        # Failure path: raise ValueError(actor + ' must provide exactly eight 3D bbox vertices') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(actor + ' must provide exactly eight 3D bbox vertices')
    # Branch: if any(not isinstance(p, (list, tuple)) or len(p) != 2 for p in vertices) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if any(not isinstance(p, (list, tuple)) or len(p) != 2 for p in vertices):
        # Failure path: raise ValueError(actor + ' bounding box vertices must be XY pairs') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(actor + ' bounding box vertices must be XY pairs')
    # Return path: finish this subroutine and return [(finite(actor + '.bbox.x', p[0]), finite(actor + '.bbox.y', p[1])) for p in vertices] to the caller.
    return [(finite(actor + '.bbox.x', p[0]), finite(actor + '.bbox.y', p[1]))
            for p in vertices]


# Function measured_geometry: execute this subroutine with observation, cfg; its body validates inputs, performs the milestone operation, and reports or returns the result.
def measured_geometry(observation, cfg, *, obstacle_hard_margin_m=0.10):
    """Conservative 2D proxy, NOT an assertion about CARLA's collision mesh."""
    # State update: assign the computed value to margin for use by later logic.
    margin = finite('obstacle_hard_margin_m', obstacle_hard_margin_m)
    # Branch: if not 0 <= margin <= 1 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not 0 <= margin <= 1:
        # Failure path: raise ValueError('Obstacle hard margin must be within 0..1 m') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Obstacle hard margin must be within 0..1 m')
    # State update: assign the computed value to ego for use by later logic.
    ego = observation['ego']['bbox']
    # State update: assign the computed value to ex, ey, ez for use by later logic.
    ex, ey, ez = (finite('ego half extent', x) for x in ego['local_half_extents_m'])
    # Branch: if min(ex, ey, ez) <= 0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if min(ex, ey, ez) <= 0:
        # Failure path: raise ValueError('Invalid ego bounding box extents') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Invalid ego bounding box extents')
    # Local box dimensions, not world axis-aligned widths (which rotate with yaw).
    # State update: assign the computed value to cfg for use by later logic.
    cfg = replace(cfg, length_m=2.0 * ex, width_m=2.0 * ey)
    # State update: assign the computed value to raw for use by later logic.
    raw = MultiPoint(_xy_vertices(observation, 'obstacle')).convex_hull
    # Branch: if raw.geom_type != 'Polygon' or raw.is_empty or raw.area <= 1e-6 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if raw.geom_type != 'Polygon' or raw.is_empty or raw.area <= 1e-6:
        # Failure path: raise ValueError('Measured obstacle footprint is degenerate') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Measured obstacle footprint is degenerate')
    # State update: assign the computed value to center for use by later logic.
    center = observation['obstacle']['center_cr_xy_m']
    # Branch: if raw.centroid.distance(Point(finite('obstacle.cx', center[0]), finite('obstacle.cy', cen... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if raw.centroid.distance(Point(finite('obstacle.cx', center[0]),
                                       finite('obstacle.cy', center[1]))) > .10:
        # Failure path: raise ValueError('Obstacle centroid and declared center disagree') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Obstacle centroid and declared center disagree')
    # State update: assign the computed value to hard for use by later logic.
    hard = raw.buffer(margin)
    # Branch: if hard.is_empty or not hard.is_valid is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if hard.is_empty or not hard.is_valid:
        # Failure path: raise ValueError('Obstacle hard collision polygon is invalid') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Obstacle hard collision polygon is invalid')
    # Return path: finish this subroutine and return cfg, raw, hard to the caller.
    return cfg, raw, hard



# Function _stationary_negative_speed_to_zero: execute this subroutine with observation, speed; its body validates inputs, performs the milestone operation, and reports or returns the result.
def _stationary_negative_speed_to_zero(observation, speed):
    """Handle only signed negative residuals from VERIFIED passive settling.

    Return the raw value otherwise (including all unsupported reverse motion).
    This is an explicit modeling approximation, not a change to CARLA data.
    """
    # Branch: if speed >= 0.0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if speed >= 0.0:
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # Branch: if observation.get('stability_capture_mode') != 'passive_multi_frame' is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation.get('stability_capture_mode') != 'passive_multi_frame':
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # Branch: if observation.get('cleanup_ok') is not True is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation.get('cleanup_ok') is not True:
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # State update: assign the computed value to stability for use by later logic.
    stability = observation.get('stability') or {}
    # State update: assign the computed value to latest for use by later logic.
    latest = stability.get('latest') or {}
    # State update: assign the computed value to criteria for use by later logic.
    criteria = stability.get('criteria') or {}
    # Branch: if latest.get('accepted') is not True is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if latest.get('accepted') is not True:
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # Never exceed the capture's own horizontal/vertical settling thresholds.
    # State update: assign the computed value to h_limit for use by later logic.
    h_limit = min(0.05, finite('settling horizontal threshold',
                               criteria.get('max_ego_horizontal_speed_mps', 0)))
    # State update: assign the computed value to v_limit for use by later logic.
    v_limit = min(0.05, finite('settling vertical threshold',
                               criteria.get('max_ego_vertical_speed_mps', 0)))
    # Branch: if h_limit <= 0 or v_limit <= 0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if h_limit <= 0 or v_limit <= 0:
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # State update: assign the computed value to velocity for use by later logic.
    velocity = observation['ego']['velocity_carla_xyz_mps']
    # Branch: if len(velocity) != 3 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if len(velocity) != 3:
        # Failure path: raise ValueError('Expected three measured velocity components') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Expected three measured velocity components')
    # State update: assign the computed value to vx, vy, vz for use by later logic.
    vx, vy, vz = (finite('measured velocity', x) for x in velocity)
    # State update: assign the computed value to horizontal for use by later logic.
    horizontal = math.hypot(vx, vy)
    # Branch: if horizontal > h_limit or abs(vz) > v_limit or abs(speed) > h_limit or abs(speed) > horiz... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if (horizontal > h_limit or abs(vz) > v_limit or
            abs(speed) > h_limit or abs(speed) > horizontal + 1e-5):
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # Reconfirm that the gate's accepted terminal frame was essentially at rest.
    # Branch: if finite('settling horizontal speed', latest.get('ego_horizontal_speed_mps')) > h_limit o... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if (finite('settling horizontal speed', latest.get('ego_horizontal_speed_mps')) > h_limit or
            abs(finite('settling vertical speed', latest.get('ego_vertical_speed_mps'))) > v_limit):
        # Return path: finish this subroutine and return speed to the caller.
        return speed
    # Return path: finish this subroutine and return 0.0 to the caller.
    return 0.0


# Function observed_vehicle: execute this subroutine with observation, cfg; its body validates inputs, performs the milestone operation, and reports or returns the result.
def observed_vehicle(observation, cfg, *, max_vertical_speed_mps=0.10):
    """Validate and return (4E-B Vehicle, issues). Stability issues are separate.

        Converts and validates the observed vehicle state for the bicycle planner
    """
    # Branch: if observation.get('milestone') != '6B-1' is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation.get('milestone') != '6B-1':
        # Failure path: raise ValueError('Expected Milestone 6B-1 observation') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Expected Milestone 6B-1 observation')
    # State update: assign the computed value to server for use by later logic.
    server = observation.get('server') or {}
    # Branch: if server.get('map', '').split('/')[-1] != 'Town01' is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if server.get('map', '').split('/')[-1] != 'Town01':
        # Failure path: raise ValueError('Observation was not captured on Town01') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Observation was not captured on Town01')
    # Branch: if server.get('carla_client_version') != '0.9.16' or server.get('carla_server_version') !=... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if server.get('carla_client_version') != '0.9.16' or server.get('carla_server_version') != '0.9.16':
        # Failure path: raise ValueError('Unverified CARLA client/server version') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Unverified CARLA client/server version')
    # Branch: if not str(observation['ego']['type_id']).startswith('vehicle.') or not str(observation['o... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not str(observation['ego']['type_id']).startswith('vehicle.') or not str(observation['obstacle']['type_id']).startswith('static.prop.'):
        # Failure path: raise ValueError('Unexpected ego/obstacle types') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Unexpected ego/obstacle types')
    # Branch: if observation['ego']['actor_id'] == observation['obstacle']['actor_id'] is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation['ego']['actor_id'] == observation['obstacle']['actor_id']:
        # Failure path: raise ValueError('Ego and obstacle actor IDs must differ') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Ego and obstacle actor IDs must differ')
    # Branch: if not isinstance(observation['snapshot']['frame'], int) or observation['snapshot']['frame... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not isinstance(observation['snapshot']['frame'], int) or observation['snapshot']['frame'] < 0:
        # Failure path: raise ValueError('Invalid source frame') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Invalid source frame')
    # State update: assign the computed value to candidate for use by later logic.
    candidate = observation['planner_initial_state_candidate']
    # State update: assign the computed value to q for use by later logic.
    q = m.Vehicle(*(finite(k, candidate[k]) for k in (
        'rear_axle_x_cr_m', 'rear_axle_y_cr_m', 'yaw_cr_rad', 'forward_speed_mps', 'steer_rad')))
    # Compare ORIGINAL candidate and measured speed before any interpretation.
    # State update: assign the computed value to measured_speed for use by later logic.
    measured_speed = finite('observed forward speed', observation['ego']['longitudinal_speed_mps'])
    # Branch: if abs(q.v - measured_speed) > .01 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(q.v - measured_speed) > .01:
        # Failure path: raise ValueError('Candidate speed differs from CARLA measured forward speed') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Candidate speed differs from CARLA measured forward speed')
    # Verified parked captures may have signed negative residual velocity.
    # Only such near-zero residuals are represented as exact zero for a
    # forward-only bicycle model; CARLA observation data are not modified.
    # State update: assign the computed value to q for use by later logic.
    q = replace(q, v=_stationary_negative_speed_to_zero(observation, q.v))
    # Branch: if q.v < 0 or q.v > cfg.speed_max_mps + 1e-7 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if q.v < 0 or q.v > cfg.speed_max_mps + 1e-7:
        # Failure path: raise ValueError('Observed forward speed is outside the supported [0, max] bicycle range') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Observed forward speed is outside the supported [0, max] bicycle range')
    # Branch: if abs(q.steer) > m.rad(cfg.max_abs_steering_deg) + 1e-7 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(q.steer) > m.rad(cfg.max_abs_steering_deg) + 1e-7:
        # Failure path: raise ValueError('Observed steering exceeds planner limit') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Observed steering exceeds planner limit')
    # State update: assign the computed value to angles for use by later logic.
    angles = observation['ego']['front_wheel_physics_angles_carla_deg']
    # Branch: if len(angles) != 2 or max(abs(finite('wheel angle', a)) for a in angles) >= .5 or abs(q.s... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if len(angles) != 2 or max(abs(finite('wheel angle', a)) for a in angles) >= .5 or abs(q.steer) > 1e-8:
        # Failure path: raise ValueError('Only near-zero observed wheel steering is supported until sign calibration') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Only near-zero observed wheel steering is supported until sign calibration')
    # State update: assign the computed value to cx, cy for use by later logic.
    cx, cy = m.body_center(q, cfg)
    # State update: assign the computed value to obs_cx, obs_cy for use by later logic.
    obs_cx, obs_cy = (finite('ego center', v) for v in observation['ego']['body_center_cr_xy_m'])
    # Branch: if math.hypot(cx - obs_cx, cy - obs_cy) > .05 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if math.hypot(cx - obs_cx, cy - obs_cy) > .05:
        # Failure path: raise ValueError('Observed rear axle and measured ego body center are inconsistent') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Observed rear axle and measured ego body center are inconsistent')
    # State update: assign the computed value to lateral for use by later logic.
    lateral = finite('lateral velocity', observation['ego']['lateral_speed_mps'])
    # Branch: if abs(lateral) > .5 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(lateral) > .5:
        # Failure path: raise ValueError('Significant lateral velocity violates the no-slip bicycle assumption') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Significant lateral velocity violates the no-slip bicycle assumption')
    # State update: assign the computed value to vz for use by later logic.
    vz = finite('vertical velocity', observation['ego']['velocity_carla_xyz_mps'][2])
    # State update: assign the computed value to issues for use by later logic.
    issues = []
    # Branch: if abs(vz) > max_vertical_speed_mps is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(vz) > max_vertical_speed_mps:
        # Subroutine or side-effect step: evaluate issues.append(f'ego is not vertically settled (|vz|={abs(vz):.3f} m/s)') to advance processing or update external state.
        issues.append(f'ego is not vertically settled (|vz|={abs(vz):.3f} m/s)')
    # Branch: if observation.get('observation_mode') == 'temporary_spawn_passive_snapshot' and observati... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation.get('observation_mode') == 'temporary_spawn_passive_snapshot' and observation.get('cleanup_ok') is not True:
        # Subroutine or side-effect step: evaluate issues.append('temporary actor cleanup was not confirmed') to advance processing or update external state.
        issues.append('temporary actor cleanup was not confirmed')
    # Branch: if observation['obstacle'].get('collision_mesh_verified') is not True is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation['obstacle'].get('collision_mesh_verified') is not True:
        # Subroutine or side-effect step: evaluate issues.append('CARLA collision mesh remains unverified; only bbox proxy is available') to advance processing or update external state.
        issues.append('CARLA collision mesh remains unverified; only bbox proxy is available')
    # Return path: finish this subroutine and return q, issues to the caller.
    return q, issues


# Function evaluate: execute this subroutine with q, cfg, route, road, prepared, obstacle_hard; its body validates inputs, performs the milestone operation, and reports or returns the result.
def evaluate(q, cfg, route, road, prepared, obstacle_hard):
    """Feasibility & priority costs at ONE integration sample.
    
        Calculates obstacle clearance and route-centerline costs at a sampled state
    """
    # Branch: if q.v < -1e-7 or q.v > cfg.speed_max_mps + 1e-7 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if q.v < -1e-7 or q.v > cfg.speed_max_mps + 1e-7:
        # Return path: finish this subroutine and return None, 'speed_limit' to the caller.
        return None, 'speed_limit'
    # Branch: if abs(q.steer) > m.rad(cfg.max_abs_steering_deg) + 1e-7 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(q.steer) > m.rad(cfg.max_abs_steering_deg) + 1e-7:
        # Return path: finish this subroutine and return None, 'steering_limit' to the caller.
        return None, 'steering_limit'
    # Branch: if q.v * q.v * abs(math.tan(q.steer)) / cfg.wheelbase_m > cfg.max_lateral_accel_mps2 + 1e-7 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if q.v * q.v * abs(math.tan(q.steer)) / cfg.wheelbase_m > cfg.max_lateral_accel_mps2 + 1e-7:
        # Return path: finish this subroutine and return None, 'lateral_accel_limit' to the caller.
        return None, 'lateral_accel_limit'
    # State update: assign the computed value to cx, cy for use by later logic.
    cx, cy = m.body_center(q, cfg)
    # State update: assign the computed value to s, d, tangent for use by later logic.
    s, d, tangent = m.route_projection(route, cx, cy)
    # State update: assign the computed value to heading_error for use by later logic.
    heading_error = m.wrap(q.yaw - tangent)
    # Branch: if abs(d) > cfg.max_abs_route_offset_m + 1e-7 or abs(heading_error) > m.rad(cfg.max_abs_he... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(d) > cfg.max_abs_route_offset_m + 1e-7 or abs(heading_error) > m.rad(cfg.max_abs_heading_error_deg) + 1e-7:
        # Return path: finish this subroutine and return None, 'route_deviation_limit' to the caller.
        return None, 'route_deviation_limit'
    # State update: assign the computed value to footprint for use by later logic.
    footprint = m._footprint(q, cfg)
    # Branch: if not prepared.covers(footprint) and footprint.difference(road).area > cfg.road_area_tole... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not prepared.covers(footprint) and footprint.difference(road).area > cfg.road_area_tolerance_m2:
        # Return path: finish this subroutine and return None, 'road_footprint' to the caller.
        return None, 'road_footprint'
    # Branch: if footprint.intersects(obstacle_hard) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if footprint.intersects(obstacle_hard):
        # Return path: finish this subroutine and return None, 'hard_obstacle_collision' to the caller.
        return None, 'hard_obstacle_collision'
    # State update: assign the computed value to clearance for use by later logic.
    clearance = footprint.distance(obstacle_hard)
    # Return path: finish this subroutine and return (s, d, heading_error, max(0., cfg.clearance_margin_m - clearance), d*d), None to the caller.
    return (s, d, heading_error, max(0., cfg.clearance_margin_m - clearance), d*d), None


# Function observed_primitive: execute this subroutine with parent, acceleration, steering_rate, cfg, route, road, prepared, hard; its body validates inputs, performs the milestone operation, and reports or returns the result.
def observed_primitive(parent, acceleration, steering_rate, cfg, route, road, prepared, hard):
    # Branch: if abs(parent.state.steer + m.rad(steering_rate) * cfg.dt_s) > m.rad(cfg.max_abs_steering_... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(parent.state.steer + m.rad(steering_rate) * cfg.dt_s) > m.rad(cfg.max_abs_steering_deg) + 1e-9:
        # Return path: finish this subroutine and return None, 'steering_limit' to the caller.
        return None, 'steering_limit'
    # State update: assign the computed value to count for use by later logic.
    count = max(2, math.ceil(cfg.dt_s / cfg.integration_dt_s))
    # State update: assign the computed value to dt for use by later logic.
    dt = cfg.dt_s / count
    # State update: assign the computed value to current for use by later logic.
    current = parent.state
    # State update: assign the computed value to prev, reason for use by later logic.
    prev, reason = evaluate(current, cfg, route, road, prepared, hard)
    # Branch: if reason is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if reason:
        # Return path: finish this subroutine and return None, 'invalid_source_' + reason to the caller.
        return None, 'invalid_source_' + reason
    # State update: assign the computed value to samples, r9, r5 for use by later logic.
    samples, r9, r5 = [], 0., 0.
    # Loop: iterate over range(1, count + 1), assigning each item to i and processing the body once per item.
    for i in range(1, count + 1):
        # State update: assign the computed value to current for use by later logic.
        current = m.rk4_step(current, acceleration, steering_rate, dt, cfg.wheelbase_m)
        # State update: assign the computed value to cur, reason for use by later logic.
        cur, reason = evaluate(current, cfg, route, road, prepared, hard)
        # Branch: if reason is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if reason:
            # Return path: finish this subroutine and return None, reason to the caller.
            return None, reason
        # State update: apply the in-place operation to r9, preserving the variable for subsequent calculations.
        r9 += dt * (prev[3] + cur[3]) / 2
        # State update: apply the in-place operation to r5, preserving the variable for subsequent calculations.
        r5 += dt * (prev[4] + cur[4]) / 2
        # Subroutine or side-effect step: evaluate samples.append((i * dt, current, cur[0], cur[1], cur[2])) to advance processing or update external state.
        samples.append((i * dt, current, cur[0], cur[1], cur[2]))
        # State update: assign the computed value to prev for use by later logic.
        prev = cur
    # State update: assign the computed value to r4 for use by later logic.
    r4 = cfg.dt_s * (acceleration * acceleration + (steering_rate / 8.)**2)
    # Return path: finish this subroutine and return (samples, (r9, r5, r4), prev[0], prev[1], prev[2]), None to the caller.
    return (samples, (r9, r5, r4), prev[0], prev[1], prev[2]), None


# Function build_observed_motion_tree: execute this subroutine with route, road, cfg, start, hard; its body validates inputs, performs the milestone operation, and reports or returns the result.
def build_observed_motion_tree(route, road, cfg, start, hard):
    """Preserve original search/ranking, but use the measured root and obstacle.

        Generates the candidate trajectories starting from CARLA's observed state
    """
    # Branch: if not road.is_valid or road.is_empty is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not road.is_valid or road.is_empty:
        # Failure path: raise ValueError('Road geometry invalid') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Road geometry invalid')
    # State update: assign the computed value to prepared for use by later logic.
    prepared = prep(road)
    # State update: assign the computed value to first, reason for use by later logic.
    first, reason = evaluate(start, cfg, route, road, prepared, hard)
    # Branch: if reason is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if reason:
        # Failure path: raise ValueError('Observed initial state inadmissible: ' + reason) to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Observed initial state inadmissible: ' + reason)
    # State update: assign the computed value to s, d, heading for use by later logic.
    s, d, heading = first[:3]
    # State update: assign the computed value to root for use by later logic.
    root = m.Node(0, 0, start, None, None, s, d, heading, (0., 0., 0.), [])
    # State update: assign the computed value to nodes, layer, layers, rejects, next_id for use by later logic.
    nodes, layer, layers, rejects, next_id = {0: root}, [root], [], Counter(), 1
    # Loop: iterate over range(cfg.horizon_steps), assigning each item to step and processing the body once per item.
    for step in range(cfg.horizon_steps):
        # State update: assign the computed value to candidates for use by later logic.
        candidates = []
        # Loop: iterate over layer, assigning each item to src and processing the body once per item.
        for src in layer:
            # Loop: iterate over cfg.accelerations_mps2, assigning each item to acceleration and processing the body once per item.
            for acceleration in cfg.accelerations_mps2:
                # Loop: iterate over cfg.steering_rates_deg_s, assigning each item to steering_rate and processing the body once per item.
                for steering_rate in cfg.steering_rates_deg_s:
                    # State update: assign the computed value to outcome, reason for use by later logic.
                    outcome, reason = observed_primitive(src, acceleration, steering_rate, cfg, route, road, prepared, hard)
                    # Branch: if reason is true, execute this block; otherwise continue with the matching fallback/alternate path.
                    if reason:
                        # State update: apply the in-place operation to the selected value, preserving the variable for subsequent calculations.
                        rejects[reason] += 1
                        continue
                    # State update: assign the computed value to samples, cost, sn, dn, psi for use by later logic.
                    samples, cost, sn, dn, psi = outcome
                    # State update: assign the computed value to end for use by later logic.
                    end = samples[-1][1]
                    # State update: assign the computed value to total for use by later logic.
                    total = tuple(src.costs[j] + cost[j] for j in range(3))
                    # Subroutine or side-effect step: evaluate candidates.append(m.Node(next_id, step+1, end, src.node_id, (acceleration, steering_rat... to advance processing or update external state.
                    candidates.append(m.Node(next_id, step+1, end, src.node_id,
                                             (acceleration, steering_rate), sn, dn,
                                             psi, total, samples))
                    # State update: apply the in-place operation to next_id, preserving the variable for subsequent calculations.
                    next_id += 1
        # Branch: if not candidates is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not candidates:
            # Failure path: raise RuntimeError(f'No feasible observed-state primitives at step {step+1}; rejections={dict... to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError(f'No feasible observed-state primitives at step {step+1}; rejections={dict(rejects)}')
        # State update: assign the computed value to chosen for use by later logic.
        chosen = m.select_diverse_candidates(candidates, cfg)
        # Loop: iterate over chosen, assigning each item to node and processing the body once per item.
        for node in chosen:
            # State update: assign the computed value to the selected value for use by later logic.
            nodes[node.node_id] = node
        # Subroutine or side-effect step: evaluate layers.append({'step': step+1, 'parents': len(layer), 'viable_candidate_edges': len(can... to advance processing or update external state.
        layers.append({'step': step+1, 'parents': len(layer),
                       'viable_candidate_edges': len(candidates),
                       'retained_states': len(chosen),
                       'pruned_candidates': len(candidates)-len(chosen)})
        # State update: assign the computed value to layer for use by later logic.
        layer = chosen
    # Return path: finish this subroutine and return nodes, layer, layers, dict(rejects) to the caller.
    return nodes, layer, layers, dict(rejects)


# Function diagnostics: execute this subroutine with path, road, hard, cfg; its body validates inputs, performs the milestone operation, and reports or returns the result.
def diagnostics(path, road, hard, cfg):
    # State update: assign the computed value to states for use by later logic.
    states = [path[0].state] + [sample[1] for node in path[1:] for sample in node.samples]
    # State update: assign the computed value to outside for use by later logic.
    outside = max(m.footprint_outside_area(q, road, cfg) for q in states)
    # State update: assign the computed value to gap for use by later logic.
    gap = min(m._footprint(q, cfg).distance(hard) for q in states)
    # State update: assign the computed value to intersects for use by later logic.
    intersects = any(m._footprint(q, cfg).intersects(hard) for q in states)
    # Return path: finish this subroutine and return {'sample_count': len(states), 'maximum_road_outside_area_m2': outside, 'minimum_bbox_pr... to the caller.
    return {'sample_count': len(states), 'maximum_road_outside_area_m2': outside,
            'minimum_bbox_proxy_clearance_after_margin_m': gap,
            'sampled_road_pass': outside <= cfg.road_area_tolerance_m2 + 1e-8,
            'sampled_hard_obstacle_pass': not intersects,
            'sampled_max_speed_mps': max(q.v for q in states),
            'sampled_min_speed_mps': min(q.v for q in states),
            'sampled_max_abs_steering_deg': max(abs(math.degrees(q.steer)) for q in states)}


# Function check_provenance: execute this subroutine with summary, route_path, map_path; its body validates inputs, performs the milestone operation, and reports or returns the result.
def check_provenance(summary, route_path, map_path):
    # Branch: if summary.get('route_sha256') != sha256(route_path) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if summary.get('route_sha256') != sha256(route_path):
        # Failure path: raise ValueError('Route SHA256 mismatch with the recorded 4E-B experiment') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Route SHA256 mismatch with the recorded 4E-B experiment')
    # Branch: if summary.get('map_sha256') != sha256(map_path) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if summary.get('map_sha256') != sha256(map_path):
        # Failure path: raise ValueError('Map SHA256 mismatch with the recorded 4E-B experiment') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Map SHA256 mismatch with the recorded 4E-B experiment')
    # Branch: if summary.get('experiment', '').startswith('Milestone 4E-B') is False is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if summary.get('experiment', '').startswith('Milestone 4E-B') is False:
        # Failure path: raise ValueError('Expected a Milestone 4E-B summary') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Expected a Milestone 4E-B summary')


# Function verify_observation_scenario: execute this subroutine with observation, summary; its body validates inputs, performs the milestone operation, and reports or returns the result.
def verify_observation_scenario(observation, summary):
    '''Do not silently use a 6B-1 observation from another offline scenario.'''
    # State update: assign the computed value to center for use by later logic.
    center = observation['offline_obstacle']['commonroad_xy_m']
    # State update: assign the computed value to source for use by later logic.
    source = summary['obstacle_xy_m']
    # Branch: if len(center) != 2 or len(source) != 2 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if len(center) != 2 or len(source) != 2:
        # Failure path: raise ValueError('Missing source obstacle center') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Missing source obstacle center')
    # State update: assign the computed value to distance for use by later logic.
    distance = math.hypot(finite('observed reference obstacle x', center[0])-finite('summary obstacle x', source[0]),
                          finite('observed reference obstacle y', center[1])-finite('summary obstacle y', source[1]))
    # Branch: if distance > 0.02 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if distance > 0.02:
        # Failure path: raise ValueError('6B-1 source obstacle differs from 4E-B summary; mixed experiments') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('6B-1 source obstacle differs from 4E-B summary; mixed experiments')


# Function run_offline: execute this subroutine with observation, summary, route, road; its body validates inputs, performs the milestone operation, and reports or returns the result.
def run_offline(observation, summary, route, road, *, min_progress_m=5.0,
                hard_margin_m=.10, horizon_steps=None, beam_width=None,
                allow_unstable_offline=False):
    # State update: assign the computed value to cfg for use by later logic.
    cfg = configuration_from_summary(summary, horizon_steps=horizon_steps, beam_width=beam_width)
    # State update: assign the computed value to cfg, raw_obstacle, hard_obstacle for use by later logic.
    cfg, raw_obstacle, hard_obstacle = measured_geometry(observation, cfg,
                                                        obstacle_hard_margin_m=hard_margin_m)
    # State update: assign the computed value to start, issues for use by later logic.
    start, issues = observed_vehicle(observation, cfg)
    # State update: assign the computed value to initial_s, initial_d, initial_tangent for use by later logic.
    initial_s, initial_d, initial_tangent = m.route_projection(route, *m.body_center(start, cfg))
    # State update: assign the computed value to progress for use by later logic.
    progress = finite('minimum progress', min_progress_m)
    # Branch: if progress < 0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if progress < 0:
        # Failure path: raise ValueError('Minimum progress cannot be negative') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Minimum progress cannot be negative')
    # State update: assign the computed value to min_final_s for use by later logic.
    min_final_s = initial_s + progress
    # Branch: if min_final_s > route[-1][0] is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if min_final_s > route[-1][0]:
        # Failure path: raise ValueError('Requested progress exceeds route end') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Requested progress exceeds route end')
    # State update: assign the computed value to result for use by later logic.
    result = {'milestone': '6B-2', 'mode': 'offline_observation_replay_no_carla',
              'source_frame': observation['snapshot']['frame'],
              'start_state': asdict(start),
              'raw_observed_forward_speed_mps': finite('observed forward speed', observation['ego']['longitudinal_speed_mps']),
              'stationary_negative_speed_normalized_to_zero': (
                  finite('observed forward speed', observation['ego']['longitudinal_speed_mps']) < 0 and start.v == 0.0),
              'start_station_m': initial_s,
              'start_offset_m': initial_d,
              'minimum_final_station_m': min_final_s,
              'settings': asdict(cfg),
              'measured_ego_bbox_length_width_m': [cfg.length_m, cfg.width_m],
              'measured_obstacle_footprint_area_m2': raw_obstacle.area,
              'measured_obstacle_bbox_cr_xy_exterior_m': [list(p) for p in raw_obstacle.exterior.coords],
              'hard_obstacle_margin_m': hard_margin_m,
              'stability_and_model_issues': issues,
              'executed_carla_control': False,
              'ready_for_live_control': False,
              'limitations': ['One snapshot cannot certify settled vehicle dynamics',
                              'CARLA collision mesh unverified; uses XY bounding-box proxy',
                              '2.7m wheelbase and rear-axle offset remain assumptions',
                              'Uncalibrated nonzero steering is rejected',
                              'No control actuation/feedback/tire/engine model',
                              'Only integration-sampled collision checks, not continuous guarantees',
                              'Beam-pruned lexicographic proxy ranking is NOT the original Rulebook']}
    # We distinguish physical settling from the collision mesh uncertainty:
    # unverified mesh does NOT block offline bbox-proxy search, but does block
    # treating it as live-controllable or physical collision certified.
    # State update: assign the computed value to unstable for use by later logic.
    unstable = [i for i in issues if 'vertically settled' in i or 'cleanup' in i]
    # Branch: if unstable and not allow_unstable_offline is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if unstable and not allow_unstable_offline:
        # Subroutine or side-effect step: evaluate result.update(status='blocked_unstable_observation', explanation='Use a physically sett... to advance processing or update external state.
        result.update(status='blocked_unstable_observation',
                      explanation='Use a physically settled observation. --allow-unstable-offline enables numerical replay ONLY, never driving.')
        # Return path: finish this subroutine and return result, None to the caller.
        return result, None
    # Branch: if unstable is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if unstable:
        # State update: assign the computed value to the selected value for use by later logic.
        result['offline_unstable_override_used'] = True
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to nodes, terminal, layers, rejections for use by later logic.
        nodes, terminal, layers, rejections = build_observed_motion_tree(route, road, cfg, start, hard_obstacle)
        # State update: assign the computed value to selected for use by later logic.
        selected = {}
        # Loop: iterate over ('safety_first', 'corridor_first'), assigning each item to profile and processing the body once per item.
        for profile in ('safety_first', 'corridor_first'):
            # State update: assign the computed value to path for use by later logic.
            path = m.select_path(nodes, terminal, profile, min_final_s)
            # State update: assign the computed value to dense for use by later logic.
            dense = m.path_samples(path, cfg, profile, route)
            # State update: assign the computed value to diag for use by later logic.
            diag = diagnostics(path, road, hard_obstacle, cfg)
            # Branch: if not (diag['sampled_road_pass'] and diag['sampled_hard_obstacle_pass']) is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if not (diag['sampled_road_pass'] and diag['sampled_hard_obstacle_pass']):
                # Failure path: raise AssertionError('Selected trajectory failed sampled geometry validation') to signal that the operation could not complete or an invalid state was detected.
                raise AssertionError('Selected trajectory failed sampled geometry validation')
            # State update: assign the computed value to the selected value for use by later logic.
            selected[profile] = {'path': path, 'dense': dense, 'diagnostic': diag}
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (ValueError, RuntimeError) as exc:
        # Subroutine or side-effect step: evaluate result.update(status='offline_planning_failed', explanation=str(exc)) to advance processing or update external state.
        result.update(status='offline_planning_failed', explanation=str(exc))
        # Return path: finish this subroutine and return result, None to the caller.
        return result, None
    # Subroutine or side-effect step: evaluate result.update(status='offline_plan_generated_unstable_input' if unstable else 'offline_... to advance processing or update external state.
    result.update(status='offline_plan_generated_unstable_input' if unstable else 'offline_plan_generated',
                  shared_tree=True, tree_nodes_retained=len(nodes), layers=layers,
                  rejections_by_reason=rejections,
                  profiles={name: {'costs_R9_R5_R4': list(data['path'][-1].costs),
                                   'final_station_m': data['path'][-1].station,
                                   'diagnostic': data['diagnostic'],
                                   'actions': [{'acceleration_mps2': n.action[0],
                                                'steering_rate_deg_s': n.action[1]}
                                               for n in data['path'][1:]]}
                            for name, data in selected.items()},
                  divergence=m.compare_paths(selected['safety_first']['dense'],
                                             selected['corridor_first']['dense']))
    # Return path: finish this subroutine and return result, selected to the caller.
    return result, selected


# Function main: execute this subroutine with argv; its body validates inputs, performs the milestone operation, and reports or returns the result.
def main(argv=None):
    # State update: assign the computed value to p for use by later logic.
    p = argparse.ArgumentParser(description=__doc__)
    # Subroutine or side-effect step: evaluate p.add_argument('--observation', type=Path, default=DEFAULT_OBSERVATION) to advance processing or update external state.
    p.add_argument('--observation', type=Path, default=DEFAULT_OBSERVATION)
    # Subroutine or side-effect step: evaluate p.add_argument('--summary', type=Path, default=DEFAULT_SUMMARY) to advance processing or update external state.
    p.add_argument('--summary', type=Path, default=DEFAULT_SUMMARY)
    # Subroutine or side-effect step: evaluate p.add_argument('--route', type=Path, default=m.DEFAULT_ROUTE) to advance processing or update external state.
    p.add_argument('--route', type=Path, default=m.DEFAULT_ROUTE)
    # Subroutine or side-effect step: evaluate p.add_argument('--map', type=Path, default=m.DEFAULT_MAP) to advance processing or update external state.
    p.add_argument('--map', type=Path, default=m.DEFAULT_MAP)
    # Subroutine or side-effect step: evaluate p.add_argument('--out', type=Path, default=DEFAULT_OUT) to advance processing or update external state.
    p.add_argument('--out', type=Path, default=DEFAULT_OUT)
    # Subroutine or side-effect step: evaluate p.add_argument('--min-progress-m', type=float, default=5.0) to advance processing or update external state.
    p.add_argument('--min-progress-m', type=float, default=5.0)
    # Subroutine or side-effect step: evaluate p.add_argument('--hard-margin-m', type=float, default=.10) to advance processing or update external state.
    p.add_argument('--hard-margin-m', type=float, default=.10)
    # Subroutine or side-effect step: evaluate p.add_argument('--horizon-steps', type=int) to advance processing or update external state.
    p.add_argument('--horizon-steps', type=int)
    # Subroutine or side-effect step: evaluate p.add_argument('--beam-width', type=int) to advance processing or update external state.
    p.add_argument('--beam-width', type=int)
    # Subroutine or side-effect step: evaluate p.add_argument('--allow-unstable-offline', action='store_true', help='ONLY for mathemat... to advance processing or update external state.
    p.add_argument('--allow-unstable-offline', action='store_true',
                   help='ONLY for mathematical replay of falling spawn; does NOT make state physically valid')
    # State update: assign the computed value to a for use by later logic.
    a = p.parse_args(argv)
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # Branch: if a.out.joinpath('report.json').exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if a.out.joinpath('report.json').exists():
            # Failure path: raise ValueError('Output report already exists; choose a new --out folder to preserve earlier... to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Output report already exists; choose a new --out folder to preserve earlier results')
        # State update: assign the computed value to observation for use by later logic.
        observation = json.loads(a.observation.read_text(encoding='utf-8'))
        # State update: assign the computed value to summary for use by later logic.
        summary = json.loads(a.summary.read_text(encoding='utf-8'))
        # Subroutine or side-effect step: evaluate check_provenance(summary, a.route, a.map) to advance processing or update external state.
        check_provenance(summary, a.route, a.map)
        # Subroutine or side-effect step: evaluate verify_observation_scenario(observation, summary) to advance processing or update external state.
        verify_observation_scenario(observation, summary)
        # State update: assign the computed value to route for use by later logic.
        route = read_route_csv(a.route)
        # State update: assign the computed value to road, lanelet_count for use by later logic.
        road, lanelet_count = load_town01_road(a.map, m.VALIDATION_LANELETS)
        # State update: assign the computed value to report, selected for use by later logic.
        report, selected = run_offline(observation, summary, route, road,
                                      min_progress_m=a.min_progress_m,
                                      hard_margin_m=a.hard_margin_m,
                                      horizon_steps=a.horizon_steps,
                                      beam_width=a.beam_width,
                                      allow_unstable_offline=a.allow_unstable_offline)
        # State update: assign the computed value to the selected value for use by later logic.
        report['source_provenance'] = {'observation_sha256': sha256(a.observation),
                                       'summary_sha256': sha256(a.summary),
                                       'route_sha256': sha256(a.route),
                                       'map_sha256': sha256(a.map),
                                       'validation_lanelet_count': lanelet_count}
        # Subroutine or side-effect step: evaluate a.out.mkdir(parents=True, exist_ok=True) to advance processing or update external state.
        a.out.mkdir(parents=True, exist_ok=True)
        # Subroutine or side-effect step: evaluate (a.out/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', en... to advance processing or update external state.
        (a.out/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
        # Branch: if selected is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if selected:
            # Loop: iterate over selected.items(), assigning each item to name, entry and processing the body once per item.
            for name, entry in selected.items():
                # Subroutine or side-effect step: evaluate m.save_csv(a.out / (name + '_observed_samples.csv'), entry['dense']) to advance processing or update external state.
                m.save_csv(a.out / (name + '_observed_samples.csv'), entry['dense'])
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-2:', report['status']) to advance processing or update external state.
        print('MILESTONE 6B-2:', report['status'])
        # Subroutine or side-effect step: evaluate print('Observed forward speed (raw):', report['raw_observed_forward_speed_mps'], 'm/s') to advance processing or update external state.
        print('Observed forward speed (raw):', report['raw_observed_forward_speed_mps'], 'm/s')
        # Subroutine or side-effect step: evaluate print('Planner initial forward speed:', report['start_state']['v'], 'm/s') to advance processing or update external state.
        print('Planner initial forward speed:', report['start_state']['v'], 'm/s')
        # Subroutine or side-effect step: evaluate print('Stationary negative-speed normalization:', report['stationary_negative_speed_nor... to advance processing or update external state.
        print('Stationary negative-speed normalization:',
              report['stationary_negative_speed_normalized_to_zero'])
        # Subroutine or side-effect step: evaluate print('Ego geometry (length,width):', report['measured_ego_bbox_length_width_m']) to advance processing or update external state.
        print('Ego geometry (length,width):', report['measured_ego_bbox_length_width_m'])
        # Subroutine or side-effect step: evaluate print('Issues:', report['stability_and_model_issues']) to advance processing or update external state.
        print('Issues:', report['stability_and_model_issues'])
        # Subroutine or side-effect step: evaluate print('No CARLA control applied. Output:', a.out/'report.json') to advance processing or update external state.
        print('No CARLA control applied. Output:', a.out/'report.json')
        # Return path: finish this subroutine and return 0 if selected else 3 to the caller.
        return 0 if selected else 3
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-2 FAILED SAFE:', exc) to advance processing or update external state.
        print('MILESTONE 6B-2 FAILED SAFE:', exc)
        # Return path: finish this subroutine and return 2 to the caller.
        return 2


# Branch: if __name__ == '__main__' is true, execute this block; otherwise continue with the matching fallback/alternate path.
if __name__ == '__main__':
    # Failure path: raise SystemExit(main()) to signal that the operation could not complete or an invalid state was detected.
    raise SystemExit(main())
