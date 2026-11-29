"""Milestone 6B-2S: passively capture a settled Town01 ego + stationary cone.

No motion commands, no world.tick, no synchronous-mode setting changes.
This add-on intentionally leaves Milestones 6B-1 and 6B-2 unchanged.
A stable snapshot is only an OFFLINE observation, not permission for control.
"""
# Import: load annotations for the services and helpers used below.
from __future__ import annotations

# Import: load argparse for the services and helpers used below.
import argparse
# Import: load dataclass, asdict for the services and helpers used below.
from dataclasses import dataclass, asdict
# Import: load json for the services and helpers used below.
import json
# Import: load math for the services and helpers used below.
import math
# Import: load Path for the services and helpers used below.
from pathlib import Path 

# Import: load carla_observe_m6b1 for the services and helpers used below.
import carla_observe_m6b1 as old

# State update: assign the computed value to HERE for use by later logic.
# Module constant/state binding: define HERE here so the module and its callers share this configuration or initial value.
HERE = Path(__file__).resolve().parent
# State update: assign the computed value to DEFAULT_OUT for use by later logic.
# Module constant/state binding: define DEFAULT_OUT here so the module and its callers share this configuration or initial value.
DEFAULT_OUT = HERE / 'output/carla_observation_6b2_stable/trial_001'


# Function finite: execute this subroutine with name, value; its body validates inputs, performs the milestone operation, and reports or returns the result.
def finite(name, value):
    # Return path: finish this subroutine and return old.finite(name, value) to the caller.
    return old.finite(name, value)


# Function angle_difference_degrees: execute this subroutine with a, b; its body validates inputs, performs the milestone operation, and reports or returns the result.
def angle_difference_degrees(a, b):
    # Return path: finish this subroutine and return abs(math.degrees(old.wrap(math.radians(a - b)))) to the caller.
    return abs(math.degrees(old.wrap(math.radians(a - b))))


@dataclass(frozen=True)
# Class StabilityCriteria: group the related state and behavior documented by its methods.
class StabilityCriteria:
    # Typed state update: establish min_warmup_sim_s with the declared type and a value when one is provided.
    min_warmup_sim_s: float = 0.60  # relative to first paired observation, not spawn instant
    # Typed state update: establish steady_dwell_sim_s with the declared type and a value when one is provided.
    steady_dwell_sim_s: float = 0.45
    # Typed state update: establish min_steady_samples with the declared type and a value when one is provided.
    min_steady_samples: int = 8
    # Typed state update: establish max_ego_horizontal_speed_mps with the declared type and a value when one is provided.
    max_ego_horizontal_speed_mps: float = 0.05
    # Typed state update: establish max_ego_vertical_speed_mps with the declared type and a value when one is provided.
    max_ego_vertical_speed_mps: float = 0.05
    # Typed state update: establish max_prop_speed_mps with the declared type and a value when one is provided.
    max_prop_speed_mps: float = 0.02
    # Typed state update: establish max_ego_position_drift_m with the declared type and a value when one is provided.
    max_ego_position_drift_m: float = 0.05
    # Typed state update: establish max_prop_position_drift_m with the declared type and a value when one is provided.
    max_prop_position_drift_m: float = 0.02
    # Typed state update: establish max_rotation_drift_deg with the declared type and a value when one is provided.
    max_rotation_drift_deg: float = 1.0


# Function validate_criteria: execute this subroutine with c; its body validates inputs, performs the milestone operation, and reports or returns the result.
def validate_criteria(c):
    # Loop: iterate over asdict(c).items(), assigning each item to key, value and processing the body once per item.
    for key, value in asdict(c).items():
        # Branch: if key == 'min_steady_samples' is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if key == 'min_steady_samples':
            # Branch: if not isinstance(value, int) or value < 2 is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if not isinstance(value, int) or value < 2:
                # Failure path: raise ValueError('min_steady_samples must be >=2') to signal that the operation could not complete or an invalid state was detected.
                raise ValueError('min_steady_samples must be >=2')
        # Branch: if not math.isfinite(value) or value <= 0 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        # Alternate branch: test this additional condition only if preceding branches did not match.
        elif not math.isfinite(value) or value <= 0:
            # Failure path: raise ValueError(key + ' must be positive and finite') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError(key + ' must be positive and finite')
    # Return path: finish this subroutine and return c to the caller.
    return c


# Function _actor_measurement: execute this subroutine with actor_snapshot; its body validates inputs, performs the milestone operation, and reports or returns the result.
def _actor_measurement(actor_snapshot):
    """Read pose and velocity only from an ActorSnapshot (published frame)."""
    # State update: assign the computed value to pose for use by later logic.
    pose = actor_snapshot.get_transform()
    # State update: assign the computed value to vel for use by later logic.
    vel = actor_snapshot.get_velocity()
    # Return path: finish this subroutine and return { 'xyz': tuple(finite('pose', x) for x in (pose.location.x, pose.location.y, pose.locat... to the caller.
    return {
        'xyz': tuple(finite('pose', x) for x in
                     (pose.location.x, pose.location.y, pose.location.z)),
        'rpy_deg': tuple(finite('rotation', x) for x in
                         (pose.rotation.roll, pose.rotation.pitch, pose.rotation.yaw)),
        'vxyz': tuple(finite('velocity', x) for x in (vel.x, vel.y, vel.z)),
    }


# Function extract_pair: execute this subroutine with snapshot, ego_id, obstacle_id; its body validates inputs, performs the milestone operation, and reports or returns the result.
def extract_pair(snapshot, ego_id, obstacle_id):
    # State update: assign the computed value to es for use by later logic.
    es = snapshot.find(ego_id)
    # State update: assign the computed value to os for use by later logic.
    os = snapshot.find(obstacle_id)
    # Branch: if es is None or os is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if es is None or os is None:
        # Return path: finish this subroutine and return None to the caller.
        return None
    # Return path: finish this subroutine and return { 'frame': int(snapshot.frame), 'time_s': finite('snapshot elapsed seconds', snapshot.t... to the caller.
    return {
        'frame': int(snapshot.frame),
        'time_s': finite('snapshot elapsed seconds', snapshot.timestamp.elapsed_seconds),
        'ego': _actor_measurement(es),
        'obstacle': _actor_measurement(os),
    }


# Function distance_xyz: execute this subroutine with a, b; its body validates inputs, performs the milestone operation, and reports or returns the result.
def distance_xyz(a, b):
    # Return path: finish this subroutine and return math.sqrt(sum((x - y)**2 for x, y in zip(a, b))) to the caller.
    return math.sqrt(sum((x - y)**2 for x, y in zip(a, b)))


# Function rotation_drift: execute this subroutine with a, b; its body validates inputs, performs the milestone operation, and reports or returns the result.
def rotation_drift(a, b):
    # Return path: finish this subroutine and return max(angle_difference_degrees(x, y) for x, y in zip(a, b)) to the caller.
    return max(angle_difference_degrees(x, y) for x, y in zip(a, b))


# Class PassiveStabilityGate: group the related state and behavior documented by its methods.
class PassiveStabilityGate:
    """Pure-data condition evaluator; it does not drive actors or own the CARLA world."""
    # Function __init__: execute this subroutine with self, criteria; its body validates inputs, performs the milestone operation, and reports or returns the result.
    def __init__(self, criteria=None):
        # State update: assign the computed value to the selected value for use by later logic.
        self.criteria = validate_criteria(criteria or StabilityCriteria())
        # State update: assign the computed value to the selected value for use by later logic.
        self.first_time_s = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.last_time_s = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.last_frame = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.frames_seen = 0
        # State update: assign the computed value to the selected value for use by later logic.
        self.missing_actor_frames = 0
        # State update: assign the computed value to the selected value for use by later logic.
        self.consecutive_stable = 0
        # State update: assign the computed value to the selected value for use by later logic.
        self.stable_begin_s = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.ego_anchor = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.obstacle_anchor = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.latest_metrics = {}

    # Function _reset_stable: execute this subroutine with self; its body validates inputs, performs the milestone operation, and reports or returns the result.
    def _reset_stable(self):
        # State update: assign the computed value to the selected value for use by later logic.
        self.consecutive_stable = 0
        # State update: assign the computed value to the selected value for use by later logic.
        self.stable_begin_s = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.ego_anchor = None
        # State update: assign the computed value to the selected value for use by later logic.
        self.obstacle_anchor = None

    # Function record_missing: execute this subroutine with self, frame; its body validates inputs, performs the milestone operation, and reports or returns the result.
    def record_missing(self, frame):
        # State update: assign the computed value to frame for use by later logic.
        frame = int(frame)
        # Branch: if self.last_frame is not None and frame <= self.last_frame is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if self.last_frame is not None and frame <= self.last_frame:
            # Failure path: raise RuntimeError('CARLA snapshots are not strictly increasing') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('CARLA snapshots are not strictly increasing')
        # State update: assign the computed value to the selected value for use by later logic.
        self.last_frame = frame
        # State update: apply the in-place operation to the selected value, preserving the variable for subsequent calculations.
        self.frames_seen += 1
        # State update: apply the in-place operation to the selected value, preserving the variable for subsequent calculations.
        self.missing_actor_frames += 1
        # Subroutine or side-effect step: evaluate self._reset_stable() to advance processing or update external state.
        self._reset_stable()

    # Function update: execute this subroutine with self, pair; its body validates inputs, performs the milestone operation, and reports or returns the result.
    def update(self, pair):
        """Checks whether the car has settled sufficiently after spawning"""
        # State update: assign the computed value to c for use by later logic.
        c = self.criteria
        # State update: assign the computed value to t for use by later logic.
        t = finite('pair.time_s', pair['time_s'])
        # State update: assign the computed value to f for use by later logic.
        f = int(pair['frame'])
        # Branch: if self.last_frame is not None and f <= self.last_frame is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if self.last_frame is not None and f <= self.last_frame:
            # Failure path: raise RuntimeError('CARLA snapshots are not strictly increasing') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('CARLA snapshots are not strictly increasing')
        # Branch: if self.last_time_s is not None and t <= self.last_time_s is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if self.last_time_s is not None and t <= self.last_time_s:
            # Failure path: raise RuntimeError('CARLA simulation timestamps are not increasing') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('CARLA simulation timestamps are not increasing')
        # State update: apply the in-place operation to the selected value, preserving the variable for subsequent calculations.
        self.frames_seen += 1
        # State update: assign the computed value to the selected value for use by later logic.
        self.last_frame = f
        # State update: assign the computed value to the selected value for use by later logic.
        self.last_time_s = t
        # Branch: if self.first_time_s is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if self.first_time_s is None:
            # State update: assign the computed value to the selected value for use by later logic.
            self.first_time_s = t
        # State update: assign the computed value to age for use by later logic.
        age = t - self.first_time_s
        # State update: assign the computed value to ego, prop for use by later logic.
        ego, prop = pair['ego'], pair['obstacle']
        # State update: assign the computed value to vx, vy, vz for use by later logic.
        vx, vy, vz = ego['vxyz']
        # State update: assign the computed value to prop_speed for use by later logic.
        prop_speed = math.sqrt(sum(v*v for v in prop['vxyz']))
        # State update: assign the computed value to horiz for use by later logic.
        horiz = math.hypot(vx, vy)
        # State update: assign the computed value to speed_ok for use by later logic.
        speed_ok = horiz <= c.max_ego_horizontal_speed_mps and abs(vz) <= c.max_ego_vertical_speed_mps
        # State update: assign the computed value to prop_ok for use by later logic.
        prop_ok = prop_speed <= c.max_prop_speed_mps
        # State update: assign the computed value to warm for use by later logic.
        warm = age >= c.min_warmup_sim_s
        # State update: assign the computed value to ego_drift, prop_drift, rotation for use by later logic.
        ego_drift = prop_drift = rotation = 0.0
        # Branch: if self.ego_anchor is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if self.ego_anchor is not None:
            # State update: assign the computed value to ego_drift for use by later logic.
            ego_drift = distance_xyz(ego['xyz'], self.ego_anchor['xyz'])
            # State update: assign the computed value to prop_drift for use by later logic.
            prop_drift = distance_xyz(prop['xyz'], self.obstacle_anchor['xyz'])
            # State update: assign the computed value to rotation for use by later logic.
            rotation = max(rotation_drift(ego['rpy_deg'], self.ego_anchor['rpy_deg']),
                           rotation_drift(prop['rpy_deg'], self.obstacle_anchor['rpy_deg']))
        # State update: assign the computed value to still for use by later logic.
        still = (warm and speed_ok and prop_ok and
                 ego_drift <= c.max_ego_position_drift_m and
                 prop_drift <= c.max_prop_position_drift_m and
                 rotation <= c.max_rotation_drift_deg)
        # Branch: if still is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if still:
            # Branch: if self.stable_begin_s is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if self.stable_begin_s is None:
                # State update: assign the computed value to the selected value for use by later logic.
                self.stable_begin_s = t
                # State update: assign the computed value to the selected value for use by later logic.
                self.ego_anchor = ego
                # State update: assign the computed value to the selected value for use by later logic.
                self.obstacle_anchor = prop
            # State update: apply the in-place operation to the selected value, preserving the variable for subsequent calculations.
            self.consecutive_stable += 1
        # Fallback branch: execute this block when none of the preceding branch conditions selected a path.
        else:
            # Subroutine or side-effect step: evaluate self._reset_stable() to advance processing or update external state.
            self._reset_stable()
        # State update: assign the computed value to dwell for use by later logic.
        dwell = 0. if self.stable_begin_s is None else t - self.stable_begin_s
        # State update: assign the computed value to accepted for use by later logic.
        accepted = (self.consecutive_stable >= c.min_steady_samples and
                    dwell >= c.steady_dwell_sim_s)
        # State update: assign the computed value to the selected value for use by later logic.
        self.latest_metrics = {
            'since_first_paired_frame_sim_s': age,
            'steady_dwell_sim_s': dwell,
            'steady_samples': self.consecutive_stable,
            'ego_horizontal_speed_mps': horiz,
            'ego_vertical_speed_mps': vz,
            'obstacle_3d_speed_mps': prop_speed,
            'ego_anchor_position_drift_m': ego_drift,
            'obstacle_anchor_position_drift_m': prop_drift,
            'max_anchor_rotation_drift_deg': rotation,
            'warmup_complete': warm,
            'instantaneous_speed_checks_passed': speed_ok and prop_ok,
            'accepted': accepted,
        }
        # Return path: finish this subroutine and return accepted to the caller.
        return accepted

    # Function summary: execute this subroutine with self; its body validates inputs, performs the milestone operation, and reports or returns the result.
    def summary(self):
        # Return path: finish this subroutine and return {'criteria': asdict(self.criteria), 'frames_seen': self.frames_seen, 'missing_actor_fra... to the caller.
        return {'criteria': asdict(self.criteria),
                'frames_seen': self.frames_seen,
                'missing_actor_frames': self.missing_actor_frames,
                'last_frame': self.last_frame,
                'first_paired_time_s': self.first_time_s,
                'last_time_s': self.last_time_s,
                'latest': self.latest_metrics,
                'certifies_ground_contact': False,
                'certifies_collision_mesh': False,
                'certifies_control_readiness': False}


# Function cone_origin_from_local_bbox: execute this subroutine with target_x, target_y, projected_waypoint_z, bbox; its body validates inputs, performs the milestone operation, and reports or returns the result.
def cone_origin_from_local_bbox(target_x, target_y, projected_waypoint_z,
                                bbox, *, clearance_m=0.02):
    """Place yaw-zero cone using actor-LOCAL bbox center/extents only.

    This intentionally avoids unpublished/stale post-spawn world transforms.
    The local bounding-box bottom is bbox.location.z - bbox.extent.z.
    Ground contact with off-road terrain is *not* established here.
    """
    # State update: assign the computed value to coords for use by later logic.
    coords = {
        'target_x': target_x, 'target_y': target_y,
        'projected_waypoint_z': projected_waypoint_z, 'clearance_m': clearance_m,
        'local_x': bbox.location.x, 'local_y': bbox.location.y,
        'local_z': bbox.location.z,
        'extent_x': bbox.extent.x, 'extent_y': bbox.extent.y,
        'extent_z': bbox.extent.z,
    }
    # State update: assign the computed value to v for use by later logic.
    v = {name: finite(name, value) for name, value in coords.items()}
    # Branch: if min(v[k] for k in ('extent_x', 'extent_y', 'extent_z')) <= 0 or max(v[k] for k in ('ext... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if (min(v[k] for k in ('extent_x', 'extent_y', 'extent_z')) <= 0 or
        max(v[k] for k in ('extent_x', 'extent_y', 'extent_z')) > 1.0 or
        max(abs(v[k]) for k in ('local_x', 'local_y', 'local_z')) > 1.0):
        # Failure path: raise RuntimeError('Cone bounding box is not plausible actor-local geometry; ' 'refusing to g... to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Cone bounding box is not plausible actor-local geometry; '
                           'refusing to guess a placement transform')
    # State update: assign the computed value to origin for use by later logic.
    origin = (v['target_x'] - v['local_x'],
              v['target_y'] - v['local_y'],
              v['projected_waypoint_z'] + v['clearance_m']
              - (v['local_z'] - v['extent_z']))
    # Return path: finish this subroutine and return origin, { 'strategy': 'actor_local_bbox_direct_target_no_spawn_world_measurement', 'req... to the caller.
    return origin, {
        'strategy': 'actor_local_bbox_direct_target_no_spawn_world_measurement',
        'requested_obstacle_center_carla_xy_m': [v['target_x'], v['target_y']],
        'target_origin_carla_xyz_m': list(origin),
        'bbox_local_center_xyz_m': [v['local_x'], v['local_y'], v['local_z']],
        'bbox_local_half_extents_xyz_m': [v['extent_x'], v['extent_y'], v['extent_z']],
        'projected_driving_waypoint_z_m': v['projected_waypoint_z'],
        'requested_bbox_bottom_z_m': v['projected_waypoint_z'] + v['clearance_m'],
        'ground_contact_verified': False,
    }


# Function wait_for_settled_pair: execute this subroutine with world, ego, prop, criteria; its body validates inputs, performs the milestone operation, and reports or returns the result.
def wait_for_settled_pair(world, ego, prop, criteria, *, timeout_s=8.0,
                          max_frames=2500, max_elapsed_sim_s=8.0):
    # State update: assign the computed value to gate for use by later logic.
    gate = PassiveStabilityGate(criteria)
    # State update: assign the computed value to last_snap for use by later logic.
    last_snap = None
    # Loop: iterate over range(max_frames), assigning each item to _ and processing the body once per item.
    for _ in range(max_frames):
        # State update: assign the computed value to snap for use by later logic.
        snap = world.wait_for_tick(timeout_s)  # passive in ALREADY asynchronous world
        # Branch: if snap is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if snap is None:
            # Failure path: raise RuntimeError('Timed out waiting for a CARLA world snapshot') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Timed out waiting for a CARLA world snapshot')
        # State update: assign the computed value to last_snap for use by later logic.
        last_snap = snap
        # State update: assign the computed value to pair for use by later logic.
        pair = extract_pair(snap, ego.id, prop.id)
        # Branch: if pair is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if pair is None:
            # Subroutine or side-effect step: evaluate gate.record_missing(snap.frame) to advance processing or update external state.
            gate.record_missing(snap.frame)
            continue
        # Branch: if gate.update(pair) is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if gate.update(pair):
            # Return path: finish this subroutine and return snap, gate.summary(), True to the caller.
            return snap, gate.summary(), True
        # Branch: if gate.first_time_s is not None and pair['time_s'] - gate.first_time_s >= max_elapsed_sim_s is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if gate.first_time_s is not None and pair['time_s'] - gate.first_time_s >= max_elapsed_sim_s:
            break
    # Return path: finish this subroutine and return last_snap, gate.summary(), False to the caller.
    return last_snap, gate.summary(), False


# Function spawn_and_capture: execute this subroutine with args, ctx, carla, world, wp, server, blueprints; its body validates inputs, performs the milestone operation, and reports or returns the result.
def spawn_and_capture(args, ctx, carla, world, wp, server, blueprints):
    """Spawn only two owned actors; destroy them even on observation failure.

        Captures the stable vehicle/obstacle configuration used by later experiments
    """
    # Branch: if not args.confirm_spawn or server['world_synchronous'] or server['existing_vehicle_count'] is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not args.confirm_spawn or server['world_synchronous'] or server['existing_vehicle_count']:
        # Failure path: raise RuntimeError('Requires --confirm-spawn and an isolated asynchronous vehicle-free Town01') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Requires --confirm-spawn and an isolated asynchronous vehicle-free Town01')
    # State update: assign the computed value to ego_bp, obstacle_bp for use by later logic.
    ego_bp, obstacle_bp = blueprints
    # Branch: if not ego_bp.id.startswith('vehicle.') or not obstacle_bp.id.startswith('static.prop.') is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not ego_bp.id.startswith('vehicle.') or not obstacle_bp.id.startswith('static.prop.'):
        # Failure path: raise RuntimeError('Unexpected ego/obstacle blueprint types') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Unexpected ego/obstacle blueprint types')
    # State update: assign the computed value to cx, cy for use by later logic.
    cx, cy = ctx['plan']['ego_initial_carla_body_center_xy_m']
    # State update: assign the computed value to ox, oy for use by later logic.
    ox, oy = ctx['plan']['obstacle_model']['carla_xy_m']
    # State update: assign the computed value to yaw for use by later logic.
    yaw = ctx['plan']['ego_initial_carla_yaw_deg']
    # State update: assign the computed value to ego, prop for use by later logic.
    ego = prop = None
    # State update: assign the computed value to observation for use by later logic.
    observation = None
    # State update: assign the computed value to stability for use by later logic.
    stability = None
    # State update: assign the computed value to gate_passed for use by later logic.
    gate_passed = False
    # State update: assign the computed value to stability_gate_accepted for use by later logic.
    stability_gate_accepted = False
    # State update: assign the computed value to post_settle_diagnostics for use by later logic.
    post_settle_diagnostics = None
    # State update: assign the computed value to failure for use by later logic.
    failure = None
    # State update: assign the computed value to cleanup for use by later logic.
    cleanup = {}
    # State update: assign the computed value to waypoint_z for use by later logic.
    waypoint_z = None
    # State update: assign the computed value to cone_geometry for use by later logic.
    cone_geometry = None
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to ego for use by later logic.
        ego = world.try_spawn_actor(ego_bp, carla.Transform(
            carla.Location(cx, cy, wp.transform.location.z + args.ego_z_offset),
            carla.Rotation(yaw=yaw)))
        # Branch: if ego is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if ego is None:
            # Failure path: raise RuntimeError('Could not spawn temporary ego') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Could not spawn temporary ego')
        # State update: assign the computed value to origin_x, origin_y for use by later logic.
        origin_x, origin_y = old.actor_origin_for_body_center(cx, cy, yaw, ego.bounding_box.location)
        # Subroutine or side-effect step: evaluate ego.set_transform(carla.Transform( carla.Location(origin_x, origin_y, wp.transform.loca... to advance processing or update external state.
        ego.set_transform(carla.Transform(
            carla.Location(origin_x, origin_y, wp.transform.location.z + args.ego_z_offset),
            carla.Rotation(yaw=yaw)))
        # State update: assign the computed value to obs_wp for use by later logic.
        obs_wp = world.get_map().get_waypoint(
            carla.Location(ox, oy, 0), project_to_road=True, lane_type=carla.LaneType.Driving)
        # Branch: if obs_wp is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if obs_wp is None:
            # Failure path: raise RuntimeError('Could not project cone to nearby driving waypoint') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Could not project cone to nearby driving waypoint')
        # State update: assign the computed value to waypoint_z for use by later logic.
        waypoint_z = float(obs_wp.transform.location.z)
        # State update: assign the computed value to prop for use by later logic.
        prop = world.try_spawn_actor(obstacle_bp, carla.Transform(
            carla.Location(ox, oy, waypoint_z + 3.0), carla.Rotation(yaw=0)))
        # Branch: if prop is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if prop is None:
            # Failure path: raise RuntimeError('Could not spawn temporary cone') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Could not spawn temporary cone')
        # Compute the target ACTOR origin from its actor-local bbox only.
        # Do not use get_world_vertices(get_transform()) immediately after spawn:
        # an asynchronous server may not yet have published the prop's transform,
        # and subtracting a stale world center can inadvertently double XY.
        # State update: assign the computed value to cone_origin, cone_geometry for use by later logic.
        cone_origin, cone_geometry = cone_origin_from_local_bbox(
            ox, oy, waypoint_z, prop.bounding_box)
        # Subroutine or side-effect step: evaluate prop.set_transform(carla.Transform( carla.Location(*cone_origin), carla.Rotation(yaw=0))) to advance processing or update external state.
        prop.set_transform(carla.Transform(
            carla.Location(*cone_origin), carla.Rotation(yaw=0)))
        # State update: assign the computed value to snap, stability, gate_passed for use by later logic.
        snap, stability, gate_passed = wait_for_settled_pair(
            world, ego, prop, StabilityCriteria(
                min_warmup_sim_s=args.warmup_s,
                steady_dwell_sim_s=args.dwell_s,
                min_steady_samples=args.min_samples),
            timeout_s=args.timeout, max_frames=args.max_frames,
            max_elapsed_sim_s=args.max_sim_seconds)
        # State update: assign the computed value to stability_gate_accepted for use by later logic.
        stability_gate_accepted = gate_passed
        # Branch: if gate_passed is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if gate_passed:
            # State update: assign the computed value to observation for use by later logic.
            observation = old.build_observation(snap, ego, prop, carla, ctx)
            # State update: assign the computed value to required_checks for use by later logic.
            required_checks = (
                'ego_pose_matches_nominal_start',
                'obstacle_center_matches_offline_location',
                'ego_within_route_offset_bound',
                'ego_within_route_heading_bound',
                'initial_wheel_steering_near_zero',
                'small_lateral_velocity',
            )
            # State update: assign the computed value to observed_checks for use by later logic.
            observed_checks = {key: bool(observation['checks'][key]) for key in required_checks}
            # State update: assign the computed value to failed_checks for use by later logic.
            failed_checks = [key for key, passed in observed_checks.items() if not passed]
            # State update: assign the computed value to errors for use by later logic.
            errors = observation['errors_vs_offline']
            # State update: assign the computed value to ego_data for use by later logic.
            ego_data = observation['ego']
            # State update: assign the computed value to route_data for use by later logic.
            route_data = observation['ego_route_projection']
            # State update: assign the computed value to post_settle_diagnostics for use by later logic.
            post_settle_diagnostics = {
                'checks': observed_checks,
                'failed_checks': failed_checks,
                'snapshot_frame': observation['snapshot']['frame'],
                'ego_body_center_cr_xy_m': ego_data['body_center_cr_xy_m'],
                'expected_ego_body_center_cr_xy_m': ctx['plan']['ego_initial_commonroad_body_center_xy_m'],
                'ego_body_center_position_error_m': errors['ego_body_center_position_m'],
                'ego_heading_error_deg': errors['ego_heading_deg'],
                'ego_route_station_m': route_data['station_m'],
                'ego_route_offset_m': route_data['signed_lateral_offset_m'],
                'ego_route_heading_error_deg': abs(math.degrees(old.wrap(
                    ego_data['yaw_cr_rad'] - route_data['tangent_yaw_cr_rad']))),
                'ego_front_wheel_physics_angles_carla_deg': ego_data['front_wheel_physics_angles_carla_deg'],
                'ego_lateral_speed_mps': ego_data['lateral_speed_mps'],
                'obstacle_center_cr_xy_m': observation['obstacle']['center_cr_xy_m'],
                'expected_obstacle_center_cr_xy_m': ctx['plan']['obstacle_model']['commonroad_xy_m'],
                'obstacle_center_position_error_m': errors['obstacle_center_position_m'],
                'obstacle_actor_origin_carla_xyz_m': observation['obstacle']['actor_origin_carla_xyz_m'],
                'obstacle_bbox_local_center_xyz_m': observation['obstacle']['bbox']['local_center_xyz_m'],
                'obstacle_bbox_local_half_extents_m': observation['obstacle']['bbox']['local_half_extents_m'],
                'obstacle_observed_bbox_center_carla_xy_m': observation['obstacle']['center_carla_xy_m'],
            }
            # Branch: if failed_checks is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if failed_checks:
                # State update: assign the computed value to gate_passed for use by later logic.
                gate_passed = False
                # State update: assign the computed value to failure for use by later logic.
                failure = 'Post-settle checks failed: ' + ', '.join(failed_checks)
        # Fallback branch: execute this block when none of the preceding branch conditions selected a path.
        else:
            # State update: assign the computed value to failure for use by later logic.
            failure = 'Vehicle/prop did not satisfy stable-frame gate within allotted sampling budget'
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except Exception as exc:
        # State update: assign the computed value to failure for use by later logic.
        failure = str(exc)
    # Cleanup path: always execute this block after the guarded operation to close resources or restore state.
    finally:
        # Loop: iterate over (('obstacle', prop), ('ego', ego)), assigning each item to label, actor and processing the body once per item.
        for label, actor in (('obstacle', prop), ('ego', ego)):
            # Branch: if actor is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if actor is not None:
                # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
                try:
                    # State update: assign the computed value to the selected value for use by later logic.
                    cleanup[label] = {'actor_id': int(actor.id),
                                      'destroy_returned_success': bool(actor.destroy())}
                # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
                except Exception as exc:
                    # State update: assign the computed value to the selected value for use by later logic.
                    cleanup[label] = {'actor_id': int(actor.id),
                                      'destroy_returned_success': False,
                                      'error': str(exc)}
        # Subroutine or side-effect step: evaluate print('TEMPORARY ACTOR CLEANUP:', cleanup) to advance processing or update external state.
        print('TEMPORARY ACTOR CLEANUP:', cleanup)
    # State update: assign the computed value to cleanup_ok for use by later logic.
    cleanup_ok = (len(cleanup) == 2 and
                  all(entry['destroy_returned_success'] for entry in cleanup.values()))
    # Branch: if not cleanup_ok is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not cleanup_ok:
        # State update: assign the computed value to gate_passed for use by later logic.
        gate_passed = False
        # State update: assign the computed value to failure for use by later logic.
        failure = 'Temporary-actor destroy returned failure; inspect IDs before retrying'
    # Branch: if stability is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if stability is None:
        # State update: assign the computed value to stability for use by later logic.
        stability = {'frames_seen': 0}
    # State update: assign the computed value to outcome for use by later logic.
    outcome = {'milestone': '6B-2S',
               'status': ('stable_snapshot_captured' if gate_passed else
                          'post_settle_validation_failed' if post_settle_diagnostics is not None and
                          post_settle_diagnostics['failed_checks'] else 'stability_capture_failed'),
               'stability': stability,
               'stability_gate_accepted': stability_gate_accepted,
               'post_settle_diagnostics': post_settle_diagnostics,
               'cleanup': cleanup,
               'cleanup_ok': cleanup_ok,
               'ground_height_reference': 'nearest projected driving waypoint, NOT off-road terrain',
               'obstacle_projected_waypoint_z_m': waypoint_z,
               'cone_placement': cone_geometry,
               'obstacle_ground_contact_verified': False,
               'control_applied': False,
               'autopilot_enabled': False,
               'client_world_ticks': 0,
               'physics_world_settings_modified': False,
               'live_control_ready': False,
               'failure_reason': failure}
    # Branch: if observation is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if observation is not None:
        # State update: assign the computed value to the selected value for use by later logic.
        outcome['snapshot_frame'] = observation['snapshot']['frame']
        # State update: assign the computed value to the selected value for use by later logic.
        outcome['cone_bbox_bottom_z_m'] = observation['obstacle']['bbox']['bounds_carla_xyz_m']['zmin']
        # State update: assign the computed value to the selected value for use by later logic.
        outcome['cone_bottom_minus_projected_waypoint_z_m'] = (
            outcome['cone_bbox_bottom_z_m'] - waypoint_z)
    # Branch: if gate_passed is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if gate_passed:
        # Subroutine or side-effect step: evaluate observation.update({'server': dict(server, actions_performed='two temporary actors spaw... to advance processing or update external state.
        observation.update({'server': dict(server, actions_performed='two temporary actors spawned and destroyed'),
                            'observation_mode': 'temporary_spawn_passive_snapshot',
                            'stability_capture_mode': 'passive_multi_frame',
                            'stability': stability,
                            'owned_actor_ids': [ego.id, prop.id],
                            'ego_initial_velocity_seeded': False,
                            'client_world_ticks': 0,
                            'cleanup': cleanup,
                            'cleanup_ok': cleanup_ok,
                            'obstacle_ground_contact_verified': False,
                            'ready_for_live_control': False})
    # Return path: finish this subroutine and return outcome, observation if gate_passed else None to the caller.
    return outcome, observation if gate_passed else None


# Function main: execute this subroutine with argv; its body validates inputs, performs the milestone operation, and reports or returns the result.
def main(argv=None):
    # State update: assign the computed value to p for use by later logic.
    p = argparse.ArgumentParser(description=__doc__)
    # Subroutine or side-effect step: evaluate p.add_argument('--capture-stable', action='store_true', required=True, help='Explicitly... to advance processing or update external state.
    p.add_argument('--capture-stable', action='store_true', required=True,
                   help='Explicitly request two temporary actors and passive settling capture')
    # Subroutine or side-effect step: evaluate p.add_argument('--confirm-spawn', action='store_true', required=True) to advance processing or update external state.
    p.add_argument('--confirm-spawn', action='store_true', required=True)
    # Subroutine or side-effect step: evaluate p.add_argument('--summary', type=Path, default=old.DEFAULT_EXPERIMENT/'summary.json') to advance processing or update external state.
    p.add_argument('--summary', type=Path, default=old.DEFAULT_EXPERIMENT/'summary.json')
    # Subroutine or side-effect step: evaluate p.add_argument('--route', type=Path, default=old.DEFAULT_ROUTE) to advance processing or update external state.
    p.add_argument('--route', type=Path, default=old.DEFAULT_ROUTE)
    # Subroutine or side-effect step: evaluate p.add_argument('--safety-csv', type=Path, default=old.DEFAULT_EXPERIMENT/'safety_first_... to advance processing or update external state.
    p.add_argument('--safety-csv', type=Path, default=old.DEFAULT_EXPERIMENT/'safety_first_bicycle_samples.csv')
    # Subroutine or side-effect step: evaluate p.add_argument('--corridor-csv', type=Path, default=old.DEFAULT_EXPERIMENT/'corridor_fi... to advance processing or update external state.
    p.add_argument('--corridor-csv', type=Path, default=old.DEFAULT_EXPERIMENT/'corridor_first_bicycle_samples.csv')
    # Subroutine or side-effect step: evaluate p.add_argument('--out', type=Path, default=DEFAULT_OUT) to advance processing or update external state.
    p.add_argument('--out', type=Path, default=DEFAULT_OUT)
    # Subroutine or side-effect step: evaluate p.add_argument('--ego-blueprint', default=old.DEFAULT_BLUEPRINT_EGO) to advance processing or update external state.
    p.add_argument('--ego-blueprint', default=old.DEFAULT_BLUEPRINT_EGO)
    # Subroutine or side-effect step: evaluate p.add_argument('--obstacle-blueprint', default=old.DEFAULT_BLUEPRINT_PROP) to advance processing or update external state.
    p.add_argument('--obstacle-blueprint', default=old.DEFAULT_BLUEPRINT_PROP)
    # Subroutine or side-effect step: evaluate p.add_argument('--ego-z-offset', type=float, default=0.5) to advance processing or update external state.
    p.add_argument('--ego-z-offset', type=float, default=0.5)
    # Subroutine or side-effect step: evaluate p.add_argument('--host', default='127.0.0.1') to advance processing or update external state.
    p.add_argument('--host', default='127.0.0.1')
    # Subroutine or side-effect step: evaluate p.add_argument('--port', type=int, default=2000) to advance processing or update external state.
    p.add_argument('--port', type=int, default=2000)
    # Subroutine or side-effect step: evaluate p.add_argument('--timeout', type=float, default=8.0) to advance processing or update external state.
    p.add_argument('--timeout', type=float, default=8.0)
    # Subroutine or side-effect step: evaluate p.add_argument('--warmup-s', type=float, default=0.6) to advance processing or update external state.
    p.add_argument('--warmup-s', type=float, default=0.6)
    # Subroutine or side-effect step: evaluate p.add_argument('--dwell-s', type=float, default=0.45) to advance processing or update external state.
    p.add_argument('--dwell-s', type=float, default=0.45)
    # Subroutine or side-effect step: evaluate p.add_argument('--min-samples', type=int, default=8) to advance processing or update external state.
    p.add_argument('--min-samples', type=int, default=8)
    # Subroutine or side-effect step: evaluate p.add_argument('--max-sim-seconds', type=float, default=8.0) to advance processing or update external state.
    p.add_argument('--max-sim-seconds', type=float, default=8.0)
    # Subroutine or side-effect step: evaluate p.add_argument('--max-frames', type=int, default=2500) to advance processing or update external state.
    p.add_argument('--max-frames', type=int, default=2500)
    # State update: assign the computed value to a for use by later logic.
    a = p.parse_args(argv)
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # Branch: if not (a.capture_stable and a.confirm_spawn) is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not (a.capture_stable and a.confirm_spawn):
            # Failure path: raise ValueError('Both --capture-stable and --confirm-spawn are required') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Both --capture-stable and --confirm-spawn are required')
        # Branch: if any(not math.isfinite(v) or v <= 0 for v in (a.timeout, a.warmup_s, a.dwell_s, a.max_si... is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if any(not math.isfinite(v) or v <= 0 for v in
               (a.timeout, a.warmup_s, a.dwell_s, a.max_sim_seconds)):
            # Failure path: raise ValueError('Invalid timing values') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Invalid timing values')
        # Branch: if a.warmup_s + a.dwell_s >= a.max_sim_seconds is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if a.warmup_s + a.dwell_s >= a.max_sim_seconds:
            # Failure path: raise ValueError('Sampling duration too short for warmup + dwell') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Sampling duration too short for warmup + dwell')
        # Branch: if not (0 <= a.ego_z_offset <= 1.5) or a.min_samples < 2 or a.max_frames < 2 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not (0 <= a.ego_z_offset <= 1.5) or a.min_samples < 2 or a.max_frames < 2:
            # Failure path: raise ValueError('Invalid spawn offset or frame/sample limits') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Invalid spawn offset or frame/sample limits')
        # Branch: if not 1 <= a.port <= 65535 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not 1 <= a.port <= 65535:
            # Failure path: raise ValueError('Invalid port') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Invalid port')
        # Branch: if a.out.exists() and (a.out/'live_observation.json').exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if a.out.exists() and (a.out/'live_observation.json').exists():
            # Failure path: raise ValueError('Output already exists; use a fresh --out directory') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Output already exists; use a fresh --out directory')
        # Branch: if a.out.exists() and (a.out/'stable_capture_report.json').exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if a.out.exists() and (a.out/'stable_capture_report.json').exists():
            # Failure path: raise ValueError('Output already exists; use a fresh --out directory') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Output already exists; use a fresh --out directory')
        # State update: assign the computed value to ctx for use by later logic.
        ctx = old.offline_context(a.summary, a.route, a.safety_csv, a.corridor_csv)
        # State update: assign the computed value to carla, world, wp, server, blueprints for use by later logic.
        carla, world, wp, server, blueprints = old.connect(a, ctx, need_blueprints=True)
        # Branch: if server['world_synchronous'] or server['existing_vehicle_count'] is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if server['world_synchronous'] or server['existing_vehicle_count']:
            # Failure path: raise RuntimeError('Refusing synchronous/vehicle-occupied server; use isolated async Town01') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Refusing synchronous/vehicle-occupied server; use isolated async Town01')
        # State update: assign the computed value to outcome, observation for use by later logic.
        outcome, observation = spawn_and_capture(a, ctx, carla, world, wp, server, blueprints)
        # Subroutine or side-effect step: evaluate a.out.mkdir(parents=True, exist_ok=True) to advance processing or update external state.
        a.out.mkdir(parents=True, exist_ok=True)
        # State update: assign the computed value to report_path for use by later logic.
        report_path = old.save_json(a.out/'stable_capture_report.json', outcome)
        # Branch: if observation is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if observation is not None:
            # State update: assign the computed value to observation_path for use by later logic.
            observation_path = old.save_json(a.out/'live_observation.json', observation)
            # Subroutine or side-effect step: evaluate print('STABLE OBSERVATION:', observation_path) to advance processing or update external state.
            print('STABLE OBSERVATION:', observation_path)
        # Fallback branch: execute this block when none of the preceding branch conditions selected a path.
        else:
            # Subroutine or side-effect step: evaluate print('No stable observation exported; do not use unstable source for planning') to advance processing or update external state.
            print('No stable observation exported; do not use unstable source for planning')
            # Branch: if outcome.get('post_settle_diagnostics') is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if outcome.get('post_settle_diagnostics'):
                # Subroutine or side-effect step: evaluate print('Post-settle failed checks:', outcome['post_settle_diagnostics']['failed_checks']) to advance processing or update external state.
                print('Post-settle failed checks:', outcome['post_settle_diagnostics']['failed_checks'])
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-2S:', outcome['status']) to advance processing or update external state.
        print('MILESTONE 6B-2S:', outcome['status'])
        # Subroutine or side-effect step: evaluate print('Stability report:', report_path) to advance processing or update external state.
        print('Stability report:', report_path)
        # Subroutine or side-effect step: evaluate print('Actor cleanup returned success:', outcome['cleanup_ok']) to advance processing or update external state.
        print('Actor cleanup returned success:', outcome['cleanup_ok'])
        # Subroutine or side-effect step: evaluate print('No CARLA driving or client ticks issued.') to advance processing or update external state.
        print('No CARLA driving or client ticks issued.')
        # Return path: finish this subroutine and return 0 if observation is not None else 3 to the caller.
        return 0 if observation is not None else 3
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, AttributeError) as exc:
        # Subroutine or side-effect step: evaluate print('MILESTONE 6B-2S FAILED SAFE:', exc) to advance processing or update external state.
        print('MILESTONE 6B-2S FAILED SAFE:', exc)
        # Return path: finish this subroutine and return 2 to the caller.
        return 2


# Branch: if __name__ == '__main__' is true, execute this block; otherwise continue with the matching fallback/alternate path.
if __name__ == '__main__':
    # Failure path: raise SystemExit(main()) to signal that the operation could not complete or an invalid state was detected.
    raise SystemExit(main())
