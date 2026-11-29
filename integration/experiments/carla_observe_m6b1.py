"""Milestone 6B-1: CARLA observations -> CommonRoad-style planner state (NO driving).

Default: validate offline plan only. --inspect-server: read-only map/actor check.
--observe-existing: read-only snapshot of explicitly identified existing actors.
--capture-spawn --confirm-spawn: temporarily SPAWN ego+prop, passively observe one
CARLA frame, then destroy only those actors. Never world.tick(), apply_control(),
change world settings, seed ego velocity, or claim the snapshot is replanning-ready.

Original student-project integration code, NOT the upstream CommonRoad Rulebook.
"""
# Import: load annotations for the services and helpers used below.
from __future__ import annotations
# Import: load argparse for the services and helpers used below.
import argparse
# Import: load csv for the services and helpers used below.
import csv
# Import: load json for the services and helpers used below.
import json
# Import: load math for the services and helpers used below.
import math
# Import: load Path for the services and helpers used below.
from pathlib import Path

# Import: load build_plan, read_route, DEFAULT_EXPERIMENT, DEFAULT_ROUTE for the services and helpers used below.
from carla_obstacle_m6a import build_plan, read_route, DEFAULT_EXPERIMENT, DEFAULT_ROUTE

# State update: assign the computed value to HERE for use by later logic.
# Module constant/state binding: define HERE here so the module and its callers share this configuration or initial value.
HERE = Path(__file__).resolve().parent
# State update: assign the computed value to DEFAULT_OUT for use by later logic.
# Module constant/state binding: define DEFAULT_OUT here so the module and its callers share this configuration or initial value.
DEFAULT_OUT = HERE / 'output/carla_observation_6b1'
# State update: assign the computed value to DEFAULT_BLUEPRINT_EGO for use by later logic.
# Module constant/state binding: define DEFAULT_BLUEPRINT_EGO here so the module and its callers share this configuration or initial value.
DEFAULT_BLUEPRINT_EGO = 'vehicle.tesla.model3'
# State update: assign the computed value to DEFAULT_BLUEPRINT_PROP for use by later logic.
# Module constant/state binding: define DEFAULT_BLUEPRINT_PROP here so the module and its callers share this configuration or initial value.
DEFAULT_BLUEPRINT_PROP = 'static.prop.constructioncone'


# Function wrap: execute this subroutine with a; its body validates inputs, performs the milestone operation, and reports or returns the result.
def wrap(a):
    # Return path: finish this subroutine and return math.atan2(math.sin(a), math.cos(a)) to the caller.
    return math.atan2(math.sin(a), math.cos(a))


# Function finite: execute this subroutine with name, x; its body validates inputs, performs the milestone operation, and reports or returns the result.
def finite(name, x):
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to v for use by later logic.
        v = float(x)
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (TypeError, ValueError) as e:
        # Failure path: raise ValueError(f'{name} is not numeric') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(f'{name} is not numeric') from e
    # Branch: if not math.isfinite(v) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not math.isfinite(v):
        # Failure path: raise ValueError(f'{name} is not finite') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError(f'{name} is not finite')
    # Return path: finish this subroutine and return v to the caller.
    return v


# Function cr_from_carla: execute this subroutine with x, y; its body validates inputs, performs the milestone operation, and reports or returns the result.
def cr_from_carla(x, y):
    """Mirrors CARLA's Y coordinate to match CommonRoad"""
    # Return path: finish this subroutine and return (finite('x',x), -finite('y',y)) to the caller.
    return (finite('x',x), -finite('y',y))


# Function heading_cr_from_carla: execute this subroutine with yaw_deg; its body validates inputs, performs the milestone operation, and reports or returns the result.
def heading_cr_from_carla(yaw_deg):
    # Return path: finish this subroutine and return wrap(-math.radians(finite('yaw_deg',yaw_deg))) to the caller.
    return wrap(-math.radians(finite('yaw_deg',yaw_deg)))


# Function body_center_carla: execute this subroutine with transform, local_bbox_center; its body validates inputs, performs the milestone operation, and reports or returns the result.
def body_center_carla(transform, local_bbox_center):
    # State update: assign the computed value to yaw for use by later logic.
    yaw = math.radians(finite('yaw',transform.rotation.yaw))
    # State update: assign the computed value to bx, by for use by later logic.
    bx, by = finite('bbox_local_x',local_bbox_center.x), finite('bbox_local_y',local_bbox_center.y)
    # Return path: finish this subroutine and return (float(transform.location.x) + bx*math.cos(yaw) - by*math.sin(yaw), float(transform.loc... to the caller.
    return (float(transform.location.x) + bx*math.cos(yaw) - by*math.sin(yaw),
            float(transform.location.y) + bx*math.sin(yaw) + by*math.cos(yaw))


# Function actor_origin_for_body_center: execute this subroutine with cx, cy, yaw_deg, local_center; its body validates inputs, performs the milestone operation, and reports or returns the result.
def actor_origin_for_body_center(cx, cy, yaw_deg, local_center):
    # State update: assign the computed value to yaw for use by later logic.
    yaw=math.radians(yaw_deg)
    # State update: assign the computed value to dx for use by later logic.
    dx=local_center.x*math.cos(yaw)-local_center.y*math.sin(yaw)
    # State update: assign the computed value to dy for use by later logic.
    dy=local_center.x*math.sin(yaw)+local_center.y*math.cos(yaw)
    # Return path: finish this subroutine and return cx-dx,cy-dy to the caller.
    return cx-dx,cy-dy


# Function project_polyline: execute this subroutine with route, x, y; its body validates inputs, performs the milestone operation, and reports or returns the result.
def project_polyline(route, x, y):
    """Closest-segment station, signed offset (left-positive), tangent and distance."""
    # State update: assign the computed value to best for use by later logic.
    best=None
    # Loop: iterate over zip(route,route[1:]), assigning each item to a, b and processing the body once per item.
    for a,b in zip(route,route[1:]):
        # State update: assign the computed value to dx, dy for use by later logic.
        dx,dy=b[1]-a[1],b[2]-a[2]
        # State update: assign the computed value to seg2 for use by later logic.
        seg2=dx*dx+dy*dy
        # Branch: if seg2<1e-14 is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if seg2<1e-14:
            continue
        # State update: assign the computed value to t for use by later logic.
        t=max(0.,min(1.,((x-a[1])*dx+(y-a[2])*dy)/seg2))
        # State update: assign the computed value to px, py for use by later logic.
        px,py=a[1]+t*dx,a[2]+t*dy
        # State update: assign the computed value to dist2 for use by later logic.
        dist2=(x-px)**2+(y-py)**2
        # State update: assign the computed value to station for use by later logic.
        station=a[0]+t*(b[0]-a[0])
        # State update: assign the computed value to signed_offset for use by later logic.
        signed_offset=(dx*(y-py)-dy*(x-px))/math.sqrt(seg2)
        # State update: assign the computed value to entry for use by later logic.
        entry=(dist2,station,signed_offset,math.atan2(dy,dx))
        # Branch: if best is None or dist2<best[0]-1e-10 or (abs(dist2-best[0])<1e-10 and station>best[1]) is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if best is None or dist2<best[0]-1e-10 or (abs(dist2-best[0])<1e-10 and station>best[1]):
            # State update: assign the computed value to best for use by later logic.
            best=entry
    # Branch: if best is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if best is None:
        # Failure path: raise ValueError('Route has no nondegenerate segments') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Route has no nondegenerate segments')
    # Return path: finish this subroutine and return {'station_m':best[1],'signed_lateral_offset_m':best[2], 'tangent_yaw_cr_rad':best[3], '... to the caller.
    return {'station_m':best[1],'signed_lateral_offset_m':best[2],
            'tangent_yaw_cr_rad':best[3], 'distance_to_route_m':math.sqrt(best[0])}


# Function bbox_world: execute this subroutine with actor, pose; its body validates inputs, performs the milestone operation, and reports or returns the result.
def bbox_world(actor, pose):
    # State update: assign the computed value to bb for use by later logic.
    bb=actor.bounding_box
    # State update: assign the computed value to verts for use by later logic.
    verts=bb.get_world_vertices(pose)
    # Branch: if len(verts)!=8 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if len(verts)!=8:
        # Failure path: raise ValueError('Expected 8 CARLA bounding-box world vertices') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Expected 8 CARLA bounding-box world vertices')
    # State update: assign the computed value to vertices for use by later logic.
    vertices=[[finite('vx',v.x),finite('vy',v.y),finite('vz',v.z)] for v in verts]
    # State update: assign the computed value to xmin, xmax for use by later logic.
    xmin,xmax=min(v[0] for v in vertices),max(v[0] for v in vertices)
    # State update: assign the computed value to ymin, ymax for use by later logic.
    ymin,ymax=min(v[1] for v in vertices),max(v[1] for v in vertices)
    # State update: assign the computed value to zmin, zmax for use by later logic.
    zmin,zmax=min(v[2] for v in vertices),max(v[2] for v in vertices)
    # Return path: finish this subroutine and return {'vertices_carla_xyz_m':vertices, 'vertices_commonroad_xy_m':[[v[0],-v[1]] for v in ver... to the caller.
    return {'vertices_carla_xyz_m':vertices,
            'vertices_commonroad_xy_m':[[v[0],-v[1]] for v in vertices],
            'bounds_carla_xyz_m':{'xmin':xmin,'xmax':xmax,'ymin':ymin,'ymax':ymax,'zmin':zmin,'zmax':zmax},
            'center_carla_xy_m':[(xmin+xmax)/2,(ymin+ymax)/2],
            'dimensions_world_aabb_m':[xmax-xmin,ymax-ymin,zmax-zmin],
            'local_center_xyz_m':[float(bb.location.x),float(bb.location.y),float(bb.location.z)],
            'local_half_extents_m':[float(bb.extent.x),float(bb.extent.y),float(bb.extent.z)]}


# Function first_reference_speed: execute this subroutine with csv_path; its body validates inputs, performs the milestone operation, and reports or returns the result.
def first_reference_speed(csv_path):
    # Managed resource scope: enter Path(csv_path).open(newline='',encoding='utf-8-sig'), execute the scoped operations, and let their context managers perform exit cleanup.
    with Path(csv_path).open(newline='',encoding='utf-8-sig') as f:
        # State update: assign the computed value to reader for use by later logic.
        reader=csv.DictReader(f)
        # Branch: if not reader.fieldnames or not {'t_s','speed_mps'}.issubset(reader.fieldnames) is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not reader.fieldnames or not {'t_s','speed_mps'}.issubset(reader.fieldnames):
            # Failure path: raise ValueError('Missing expected bicycle trajectory columns') to signal that the operation could not complete or an invalid state was detected.
            raise ValueError('Missing expected bicycle trajectory columns')
        # State update: assign the computed value to row for use by later logic.
        row=next(reader,None)
    # Branch: if row is None or abs(finite('t_s',row['t_s']))>1e-8 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if row is None or abs(finite('t_s',row['t_s']))>1e-8:
        # Failure path: raise ValueError('Missing t=0 reference') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Missing t=0 reference')
    # Return path: finish this subroutine and return finite('reference speed_mps',row['speed_mps']) to the caller.
    return finite('reference speed_mps',row['speed_mps'])


# Function offline_context: execute this subroutine with summary_path, route_path, safety_path, corridor_path; its body validates inputs, performs the milestone operation, and reports or returns the result.
def offline_context(summary_path,route_path,safety_path,corridor_path):
    # State update: assign the computed value to plan for use by later logic.
    plan=build_plan(summary_path,route_path,safety_path,corridor_path)
    # State update: assign the computed value to s for use by later logic.
    s=json.loads(Path(summary_path).read_text(encoding='utf-8'))['settings']
    # State update: assign the computed value to required for use by later logic.
    required=['wheelbase_m','speed_min_mps','speed_max_mps','length_m','width_m',
              'max_abs_route_offset_m','max_abs_heading_error_deg','max_abs_steering_deg']
    # State update: assign the computed value to settings for use by later logic.
    settings={key:finite(key,s[key]) for key in required}
    # Branch: if any(settings[k]<=0 for k in required) is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if any(settings[k]<=0 for k in required):
        # Failure path: raise ValueError('Invalid planner model constants') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Invalid planner model constants')
    # State update: assign the computed value to target_speed for use by later logic.
    target_speed=first_reference_speed(safety_path)
    # State update: assign the computed value to other_speed for use by later logic.
    other_speed=first_reference_speed(corridor_path)
    # Branch: if abs(target_speed-other_speed)>1e-6 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if abs(target_speed-other_speed)>1e-6:
        # Failure path: raise ValueError('Paired reference initial speeds are different') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Paired reference initial speeds are different')
    # Return path: finish this subroutine and return {'plan':plan,'route':read_route(route_path),'settings':settings, 'nominal_speed_mps':ta... to the caller.
    return {'plan':plan,'route':read_route(route_path),'settings':settings,
            'nominal_speed_mps':target_speed}


# Function snapshot_actor: execute this subroutine with snapshot, actor; its body validates inputs, performs the milestone operation, and reports or returns the result.
def snapshot_actor(snapshot, actor):
    # State update: assign the computed value to snap for use by later logic.
    snap=snapshot.find(actor.id)
    # Branch: if snap is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if snap is None:
        # Failure path: raise RuntimeError(f'Actor {actor.id} missing from world frame {snapshot.frame}; do not mix f... to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError(f'Actor {actor.id} missing from world frame {snapshot.frame}; do not mix frames')
    # Return path: finish this subroutine and return snap to the caller.
    return snap


# Function read_ego: execute this subroutine with snapshot, actor, carla; its body validates inputs, performs the milestone operation, and reports or returns the result.
def read_ego(snapshot,actor,carla):
    # State update: assign the computed value to snap for use by later logic.
    snap=snapshot_actor(snapshot,actor)
    # State update: assign the computed value to pose for use by later logic.
    pose=snap.get_transform()
    # State update: assign the computed value to velocity for use by later logic.
    velocity=snap.get_velocity()
    # State update: assign the computed value to accel for use by later logic.
    accel=snap.get_acceleration()
    # State update: assign the computed value to yaw_cr for use by later logic.
    yaw_cr=heading_cr_from_carla(pose.rotation.yaw)
    # State update: assign the computed value to cx, cy for use by later logic.
    cx,cy=body_center_carla(pose,actor.bounding_box.location)
    # State update: assign the computed value to crx, cry for use by later logic.
    crx,cry=cr_from_carla(cx,cy)
    # State update: assign the computed value to vx, vy, vz for use by later logic.
    vx,vy,vz=finite('vx',velocity.x),finite('vy',velocity.y),finite('vz',velocity.z)
    # State update: assign the computed value to vxcr, vycr for use by later logic.
    vxcr,vycr=cr_from_carla(vx,vy)
    # State update: assign the computed value to fwd for use by later logic.
    fwd=vxcr*math.cos(yaw_cr)+vycr*math.sin(yaw_cr)
    # State update: assign the computed value to lat for use by later logic.
    lat=-vxcr*math.sin(yaw_cr)+vycr*math.cos(yaw_cr)
    # State update: assign the computed value to speed for use by later logic.
    speed=math.sqrt(vx*vx+vy*vy+vz*vz)
    # CARLA's get_wheel_steer_angle() returns physics wheel angles (not control fraction).
    # Steering sign is NOT assumed to match the CommonRoad bicycle-model sign.
    # State update: assign the computed value to wheel_angles for use by later logic.
    wheel_angles=[finite('left_wheel_deg',actor.get_wheel_steer_angle(carla.VehicleWheelLocation.FL_Wheel)),
                  finite('right_wheel_deg',actor.get_wheel_steer_angle(carla.VehicleWheelLocation.FR_Wheel))]
    # Return path: finish this subroutine and return {'actor_id':int(actor.id),'type_id':str(actor.type_id), 'actor_origin_carla_xyz_m':[flo... to the caller.
    return {'actor_id':int(actor.id),'type_id':str(actor.type_id),
            'actor_origin_carla_xyz_m':[float(pose.location.x),float(pose.location.y),float(pose.location.z)],
            'body_center_carla_xy_m':[cx,cy],'body_center_cr_xy_m':[crx,cry],
            'yaw_carla_deg':float(pose.rotation.yaw),'yaw_cr_rad':yaw_cr,
            'velocity_carla_xyz_mps':[vx,vy,vz],'velocity_cr_xy_mps':[vxcr,vycr],
            'acceleration_carla_xyz_mps2':[float(accel.x),float(accel.y),float(accel.z)],
            'total_speed_mps':speed,'longitudinal_speed_mps':fwd,'lateral_speed_mps':lat,
            'front_wheel_physics_angles_carla_deg':wheel_angles,
            'front_wheel_angle_mean_abs_deg':sum(abs(v) for v in wheel_angles)/2,
            'bbox':bbox_world(actor,pose)}


# Function read_obstacle: execute this subroutine with snapshot, actor; its body validates inputs, performs the milestone operation, and reports or returns the result.
def read_obstacle(snapshot,actor):
    # State update: assign the computed value to snap for use by later logic.
    snap=snapshot_actor(snapshot,actor)
    # State update: assign the computed value to pose for use by later logic.
    pose=snap.get_transform()
    # State update: assign the computed value to velocity for use by later logic.
    velocity=snap.get_velocity()
    # State update: assign the computed value to bbox for use by later logic.
    bbox=bbox_world(actor,pose)
    # State update: assign the computed value to cx, cy for use by later logic.
    cx,cy=bbox['center_carla_xy_m']
    # Return path: finish this subroutine and return {'actor_id':int(actor.id),'type_id':str(actor.type_id), 'actor_origin_carla_xyz_m':[flo... to the caller.
    return {'actor_id':int(actor.id),'type_id':str(actor.type_id),
            'actor_origin_carla_xyz_m':[float(pose.location.x),float(pose.location.y),float(pose.location.z)],
            'center_carla_xy_m':[cx,cy], 'center_cr_xy_m':[cx,-cy],
            'velocity_carla_xyz_mps':[float(velocity.x),float(velocity.y),float(velocity.z)],
            'bbox':bbox,'collision_mesh_verified':False}


# Function build_observation: execute this subroutine with snapshot, ego_actor, obs_actor, carla, context; its body validates inputs, performs the milestone operation, and reports or returns the result.
def build_observation(snapshot,ego_actor,obs_actor,carla,context):
    """Snapshot-coherent observation; no runtime planner calls or control commands.
    
        Builds a consistent observation of vehicle and obstacle states from a CARLA world snapshot
    """
    # Branch: if ego_actor.id == obs_actor.id is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if ego_actor.id == obs_actor.id:
        # Failure path: raise ValueError('Ego and obstacle must be different actors') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Ego and obstacle must be different actors')
    # Branch: if not str(ego_actor.type_id).startswith('vehicle.') or not str(obs_actor.type_id).startsw... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not str(ego_actor.type_id).startswith('vehicle.') or not str(obs_actor.type_id).startswith('static.prop.'):
        # Failure path: raise ValueError('Expected ego vehicle and static.prop.* obstacle') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Expected ego vehicle and static.prop.* obstacle')
    # State update: assign the computed value to ego for use by later logic.
    ego=read_ego(snapshot,ego_actor,carla)
    # State update: assign the computed value to obs for use by later logic.
    obs=read_obstacle(snapshot,obs_actor)
    # State update: assign the computed value to plan for use by later logic.
                          # State update: assign the computed value to model for use by later logic.
                                                     # State update: assign the computed value to route for use by later logic.
    plan=context['plan']; model=context['settings']; route=context['route']
    # State update: assign the computed value to ecx, ecy for use by later logic.
    ecx,ecy=ego['body_center_cr_xy_m']
    # State update: assign the computed value to ocx, ocy for use by later logic.
    ocx,ocy=obs['center_cr_xy_m']
    # State update: assign the computed value to proj for use by later logic.
    proj=project_polyline(route,ecx,ecy)
    # State update: assign the computed value to op for use by later logic.
    op=project_polyline(route,ocx,ocy)
    # State update: assign the computed value to rear_x for use by later logic.
    rear_x=ecx-0.5*model['wheelbase_m']*math.cos(ego['yaw_cr_rad'])
    # State update: assign the computed value to rear_y for use by later logic.
    rear_y=ecy-0.5*model['wheelbase_m']*math.sin(ego['yaw_cr_rad'])
    # State update: assign the computed value to pos_err for use by later logic.
    pos_err=math.hypot(ecx-plan['ego_initial_commonroad_body_center_xy_m'][0],
                       ecy-plan['ego_initial_commonroad_body_center_xy_m'][1])
    # State update: assign the computed value to expected_yaw for use by later logic.
    expected_yaw=-math.radians(plan['ego_initial_carla_yaw_deg'])
    # State update: assign the computed value to heading_err_deg for use by later logic.
    heading_err_deg=abs(math.degrees(wrap(ego['yaw_cr_rad']-expected_yaw)))
    # State update: assign the computed value to obs_err for use by later logic.
    obs_err=math.hypot(ocx-plan['obstacle_model']['commonroad_xy_m'][0],
                       ocy-plan['obstacle_model']['commonroad_xy_m'][1])
    # State update: assign the computed value to route_heading_error for use by later logic.
    route_heading_error=abs(math.degrees(wrap(ego['yaw_cr_rad']-proj['tangent_yaw_cr_rad'])))
    # Zero is the only unambiguous initial wheel-steer condition without a
    # calibrated CARLA-wheel-steering-sign convention and axle model.
    # State update: assign the computed value to near_zero_steering for use by later logic.
    near_zero_steering=ego['front_wheel_angle_mean_abs_deg'] < 0.5
    # State update: assign the computed value to flags for use by later logic.
    flags={
        'ego_pose_matches_nominal_start':pos_err <= 0.25 and heading_err_deg<=3.,
        'obstacle_center_matches_offline_location':obs_err<=0.10,
        'ego_within_route_offset_bound':abs(proj['signed_lateral_offset_m'])<=model['max_abs_route_offset_m'],
        'ego_within_route_heading_bound':route_heading_error<=model['max_abs_heading_error_deg'],
        'forward_speed_within_planner_bounds':model['speed_min_mps']<=ego['longitudinal_speed_mps']<=model['speed_max_mps'],
        'small_lateral_velocity':abs(ego['lateral_speed_mps'])<=0.5,
        'initial_wheel_steering_near_zero':near_zero_steering,
        'physical_obstacle_matches_offline_circle':False,
        'live_bicycle_reinitialization_implemented':False}
    # State update: assign the computed value to candidate for use by later logic.
    candidate={'rear_axle_x_cr_m':rear_x,'rear_axle_y_cr_m':rear_y,
               'yaw_cr_rad':ego['yaw_cr_rad'],
               'forward_speed_mps':ego['longitudinal_speed_mps'],
               'steer_rad':0.0 if near_zero_steering else None,
               'steer_source':'near-zero wheel physics only' if near_zero_steering else 'unverified wheel steering sign',
               'body_center_projection':proj,
               'geometry_assumption':'body-center is 0.5 * assumed wheelbase ahead of rear axle; rear axle not observed directly',
               'vehicle_4eb_field_mapping':{'x':'rear_axle_x_cr_m','y':'rear_axle_y_cr_m','yaw':'yaw_cr_rad','v':'forward_speed_mps','steer':'steer_rad'},
               'ready_for_original_4eb_build_motion_tree':False,
               'ready_for_live_replanning':False,
               'not_ready_reasons':([k for k,v in flags.items() if not v] +
                                    ['4E-B build_motion_tree still constructs a fixed t=0 initial_vehicle, not an observed initial Vehicle'])}
    # State update: assign the computed value to t for use by later logic.
    t=snapshot.timestamp
    # State update: assign the computed value to initial_ref_speed for use by later logic.
    initial_ref_speed=context.get('nominal_speed_mps')
    # Return path: finish this subroutine and return {'milestone':'6B-1','snapshot':{'frame':int(snapshot.frame), 'elapsed_seconds':float(t.... to the caller.
    return {'milestone':'6B-1','snapshot':{'frame':int(snapshot.frame),
                        'elapsed_seconds':float(t.elapsed_seconds),'delta_seconds':float(t.delta_seconds)},
            'ego':ego,'obstacle':obs,'ego_route_projection':proj,'obstacle_route_projection':op,
            'errors_vs_offline':{'ego_body_center_position_m':pos_err,'ego_heading_deg':heading_err_deg,
                                 'nominal_reference_speed_mps':initial_ref_speed,
                                 'observed_minus_reference_forward_speed_mps':(ego['longitudinal_speed_mps']-initial_ref_speed if initial_ref_speed is not None else None),
                                 'obstacle_center_position_m':obs_err,
                                 'observed_obstacle_center_to_ego_center_m':math.hypot(ocx-ecx,ocy-ecy)},
            'offline_obstacle':plan['obstacle_model'],
            'planner_initial_state_candidate':candidate,'checks':flags,
            'model_note':'CARLA prop bounding box and circle are not equivalent; soft clearance margin is NOT physical obstacle size.',
            'behavior_note':'No steering/throttle/brake, no replanning. A parked ego is not a valid dynamic start at 5-8m/s.'}


# Function save_json: execute this subroutine with path, data; its body validates inputs, performs the milestone operation, and reports or returns the result.
def save_json(path,data):
    # State update: assign the computed value to path for use by later logic.
    path=Path(path)
    # Subroutine or side-effect step: evaluate path.parent.mkdir(parents=True,exist_ok=True) to advance processing or update external state.
    path.parent.mkdir(parents=True,exist_ok=True)
    # Subroutine or side-effect step: evaluate path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8') to advance processing or update external state.
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    # Return path: finish this subroutine and return path to the caller.
    return path


# Function connect: execute this subroutine with args, context, need_blueprints; its body validates inputs, performs the milestone operation, and reports or returns the result.
def connect(args, context, need_blueprints=False):
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # Import: load carla for the services and helpers used below.
        import carla
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except ImportError as e:
        # Failure path: raise RuntimeError('Use CARLA 0.9.16 Windows Python .venv') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Use CARLA 0.9.16 Windows Python .venv') from e
    # State update: assign the computed value to client for use by later logic.
    client=carla.Client(args.host,args.port)
    # Subroutine or side-effect step: evaluate client.set_timeout(args.timeout) to advance processing or update external state.
    client.set_timeout(args.timeout)
    # State update: assign the computed value to world for use by later logic.
    world=client.get_world()
    # State update: assign the computed value to cv, sv for use by later logic.
    cv,sv=str(client.get_client_version()),str(client.get_server_version())
    # Branch: if cv!='0.9.16' or sv!='0.9.16' is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if cv!='0.9.16' or sv!='0.9.16':
        # Failure path: raise RuntimeError('CARLA version mismatch '+cv+' / '+sv) to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('CARLA version mismatch '+cv+' / '+sv)
    # State update: assign the computed value to wm for use by later logic.
    wm=world.get_map()
    # Branch: if wm.name.split('/')[-1]!='Town01' is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if wm.name.split('/')[-1]!='Town01':
        # Failure path: raise RuntimeError('CARLA map is '+wm.name+', expected Town01') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('CARLA map is '+wm.name+', expected Town01')
    # State update: assign the computed value to cx, cy for use by later logic.
    cx,cy=context['plan']['ego_initial_carla_body_center_xy_m']
    # State update: assign the computed value to wp for use by later logic.
    wp=wm.get_waypoint(carla.Location(cx,cy,0), project_to_road=True, lane_type=carla.LaneType.Driving)
    # Branch: if wp is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if wp is None:
        # Failure path: raise RuntimeError('No CARLA driving waypoint near initial ego') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('No CARLA driving waypoint near initial ego')
    # State update: assign the computed value to dx, dy for use by later logic.
    dx,dy=cx-wp.transform.location.x,cy-wp.transform.location.y
    # State update: assign the computed value to yaw_deg for use by later logic.
    yaw_deg=context['plan']['ego_initial_carla_yaw_deg']
    # State update: assign the computed value to yaw_diff for use by later logic.
    yaw_diff=abs(math.degrees(wrap(math.radians(yaw_deg-wp.transform.rotation.yaw))))
    # Branch: if math.hypot(dx,dy)>1.75 or yaw_diff>30 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if math.hypot(dx,dy)>1.75 or yaw_diff>30:
        # Failure path: raise RuntimeError('Start pose does not align with Town01 road') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Start pose does not align with Town01 road')
    # State update: assign the computed value to actors for use by later logic.
    actors=world.get_actors()
    # State update: assign the computed value to existing_vehicles for use by later logic.
    existing_vehicles=list(actors.filter('vehicle.*'))
    # State update: assign the computed value to info for use by later logic.
    info={'carla_client_version':cv,'carla_server_version':sv,'map':wm.name,
          'world_synchronous':bool(world.get_settings().synchronous_mode),
          'existing_vehicle_count':len(existing_vehicles),
          'start_waypoint_xy_distance_m':math.hypot(dx,dy),
          'start_waypoint_heading_error_deg':yaw_diff,
          'actions_performed':'read only'}
    # State update: assign the computed value to blueprints for use by later logic.
    blueprints=None
    # Branch: if need_blueprints is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if need_blueprints:
        # State update: assign the computed value to bps for use by later logic.
        bps=world.get_blueprint_library()
        # State update: assign the computed value to blueprints for use by later logic.
        blueprints=(bps.find(args.ego_blueprint),bps.find(args.obstacle_blueprint))
    # Return path: finish this subroutine and return carla,world,wp,info,blueprints to the caller.
    return carla,world,wp,info,blueprints


# Function capture_existing: execute this subroutine with args, context, carla, world, info; its body validates inputs, performs the milestone operation, and reports or returns the result.
def capture_existing(args,context,carla,world,info):
    # Branch: if args.ego_id == args.obstacle_id is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if args.ego_id == args.obstacle_id:
        # Failure path: raise ValueError('Ego ID equals obstacle ID') to signal that the operation could not complete or an invalid state was detected.
        raise ValueError('Ego ID equals obstacle ID')
    # State update: assign the computed value to ego for use by later logic.
    ego=world.get_actor(args.ego_id)
    # State update: assign the computed value to obs for use by later logic.
    obs=world.get_actor(args.obstacle_id)
    # Branch: if ego is None or obs is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if ego is None or obs is None:
        # Failure path: raise RuntimeError('Specified actor ID does not exist') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Specified actor ID does not exist')
    # State update: assign the computed value to snap for use by later logic.
    snap=world.get_snapshot()  # read-only, do not tick an externally-controlled world
    # State update: assign the computed value to report for use by later logic.
    report=build_observation(snap,ego,obs,carla,context)
    # State update: assign the computed value to the selected value for use by later logic.
    report['server']=info
    # State update: assign the computed value to the selected value for use by later logic.
    report['observation_mode']='read_only_existing_actors'
    # State update: assign the computed value to the selected value for use by later logic.
    report['owned_actor_ids']=[]
    # State update: assign the computed value to the selected value for use by later logic.
    report['client_world_ticks']=0
    # Return path: finish this subroutine and return report to the caller.
    return report


# Function spawn_capture: execute this subroutine with args, context, carla, world, wp, info, blueprints; its body validates inputs, performs the milestone operation, and reports or returns the result.
def spawn_capture(args,context,carla,world,wp,info,blueprints):
    """Spawns temporary actors and captures their states without driving"""
    # Branch: if not args.confirm_spawn is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not args.confirm_spawn:
        # Failure path: raise RuntimeError('Explicit --confirm-spawn required') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Explicit --confirm-spawn required')
    # Branch: if info['world_synchronous'] or info['existing_vehicle_count'] is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if info['world_synchronous'] or info['existing_vehicle_count']:
        # Failure path: raise RuntimeError('Refuse actor creation in synchronous or vehicle-occupied world') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Refuse actor creation in synchronous or vehicle-occupied world')
    # State update: assign the computed value to ego_bp, obstacle_bp for use by later logic.
    ego_bp,obstacle_bp=blueprints
    # Branch: if not ego_bp.id.startswith('vehicle.') or not obstacle_bp.id.startswith('static.prop.') is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not ego_bp.id.startswith('vehicle.') or not obstacle_bp.id.startswith('static.prop.'):
        # Failure path: raise RuntimeError('Unexpected ego/obstacle blueprint type') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Unexpected ego/obstacle blueprint type')
    # State update: assign the computed value to cx, cy for use by later logic.
    cx,cy=context['plan']['ego_initial_carla_body_center_xy_m']
    # State update: assign the computed value to yaw for use by later logic.
    yaw=context['plan']['ego_initial_carla_yaw_deg']
    # State update: assign the computed value to ox, oy for use by later logic.
    ox,oy=context['plan']['obstacle_model']['carla_xy_m']
    # State update: assign the computed value to road_z for use by later logic.
    road_z=wp.transform.location.z
    # State update: assign the computed value to obs_wp for use by later logic.
    obs_wp=world.get_map().get_waypoint(carla.Location(ox,oy,0),project_to_road=True,lane_type=carla.LaneType.Driving)
    # Branch: if obs_wp is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if obs_wp is None:
        # Failure path: raise RuntimeError('Obstacle projected waypoint unavailable') to signal that the operation could not complete or an invalid state was detected.
        raise RuntimeError('Obstacle projected waypoint unavailable')
    # State update: assign the computed value to ego for use by later logic.
              # State update: assign the computed value to prop for use by later logic.
    ego=None; prop=None
    # State update: assign the computed value to result for use by later logic.
    result=None
    # State update: assign the computed value to cleanup for use by later logic.
    cleanup={}
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to ego for use by later logic.
        ego=world.try_spawn_actor(ego_bp,carla.Transform(carla.Location(cx,cy,road_z+args.ego_z_offset),carla.Rotation(yaw=yaw)))
        # Branch: if ego is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if ego is None:
            # Failure path: raise RuntimeError('Could not spawn temporary ego vehicle') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Could not spawn temporary ego vehicle')
        # Exactly one pose correction; uses CARLA box center as body center, same as 5A.
        # State update: assign the computed value to center_local for use by later logic.
        center_local=ego.bounding_box.location
        # State update: assign the computed value to actor_x, actor_y for use by later logic.
        actor_x,actor_y=actor_origin_for_body_center(cx,cy,yaw,center_local)
        # Subroutine or side-effect step: evaluate ego.set_transform(carla.Transform(carla.Location(actor_x,actor_y,road_z+args.ego_z_offs... to advance processing or update external state.
        ego.set_transform(carla.Transform(carla.Location(actor_x,actor_y,road_z+args.ego_z_offset),carla.Rotation(yaw=yaw)))
        # No set_autopilot, no speed seeding, and no apply_control().
        # Offset from road waypoint Z derived as in 6A; NOT verified terrain height.
        # State update: assign the computed value to prop for use by later logic.
        prop=world.try_spawn_actor(obstacle_bp,carla.Transform(carla.Location(ox,oy,obs_wp.transform.location.z+3.0),carla.Rotation(yaw=0)))
        # Branch: if prop is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if prop is None:
            # Failure path: raise RuntimeError('Could not spawn temporary obstacle prop') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Could not spawn temporary obstacle prop')
        # State update: assign the computed value to before for use by later logic.
        before=bbox_world(prop,prop.get_transform())
        # State update: assign the computed value to bx, by for use by later logic.
        bx,by=before['center_carla_xy_m']
        # State update: assign the computed value to zbottom for use by later logic.
        zbottom=before['bounds_carla_xyz_m']['zmin']
        # State update: assign the computed value to pose for use by later logic.
        pose=prop.get_transform()
        # Subroutine or side-effect step: evaluate prop.set_transform(carla.Transform( carla.Location(pose.location.x+ox-bx,pose.location.... to advance processing or update external state.
        prop.set_transform(carla.Transform(
            carla.Location(pose.location.x+ox-bx,pose.location.y+oy-by,
                           pose.location.z+obs_wp.transform.location.z+0.02-zbottom),pose.rotation))
        # Passive wait for a published frame with BOTH actors. Never world.tick().
        # State update: assign the computed value to snap for use by later logic.
        snap=None
        # Loop: iterate over range(4), assigning each item to _ and processing the body once per item.
        for _ in range(4):
            # State update: assign the computed value to snap for use by later logic.
            snap=world.wait_for_tick(args.timeout)
            # Branch: if snap.find(ego.id) is not None and snap.find(prop.id) is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if snap.find(ego.id) is not None and snap.find(prop.id) is not None:
                break
        # Branch: if snap is None or snap.find(ego.id) is None or snap.find(prop.id) is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if snap is None or snap.find(ego.id) is None or snap.find(prop.id) is None:
            # Failure path: raise RuntimeError('No coherent CARLA frame containing both newly spawned actors') to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('No coherent CARLA frame containing both newly spawned actors')
        # State update: assign the computed value to result for use by later logic.
        result=build_observation(snap,ego,prop,carla,context)
        # State update: assign the computed value to the selected value for use by later logic.
        result['server']=info
        # State update: assign the computed value to the selected value for use by later logic.
        result['observation_mode']='temporary_spawn_passive_snapshot'
        # State update: assign the computed value to the selected value for use by later logic.
        result['owned_actor_ids']=[int(ego.id),int(prop.id)]
        # State update: assign the computed value to the selected value for use by later logic.
        result['client_world_ticks']=0
        # State update: assign the computed value to the selected value for use by later logic.
        result['ego_initial_velocity_seeded']=False
        # State update: assign the computed value to the selected value for use by later logic.
        result['obstacle_waypoint_z_source']='nearest driving lane, terrain height not independently verified'
        # Return path: finish this subroutine and return result to the caller.
        return result
    # Cleanup path: always execute this block after the guarded operation to close resources or restore state.
    finally:
        # Loop: iterate over [('obstacle',prop),('ego',ego)], assigning each item to name, actor and processing the body once per item.
        for name,actor in [('obstacle',prop),('ego',ego)]:
            # Branch: if actor is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
            if actor is not None:
                # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
                try:
                    # State update: assign the computed value to the selected value for use by later logic.
                    cleanup[name]={'actor_id':int(actor.id),'destroy_returned_success':bool(actor.destroy())}
                # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
                except Exception as e:
                    # State update: assign the computed value to the selected value for use by later logic.
                    cleanup[name]={'actor_id':int(actor.id),'destroy_returned_success':False,'error':str(e)}
        # Branch: if cleanup is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if cleanup:
            # Subroutine or side-effect step: evaluate print('TEMPORARY ACTOR CLEANUP:',cleanup) to advance processing or update external state.
            print('TEMPORARY ACTOR CLEANUP:',cleanup)
        # Branch: if result is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if result is not None:
            # State update: assign the computed value to the selected value for use by later logic.
            result['cleanup']=cleanup
            # State update: assign the computed value to the selected value for use by later logic.
            result['cleanup_ok']=all(v['destroy_returned_success'] for v in cleanup.values()) and len(cleanup)==2


# Function main: execute this subroutine with argv; its body validates inputs, performs the milestone operation, and reports or returns the result.
def main(argv=None):
    # State update: assign the computed value to p for use by later logic.
    p=argparse.ArgumentParser(description=__doc__)
    # Subroutine or side-effect step: evaluate p.add_argument('--summary',type=Path,default=DEFAULT_EXPERIMENT/'summary.json') to advance processing or update external state.
    p.add_argument('--summary',type=Path,default=DEFAULT_EXPERIMENT/'summary.json')
    # Subroutine or side-effect step: evaluate p.add_argument('--route',type=Path,default=DEFAULT_ROUTE) to advance processing or update external state.
    p.add_argument('--route',type=Path,default=DEFAULT_ROUTE)
    # Subroutine or side-effect step: evaluate p.add_argument('--safety-csv',type=Path,default=DEFAULT_EXPERIMENT/'safety_first_bicycl... to advance processing or update external state.
    p.add_argument('--safety-csv',type=Path,default=DEFAULT_EXPERIMENT/'safety_first_bicycle_samples.csv')
    # Subroutine or side-effect step: evaluate p.add_argument('--corridor-csv',type=Path,default=DEFAULT_EXPERIMENT/'corridor_first_bi... to advance processing or update external state.
    p.add_argument('--corridor-csv',type=Path,default=DEFAULT_EXPERIMENT/'corridor_first_bicycle_samples.csv')
    # Subroutine or side-effect step: evaluate p.add_argument('--out',type=Path,default=DEFAULT_OUT) to advance processing or update external state.
    p.add_argument('--out',type=Path,default=DEFAULT_OUT)
    # State update: assign the computed value to modes for use by later logic.
    modes=p.add_mutually_exclusive_group()
    # Subroutine or side-effect step: evaluate modes.add_argument('--inspect-server',action='store_true') to advance processing or update external state.
    modes.add_argument('--inspect-server',action='store_true')
    # Subroutine or side-effect step: evaluate modes.add_argument('--observe-existing',action='store_true',help='Read only; requires e... to advance processing or update external state.
    modes.add_argument('--observe-existing',action='store_true',help='Read only; requires explicit actor IDs')
    # Subroutine or side-effect step: evaluate modes.add_argument('--capture-spawn',action='store_true',help='Spawn two temporary acto... to advance processing or update external state.
    modes.add_argument('--capture-spawn',action='store_true',help='Spawn two temporary actors; NO ego driving')
    # Subroutine or side-effect step: evaluate p.add_argument('--confirm-spawn',action='store_true',help='Required for --capture-spawn') to advance processing or update external state.
    p.add_argument('--confirm-spawn',action='store_true',help='Required for --capture-spawn')
    # Subroutine or side-effect step: evaluate p.add_argument('--ego-id',type=int) to advance processing or update external state.
    p.add_argument('--ego-id',type=int)
    # Subroutine or side-effect step: evaluate p.add_argument('--obstacle-id',type=int) to advance processing or update external state.
    p.add_argument('--obstacle-id',type=int)
    # Subroutine or side-effect step: evaluate p.add_argument('--ego-blueprint',default=DEFAULT_BLUEPRINT_EGO) to advance processing or update external state.
    p.add_argument('--ego-blueprint',default=DEFAULT_BLUEPRINT_EGO)
    # Subroutine or side-effect step: evaluate p.add_argument('--obstacle-blueprint',default=DEFAULT_BLUEPRINT_PROP) to advance processing or update external state.
    p.add_argument('--obstacle-blueprint',default=DEFAULT_BLUEPRINT_PROP)
    # Subroutine or side-effect step: evaluate p.add_argument('--ego-z-offset',type=float,default=0.5) to advance processing or update external state.
    p.add_argument('--ego-z-offset',type=float,default=0.5)
    # Subroutine or side-effect step: evaluate p.add_argument('--host',default='127.0.0.1') to advance processing or update external state.
    p.add_argument('--host',default='127.0.0.1')
    # Subroutine or side-effect step: evaluate p.add_argument('--port',type=int,default=2000) to advance processing or update external state.
    p.add_argument('--port',type=int,default=2000)
    # Subroutine or side-effect step: evaluate p.add_argument('--timeout',type=float,default=8.) to advance processing or update external state.
    p.add_argument('--timeout',type=float,default=8.)
    # State update: assign the computed value to args for use by later logic.
    args=p.parse_args(argv)
    # Branch: if args.confirm_spawn and not args.capture_spawn is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if args.confirm_spawn and not args.capture_spawn:
        # Subroutine or side-effect step: evaluate p.error('--confirm-spawn requires --capture-spawn') to advance processing or update external state.
        p.error('--confirm-spawn requires --capture-spawn')
    # Branch: if args.observe_existing is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if args.observe_existing:
        # Branch: if args.ego_id is None or args.obstacle_id is None is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if args.ego_id is None or args.obstacle_id is None:
            # Subroutine or side-effect step: evaluate p.error('--observe-existing requires both --ego-id and --obstacle-id') to advance processing or update external state.
            p.error('--observe-existing requires both --ego-id and --obstacle-id')
    # Branch: if args.ego_id is not None or args.obstacle_id is not None is true, execute this block; otherwise continue with the matching fallback/alternate path.
    # Alternate branch: test this additional condition only if preceding branches did not match.
    elif args.ego_id is not None or args.obstacle_id is not None:
        # Subroutine or side-effect step: evaluate p.error('Actor IDs are only allowed with --observe-existing') to advance processing or update external state.
        p.error('Actor IDs are only allowed with --observe-existing')
    # Branch: if not all(math.isfinite(v) for v in (args.timeout,args.ego_z_offset)) or args.timeout<=0 ... is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if not all(math.isfinite(v) for v in (args.timeout,args.ego_z_offset)) or args.timeout<=0 or not 0<=args.ego_z_offset<=1.5:
        # Subroutine or side-effect step: evaluate p.error('Invalid timeout or ego spawn height offset') to advance processing or update external state.
        p.error('Invalid timeout or ego spawn height offset')
    # Branch: if args.port<1 or args.port>65535 is true, execute this block; otherwise continue with the matching fallback/alternate path.
    if args.port<1 or args.port>65535:
        # Subroutine or side-effect step: evaluate p.error('Invalid server port') to advance processing or update external state.
        p.error('Invalid server port')
    # Validation and error boundary: try the guarded operations below, then handle expected exceptions and release resources in fallback/cleanup paths.
    try:
        # State update: assign the computed value to ctx for use by later logic.
        ctx=offline_context(args.summary,args.route,args.safety_csv,args.corridor_csv)
        # State update: assign the computed value to plan for use by later logic.
        plan=ctx['plan']
        # Subroutine or side-effect step: evaluate print('===== MILESTONE 6B-1: OFFLINE PREFLIGHT =====') to advance processing or update external state.
        print('===== MILESTONE 6B-1: OFFLINE PREFLIGHT =====')
        # Subroutine or side-effect step: evaluate print('Nominal ego center CommonRoad:',*[round(v,3) for v in plan['ego_initial_commonro... to advance processing or update external state.
        print('Nominal ego center CommonRoad:',*[round(v,3) for v in plan['ego_initial_commonroad_body_center_xy_m']])
        # Subroutine or side-effect step: evaluate print('Nominal obstacle CommonRoad:',*[round(v,3) for v in plan['obstacle_model']['comm... to advance processing or update external state.
        print('Nominal obstacle CommonRoad:',*[round(v,3) for v in plan['obstacle_model']['commonroad_xy_m']])
        # Subroutine or side-effect step: evaluate print('Offline model obstacle radius:',plan['obstacle_model']['radius_m'],'m; CARLA con... to advance processing or update external state.
        print('Offline model obstacle radius:',plan['obstacle_model']['radius_m'],'m; CARLA cone is NOT geometrically equivalent')
        # Branch: if not (args.inspect_server or args.observe_existing or args.capture_spawn) is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if not (args.inspect_server or args.observe_existing or args.capture_spawn):
            # Subroutine or side-effect step: evaluate print('OFFLINE PASS; no CARLA connection, actor modification or ticks.') to advance processing or update external state.
            print('OFFLINE PASS; no CARLA connection, actor modification or ticks.')
            # Return path: finish this subroutine and return 0 to the caller.
            return 0
        # State update: assign the computed value to carla, world, wp, info, bps for use by later logic.
        carla,world,wp,info,bps=connect(args,ctx,need_blueprints=args.capture_spawn)
        # Subroutine or side-effect step: evaluate print('CARLA:',info['carla_client_version'],'/',info['carla_server_version'],'map:',inf... to advance processing or update external state.
        print('CARLA:',info['carla_client_version'],'/',info['carla_server_version'],'map:',info['map'])
        # Subroutine or side-effect step: evaluate print('Initial lane distance: %.4f m; heading difference: %.3f deg' % (info['start_wayp... to advance processing or update external state.
        print('Initial lane distance: %.4f m; heading difference: %.3f deg' %
              (info['start_waypoint_xy_distance_m'],info['start_waypoint_heading_error_deg']))
        # Branch: if args.inspect_server is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if args.inspect_server:
            # State update: assign the computed value to the selected value for use by later logic.
            info['action']='read_only_preflight'
            # State update: assign the computed value to path for use by later logic.
            path=save_json(args.out/'server_preflight.json',info)
            # Subroutine or side-effect step: evaluate print('READ-ONLY SERVER PREFLIGHT:',path) to advance processing or update external state.
            print('READ-ONLY SERVER PREFLIGHT:',path)
            # Return path: finish this subroutine and return 0 to the caller.
            return 0
        # State update: assign the computed value to target for use by later logic.
        target=args.out/'live_observation.json'
        # Branch: if target.exists() is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if target.exists():
            # Failure path: raise RuntimeError('Output already exists; choose a fresh --out directory to preserve earlier... to signal that the operation could not complete or an invalid state was detected.
            raise RuntimeError('Output already exists; choose a fresh --out directory to preserve earlier snapshots')
        # Branch: if args.capture_spawn is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if args.capture_spawn:
            # State update: assign the computed value to report for use by later logic.
            report=spawn_capture(args,ctx,carla,world,wp,info,bps)
        # Fallback branch: execute this block when none of the preceding branch conditions selected a path.
        else:
            # State update: assign the computed value to report for use by later logic.
            report=capture_existing(args,ctx,carla,world,info)
        # State update: assign the computed value to path for use by later logic.
        path=save_json(target,report)
        # Subroutine or side-effect step: evaluate print('Snapshot frame:',report['snapshot']['frame'],'ego id:',report['ego']['actor_id']... to advance processing or update external state.
        print('Snapshot frame:',report['snapshot']['frame'],'ego id:',report['ego']['actor_id'],
              'obstacle id:',report['obstacle']['actor_id'])
        # Subroutine or side-effect step: evaluate print('Ego speed measured:',round(report['ego']['longitudinal_speed_mps'],3),'m/s; spee... to advance processing or update external state.
        print('Ego speed measured:',round(report['ego']['longitudinal_speed_mps'],3),'m/s; speed admissible:',
              report['checks']['forward_speed_within_planner_bounds'])
        # Subroutine or side-effect step: evaluate print('Ego pose error: %.4f m; obstacle placement error: %.4f m' % (report['errors_vs_o... to advance processing or update external state.
        print('Ego pose error: %.4f m; obstacle placement error: %.4f m' %
              (report['errors_vs_offline']['ego_body_center_position_m'],
               report['errors_vs_offline']['obstacle_center_position_m']))
        # Subroutine or side-effect step: evaluate print('Planner-ready:',report['planner_initial_state_candidate']['ready_for_live_replan... to advance processing or update external state.
        print('Planner-ready:',report['planner_initial_state_candidate']['ready_for_live_replanning'],
              '(6B-2 must implement observed-state initialization and measured obstacle geometry)')
        # Branch: if 'cleanup_ok' in report is true, execute this block; otherwise continue with the matching fallback/alternate path.
        if 'cleanup_ok' in report:
            # Subroutine or side-effect step: evaluate print('Created actors removed:',report['cleanup_ok']) to advance processing or update external state.
            print('Created actors removed:',report['cleanup_ok'])
        # Subroutine or side-effect step: evaluate print('Observation:',path) to advance processing or update external state.
        print('Observation:',path)
        # Return path: finish this subroutine and return 0 if report.get('cleanup_ok',True) else 3 to the caller.
        return 0 if report.get('cleanup_ok',True) else 3
    # Exception path: handle the stated failure or exception type and keep the surrounding operation from propagating unless this handler re-raises.
    except (OSError,ValueError,RuntimeError,KeyError,AttributeError) as e:
        # Subroutine or side-effect step: evaluate print('ERROR:',e) to advance processing or update external state.
        print('ERROR:',e)
        # Return path: finish this subroutine and return 2 to the caller.
        return 2


# Branch: if __name__=='__main__' is true, execute this block; otherwise continue with the matching fallback/alternate path.
if __name__=='__main__':
    # Failure path: raise SystemExit(main()) to signal that the operation could not complete or an invalid state was detected.
    raise SystemExit(main())
