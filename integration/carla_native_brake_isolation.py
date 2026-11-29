"""CARLA 0.9.16 *native-only* low-speed Tesla Model 3 brake response A/B.

No CommonRoad, Scenic, RoutePlanner, project imports, map XML, or route CSV.
Offline default does not connect. --inspect-server is read-only. Driving requires
--execute --confirm-drive --brake {0.0,0.02}. Never modify vehicle physics.

The spawn pose is a CARLA coordinate derived once from the previously settled
Town01 ego observation, not read from any CommonRoad file at runtime.
"""
from __future__ import annotations
import argparse
import csv
import json
import math
from pathlib import Path

DT = 0.05
CARLA_VERSION = '0.9.16'
MAP_SUFFIX = 'Town01'
BLUEPRINT = 'vehicle.tesla.model3'
START_BODY_CARLA_XY = (384.5908374101153, -1.9933376520241417)
START_YAW_DEG = math.degrees(-3.1410602876878864)
TARGET_SPEED = 0.75
MAX_SPEED = 1.35
MAX_DISTANCE = 2.8
MAX_LATERAL = 0.18
MAX_YAW_CHANGE_DEG = 3.0
MAX_VERTICAL_SPEED = 0.5
MAX_DECEL = 12.0
MAX_STEPS = 66


def require_brake(b):
    b=float(b)
    if not math.isfinite(b) or b not in (0.0, 0.02):
        raise ValueError('Only 0.0 (control) or 0.02 (previously observed anomaly) is supported')
    return b


def angle_wrap_deg(deg):
    return (deg+180.0) % 360.0 - 180.0


def body_center(ox,oy,yaw_deg,bx,by):
    theta=math.radians(yaw_deg)
    return ox+math.cos(theta)*bx-math.sin(theta)*by,oy+math.sin(theta)*bx+math.cos(theta)*by


def displacement(x,y,start_x,start_y,heading_deg):
    dx=x-start_x;dy=y-start_y
    r=math.radians(heading_deg)
    return dx*math.cos(r)+dy*math.sin(r),-dx*math.sin(r)+dy*math.cos(r)


class PulseSequence:
    def __init__(self,brake):
        self.brake=require_brake(brake);self.phase='accelerate';self.coast_count=0
        self.pulses=0;self.stop_count=0;self.reached_target=False;self.stop_entered=False

    def command(self,observed_speed,elapsed):
        v=float(observed_speed)
        if not math.isfinite(v) or v < -0.2 or v > MAX_SPEED:
            raise RuntimeError('Observed speed outside experiment envelope')
        if self.phase=='accelerate':
            if v>=TARGET_SPEED:
                self.reached_target=True;self.phase='coast_pre';self.coast_count=0
            elif elapsed>=1.7:
                raise RuntimeError('Target speed not reached before acceleration timeout')
            else:
                return 'accelerate',.25,0.
        if self.phase=='coast_pre':
            if self.coast_count<3:
                self.coast_count+=1
                return 'coast_pre',0.,0.
            if not 0.5<=v<=1.15:
                raise RuntimeError('Pulse entry speed outside 0.5–1.15 m/s')
            self.phase='pulse'
        if self.phase=='pulse':
            self.pulses+=1;self.phase='coast_post';self.coast_count=0
            return 'test_pulse',0.,self.brake
        if self.phase=='coast_post':
            if self.coast_count<3:
                self.coast_count+=1
                return 'coast_post',0.,0.
            self.phase='stop'
        if self.phase=='stop':
            self.stop_entered=True
            return 'stop',0.,.65
        raise RuntimeError('Unexpected phase')

    def done(self,phase,speed):
        self.stop_count=self.stop_count+1 if phase=='stop' and abs(speed)<.04 else 0
        return self.stop_count>=5


def safety(current,previous,collisions):
    if collisions:raise RuntimeError('Collision sensor detected event')
    if (current['total_speed_mps']>MAX_SPEED or current['forward_speed_mps']<-.15 or
        current['distance_m']>MAX_DISTANCE or abs(current['lateral_m'])>MAX_LATERAL or
        abs(current['yaw_change_deg'])>MAX_YAW_CHANGE_DEG or
        abs(current['vertical_speed_mps'])>MAX_VERTICAL_SPEED):
        raise RuntimeError('CARLA-native motion bound exceeded')
    if previous is not None:
        dt=current['t_s']-previous['t_s']
        if abs(dt-DT)>1e-5:raise RuntimeError('Time-step mismatch')
        decel=(previous['forward_speed_mps']-current['forward_speed_mps'])/dt
        if current['phase']!='stop' and decel>MAX_DECEL:
            raise RuntimeError(f'Unexpected abrupt speed loss: {decel:.2f} m/s^2')
    return True


def sample(world,ego,bb,frame,reference=None,j=0,phase='initial',throttle=0.,brake=0.):
    snapshot=world.get_snapshot()
    if snapshot.frame!=frame:raise RuntimeError('CARLA world frame mismatch')
    actor=snapshot.find(ego.id)
    if actor is None:raise RuntimeError('No actor snapshot in CARLA frame')
    tf=actor.get_transform(); vel=actor.get_velocity(); acc=actor.get_acceleration()
    cx,cy=body_center(tf.location.x,tf.location.y,tf.rotation.yaw,bb.x,bb.y)
    theta=math.radians(tf.rotation.yaw)
    forward=vel.x*math.cos(theta)+vel.y*math.sin(theta)
    if reference is None:
        sx,sy,syaw=cx,cy,tf.rotation.yaw
    else:
        sx,sy,syaw=reference
    longitudinal,lateral=displacement(cx,cy,sx,sy,syaw)
    control=ego.get_control() # readback is not frame-locked
    return dict(frame=int(frame),t_s=round(j*DT,8),phase=phase,
                x_carla_m=cx,y_carla_m=cy,z_carla_m=tf.location.z,
                yaw_deg=tf.rotation.yaw,yaw_change_deg=angle_wrap_deg(tf.rotation.yaw-syaw),
                forward_speed_mps=forward,total_speed_mps=math.sqrt(vel.x**2+vel.y**2+vel.z**2),
                vertical_speed_mps=vel.z,longitudinal_m=longitudinal,lateral_m=lateral,
                distance_m=math.hypot(cx-sx,cy-sy),
                longitudinal_accel_mps2=acc.x*math.cos(theta)+acc.y*math.sin(theta),
                command_throttle=throttle,command_brake=brake,
                applied_throttle=float(control.throttle),applied_brake=float(control.brake),
                applied_hand_brake=bool(control.hand_brake),
                applied_manual_gear_shift=bool(control.manual_gear_shift),
                applied_gear=int(control.gear))


def checked_world(client,carla):
    world=client.get_world();road=world.get_map()
    if not road.name.endswith(MAP_SUFFIX):raise RuntimeError('Requires Town01, got '+str(road.name))
    if client.get_client_version()!=CARLA_VERSION or client.get_server_version()!=CARLA_VERSION:
        raise RuntimeError('Requires matching CARLA 0.9.16 client and server')
    settings=world.get_settings()
    if settings.synchronous_mode:raise RuntimeError('Refusing already-synchronous world')
    actors=world.get_actors();vehicles=[a for a in actors if a.type_id.startswith('vehicle.')]
    walkers=[a for a in actors if a.type_id.startswith('walker.')]
    if vehicles or walkers:raise RuntimeError('Refusing occupied world (vehicles/walkers present)')
    x,y=START_BODY_CARLA_XY
    waypoint=road.get_waypoint(carla.Location(x=x,y=y,z=0.),project_to_road=True,lane_type=carla.LaneType.Driving)
    if waypoint is None:raise RuntimeError('No CARLA driving lane at anchor')
    if math.hypot(waypoint.transform.location.x-x,waypoint.transform.location.y-y)>.12:
        raise RuntimeError('Anchor unexpectedly far from CARLA lane center')
    heading=angle_wrap_deg(waypoint.transform.rotation.yaw-START_YAW_DEG)
    if abs(heading)>.5:raise RuntimeError('CARLA waypoint heading misaligned with anchor')
    f=math.radians(START_YAW_DEG)
    props=[]
    for a in actors:
        if not a.type_id.startswith('static.prop.'):continue
        try:
            p=a.get_transform().location
            s,d=displacement(p.x,p.y,x,y,START_YAW_DEG)
            if -4.<=s<=12. and abs(d)<=4.:props.append(a.type_id)
        except Exception:raise RuntimeError('Cannot inspect nearby static prop')
    if props:raise RuntimeError('Refusing nearby static props: '+str(props[:5]))
    info=dict(map=road.name,client_version=client.get_client_version(),
              server_version=client.get_server_version(),existing_vehicles=len(vehicles),
              existing_walkers=len(walkers),nearby_props=props,
              anchor_xy=START_BODY_CARLA_XY,anchor_yaw_deg=START_YAW_DEG,
              anchor_lane_center_distance_m=math.hypot(waypoint.transform.location.x-x,waypoint.transform.location.y-y),
              anchor_lane_heading_error_deg=heading,settings_synchronous=settings.synchronous_mode,
              action='read_only')
    return world,road,waypoint,info


def lane_check(world_map,carla,row,reference,bb):
    # CARLA native waypoint checks (not CommonRoad polygons or a continuous guarantee).
    # Require the center and 4 footprint corners inside a CARLA driving lane.
    cx,cy=row['x_carla_m'],row['y_carla_m']
    th=math.radians(row['yaw_deg']);ux,uy=math.cos(th),math.sin(th);vx,vy=-uy,ux
    length,width=4.7918,2.1635
    for sl,sw in [(0,0),(-1,-1),(-1,1),(1,-1),(1,1)]:
        xx=cx+sl*(length/2)*ux+sw*(width/2)*vx
        yy=cy+sl*(length/2)*uy+sw*(width/2)*vy
        lane=world_map.get_waypoint(carla.Location(x=xx,y=yy,z=row['z_carla_m']),
                                    project_to_road=False,lane_type=carla.LaneType.Driving)
        if lane is None:raise RuntimeError('Vehicle center/corner outside CARLA driving lane (sampled)')
    return True


def run_probe(args):
    import carla
    client=carla.Client(args.host,args.port);client.set_timeout(args.timeout)
    world,road,wp,pre=checked_world(client,carla)
    origin_settings=world.get_settings();settings_modified=False
    vehicle=sensor=None;rows=[];collisions=[];warmup_ticks=0;commands=0;seq=PulseSequence(args.brake)
    status='aborted';reason=None
    cleanup=dict(vehicle_destroy_returned_success=False,sensor_destroy_returned_success=False,settings_restored=False)
    try:
        settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=DT
        settings_modified=True;world.apply_settings(settings)
        bp=world.get_blueprint_library().find(BLUEPRINT)
        if bp.has_attribute('role_name'):bp.set_attribute('role_name','native_brake_isolation')
        x,y=START_BODY_CARLA_XY
        tf=carla.Transform(carla.Location(x,y,wp.transform.location.z+.5),carla.Rotation(yaw=START_YAW_DEG))
        vehicle=world.try_spawn_actor(bp,tf)
        if vehicle is None:raise RuntimeError('Could not spawn Tesla Model 3')
        bb=vehicle.bounding_box.location
        # Correct requested body center for local bounding-box offset.
        dx,dy=body_center(0,0,START_YAW_DEG,bb.x,bb.y)
        vehicle.set_transform(carla.Transform(carla.Location(x-dx,y-dy,wp.transform.location.z+.5),carla.Rotation(yaw=START_YAW_DEG)))
        vehicle.set_autopilot(False);vehicle.set_simulate_physics(True)
        sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=vehicle)
        if sensor is None:raise RuntimeError('Cannot spawn collision sensor')
        sensor.listen(lambda event:collisions.append(dict(frame=int(event.frame),other_actor_id=int(event.other_actor.id))))
        steady=0
        for _ in range(80):
            vehicle.apply_control(carla.VehicleControl(throttle=0.,steer=0.,brake=.5))
            warmup_ticks+=1;frame=world.tick(args.timeout)
            q=sample(world,vehicle,bb,frame)
            if q['total_speed_mps']<=.05 and abs(q['vertical_speed_mps'])<=.05:steady+=1
            else:steady=0
            if collisions:raise RuntimeError('Collision during settle')
            if warmup_ticks*DT>=.6 and steady>=10:break
        else:raise RuntimeError('Failed to settle vehicle')
        frame=world.get_snapshot().frame
        start=sample(world,vehicle,bb,frame)
        if (math.hypot(start['x_carla_m']-x,start['y_carla_m']-y)>.02 or
            abs(angle_wrap_deg(start['yaw_deg']-START_YAW_DEG))>.5 or
            abs(start['forward_speed_mps'])>.05):
            raise RuntimeError('Start pose/speed does not match anchored Town01 state')
        reference=(start['x_carla_m'],start['y_carla_m'],start['yaw_deg'])
        lane_check(road,carla,start,reference,bb)
        rows.append(start)
        for j in range(1,MAX_STEPS+1):
            phase,th,br=seq.command(rows[-1]['forward_speed_mps'],(j-1)*DT)
            vehicle.apply_control(carla.VehicleControl(throttle=th,steer=0.,brake=br,
                                                       hand_brake=False,reverse=False,
                                                       manual_gear_shift=True,gear=1))
            commands+=1;frame=world.tick(args.timeout)
            row=sample(world,vehicle,bb,frame,reference,j,phase,th,br);rows.append(row)
            if j>=2 and (abs(row['applied_throttle']-th)>.02 or abs(row['applied_brake']-br)>.05 or
                row['applied_hand_brake'] or not row['applied_manual_gear_shift'] or row['applied_gear']!=1):
                raise RuntimeError('Vehicle control readback mismatch')
            lane_check(road,carla,row,reference,bb)
            safety(row,rows[-2],collisions)
            if j%10==0:
                print(f"t={j*DT:.2f}s v={row['forward_speed_mps']:.3f} phase={phase} brake={br:.4f}")
                if len([a for a in world.get_actors().filter('vehicle.*') if a.id!=vehicle.id]) or len(world.get_actors().filter('walker.*')):
                    raise RuntimeError('Unexpected additional actor')
            if seq.done(phase,row['forward_speed_mps']):break
        else:raise RuntimeError('No verified stop before timeout')
        if seq.pulses!=1 or not seq.reached_target or not seq.stop_entered:
            raise RuntimeError('Incomplete required test phases')
        status='completed'
    except KeyboardInterrupt:reason='Interrupted by user'
    except Exception as e:reason=type(e).__name__+': '+str(e)
    finally:
        if vehicle is not None:
            try:
                vehicle.apply_control(carla.VehicleControl(throttle=0,steer=0,brake=1.,hand_brake=False))
                if settings_modified:world.tick(args.timeout)
            except Exception as e:cleanup['emergency_brake_error']=str(e)
        if sensor is not None:
            try:sensor.stop();cleanup['sensor_destroy_returned_success']=bool(sensor.destroy())
            except Exception as e:cleanup['sensor_cleanup_error']=str(e)
        else:cleanup['sensor_destroy_returned_success']=True
        if vehicle is not None:
            try:cleanup['vehicle_destroy_returned_success']=bool(vehicle.destroy())
            except Exception as e:cleanup['vehicle_cleanup_error']=str(e)
        else:cleanup['vehicle_destroy_returned_success']=True
        if settings_modified:
            try:
                world.apply_settings(origin_settings)
                updated=world.get_settings()
                cleanup['settings_restored']=(updated.synchronous_mode==origin_settings.synchronous_mode and
                                             updated.fixed_delta_seconds==origin_settings.fixed_delta_seconds)
            except Exception as e:cleanup['settings_restore_error']=str(e)
        else:cleanup['settings_restored']=True
    if collisions and status=='completed':status='aborted';reason='Collision during cleanup'
    if not all(cleanup[k] for k in ('vehicle_destroy_returned_success','sensor_destroy_returned_success','settings_restored')):
        status='cleanup_or_restore_failed';reason=reason or 'Cleanup failed'
    events=[(i,r) for i,r in enumerate(rows) if r['phase']=='test_pulse']
    pulse=None
    if events:
        i,p=events[0];last=rows[i-1]
        pulse=dict(t_s=p['t_s'],requested_brake=p['command_brake'],applied_brake=p['applied_brake'],
                   speed_before_mps=last['forward_speed_mps'],speed_after_mps=p['forward_speed_mps'],
                   finite_difference_accel_mps2=(p['forward_speed_mps']-last['forward_speed_mps'])/DT,
                   acceleration_sensor_mps2=p['longitudinal_accel_mps2'])
    summary=dict(schema_version='carla-native-braking-isolation-v1',status=status,abort_reason=reason,
                 brake=args.brake,pulse_response=pulse,samples=len(rows),dt_s=DT,preflight=pre,
                 provenance={'commonroad_used':False,'rulebook_used':False,'scenic_used':False,
                             'external_project_modules_used':False,'spawn_pose_source':'previously measured CARLA pose hard-coded',
                             'physics_modified':False,'manual_first_gear':True},
                 safety_limits=dict(max_speed_mps=MAX_SPEED,max_distance_m=MAX_DISTANCE,
                     max_lateral_m=MAX_LATERAL,max_heading_deg=MAX_YAW_CHANGE_DEG,max_decel_mps2=MAX_DECEL),
                 collision_events=collisions,commands=commands,warmup_ticks=warmup_ticks,cleanup=cleanup)
    args.out.mkdir(parents=True,exist_ok=False)
    if rows:
        with (args.out/'native_samples.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print('CARLA NATIVE BRAKE:',status,'reason:',reason,'pulse:',pulse,'cleanup:',cleanup,'out:',args.out)
    return 0 if status=='completed' else 2


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--inspect-server',action='store_true')
    mode.add_argument('--execute',action='store_true')
    parser.add_argument('--confirm-drive',action='store_true')
    parser.add_argument('--brake',type=float,default=None)
    parser.add_argument('--out',type=Path,default=Path('integration/output/carla_native_brake/native_001'))
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=2000)
    parser.add_argument('--timeout',type=float,default=10.)
    args=parser.parse_args(argv)
    if args.execute != args.confirm_drive:parser.error('--execute requires --confirm-drive and vice versa')
    if args.execute != (args.brake is not None):parser.error('--brake must be supplied only for --execute')
    if not math.isfinite(args.timeout) or args.timeout<=0:parser.error('Invalid timeout')
    if args.brake is not None:
        try:args.brake=require_brake(args.brake)
        except ValueError as e:parser.error(str(e))
    if args.execute and args.out.exists():parser.error('Output directory exists; use a fresh --out')
    if not (args.execute or args.inspect_server):
        print('OFFLINE ONLY: no CARLA connection or world changes; script imports only Python stdlib')
        print('Anchor CARLA coordinates:',START_BODY_CARLA_XY, 'yaw:',START_YAW_DEG)
        return 0
    try:
        import carla
        client=carla.Client(args.host,args.port);client.set_timeout(args.timeout)
        if args.inspect_server:
            _,_,_,pre=checked_world(client,carla)
            print(json.dumps(pre,indent=2));return 0
        return run_probe(args)
    except (RuntimeError,ImportError,OSError,ValueError) as e:
        print('PREFLIGHT FAILED:',type(e).__name__,str(e));return 2


if __name__=='__main__':raise SystemExit(main())
