"""Single low-speed brake-pulse CARLA diagnostic (Town01, manual 1st gear).

OPTIONAL live drive only with --execute-probe --confirm-drive; default mode only
checks existing CommonRoad source files without connecting to CARLA. This is
plant characterization, NOT motion planning or a calibrated stopping controller.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import carla_calibrate_m6b3 as b
import carla_route_reference_m6b5 as gen

DT=0.05
BRAKE_LEVELS=(0.,0.02,0.05,0.10,0.15)
SPEED_TARGET=.75
MAX_SPEED=1.35
MAX_DISTANCE=2.8
MAX_LATERAL=.18
MAX_HEADING=3.0
MAX_DECEL_PER_STEP=12.0
MAX_STEPS=66
BODY_LENGTH=4.791779518127441
BODY_WIDTH=2.163450002670288
OUT=Path(__file__).resolve().parent/'output/carla_calibration_6b6b/brake_probe_001'


def validate_brake(value):
    v=float(value)
    if not math.isfinite(v) or not any(abs(v-s)<1e-9 for s in BRAKE_LEVELS):
        raise ValueError('Probe brake must be exactly one of 0, 0.02, 0.05, 0.10, 0.15')
    return v


class Sequence:
    """A single one-tick test pulse between verified coast and stop phases."""
    def __init__(self,brake):
        self.test_brake=validate_brake(brake)
        self.phase='accelerate'
        self.count=0
        self.test_pulses=0
        self.reached_target=False
        self.brake_phase_started=False
        self.stop_ticks=0

    def command(self,observed_speed,elapsed_s):
        v=float(observed_speed)
        if not math.isfinite(v) or v<-.2 or v>MAX_SPEED:
            raise RuntimeError('Speed outside permitted pulse envelope')
        if self.phase=='accelerate':
            if v>=SPEED_TARGET:
                self.reached_target=True;self.phase='coast_pre';self.count=0
            elif elapsed_s>=1.7:
                raise RuntimeError('Failed to reach test speed in limited acceleration window')
            else:
                return ('accelerate',.25,0.)
        if self.phase=='coast_pre':
            if self.count<3:
                self.count+=1
                return ('coast_pre',0.,0.)
            if not .50<=v<=1.15:raise RuntimeError('Pulse entry speed outside 0.50–1.15 m/s')
            self.phase='pulse'
        if self.phase=='pulse':
            self.phase='coast_post';self.count=0;self.test_pulses+=1
            return ('test_pulse',0.,self.test_brake)
        if self.phase=='coast_post':
            if self.count<3:
                self.count+=1
                return ('coast_post',0.,0.)
            self.phase='stop'
        if self.phase=='stop':
            self.brake_phase_started=True
            return ('stop',0.,.65)
        raise RuntimeError('Unreachable pulse state')

    def end_step(self,observed_speed,phase):
        if phase=='stop' and abs(observed_speed)<.04:
            self.stop_ticks+=1
        elif phase=='stop':
            self.stop_ticks=0
        return self.stop_ticks>=5


def pure_safety(row,previous,events):
    speed=b.finite('forward',row['forward_speed_mps'])
    if events:raise RuntimeError('CARLA collision event')
    if (row['total_speed_mps']>MAX_SPEED or speed<-.15 or
        row['distance_from_start_m']>MAX_DISTANCE or
        abs(row['cross_track_m'])>MAX_LATERAL or
        abs(row['heading_from_start_deg'])>MAX_HEADING or
        abs(row['vertical_speed_mps'])>.5):
        raise RuntimeError('Pulse experiment motion safety limit')
    if previous is not None:
        dt=row['t_s']-previous['t_s']
        if abs(dt-DT)>1e-4:raise RuntimeError('Nonconsecutive time step')
        instant_decel=(previous['forward_speed_mps']-speed)/dt
        if row.get('phase')!='stop' and instant_decel>MAX_DECEL_PER_STEP:
            raise RuntimeError(f'Unexpected abrupt speed loss: {instant_decel:.2f} m/s^2')
    return True


def road_outside(row,road,rectangle):
    p=rectangle(row['x_cr_m'],row['y_cr_m'],row['yaw_cr_rad'],BODY_LENGTH,BODY_WIDTH)
    area=p.difference(road).area
    if not math.isfinite(area) or area>1e-5:
        raise RuntimeError('Live vehicle footprint outside validated CommonRoad road area')
    return area


def drive(args,obs,geometry,provenance):
    carla,client,world,bp,wp_t,pre=b.preflight(args,obs,drive=True)
    original_settings=world.get_settings();modified=False
    ego=sensor=None;rows=[];collisions=[];commands=0;warmups=0;emergency=False
    cleanup={'vehicle_destroy_returned_success':False,'sensor_destroy_returned_success':False,'settings_restored':False}
    status='aborted';reason=None;max_road=0.;seq=Sequence(args.test_brake)
    route,road,_,pose_at,project,rectangle=geometry
    try:
        s=world.get_settings();s.synchronous_mode=True;s.fixed_delta_seconds=DT
        modified=True;world.apply_settings(s)
        x,y=obs['body_center_cr_xy_m'];yaw=-obs['yaw_cr_rad']
        if bp.has_attribute('role_name'):bp.set_attribute('role_name','brake_pulse_diagnostic')
        start_tf=carla.Transform(carla.Location(x,-y,wp_t.location.z+.5),carla.Rotation(yaw=math.degrees(yaw)))
        ego=world.try_spawn_actor(bp,start_tf)
        if ego is None:raise RuntimeError('Failed to spawn calibration vehicle')
        bb=ego.bounding_box.location
        ox,oy=b.actor_origin_for_center(x,-y,yaw,bb)
        ego.set_transform(carla.Transform(carla.Location(ox,oy,wp_t.location.z+.5),carla.Rotation(yaw=math.degrees(yaw))))
        ego.set_autopilot(False);ego.set_simulate_physics(True)
        sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=ego)
        if sensor is None:raise RuntimeError('Failed to create collision sensor')
        sensor.listen(lambda event:collisions.append({'frame':int(event.frame),'other_actor_id':int(event.other_actor.id),
                                                       'other_actor_type':str(event.other_actor.type_id)}))
        steady=0;warm_t0=None
        for _ in range(80):
            ego.apply_control(carla.VehicleControl(throttle=0.,steer=0.,brake=.5))
            warmups+=1;frame=b._get_tick(world,timeout_s=args.timeout)
            a=b.sample_actor(world,ego,carla,bb,expected_frame=frame)
            if warm_t0 is None:warm_t0=a['t_sim_s']
            ok=math.hypot(a['forward_speed_mps'],a['lateral_speed_mps'])<=.05 and abs(a['vertical_speed_mps'])<=.05
            steady=steady+1 if ok else 0
            if collisions:raise RuntimeError('Collision during settle')
            if a['t_sim_s']-warm_t0>=.6 and steady>=10:break
        else:raise RuntimeError('Start vehicle failed to settle')
        start=b.sample_actor(world,ego,carla,bb)
        if (math.hypot(start['x_cr_m']-x,start['y_cr_m']-y)>.02 or
            abs(math.degrees(b.wrap(start['yaw_cr_rad']-obs['yaw_cr_rad'])))>.5 or
            abs(start['forward_speed_mps'])>.05):
            raise RuntimeError('Vehicle start does not match previously validated stable pose')
        max_road=max(max_road,road_outside(start,road,rectangle))
        row=b.enrich(start,start,('initial',0.,0.,0.),0.);row.update(b.applied_control_readback(ego));rows.append(row)
        for j in range(1,MAX_STEPS+1):
            elapsed=(j-1)*DT
            phase,th,br=seq.command(rows[-1]['forward_speed_mps'],elapsed)
            ego.apply_control(b.commanded_vehicle_control(carla,'manual_steering',th,0.,br))
            commands+=1;frame=b._get_tick(world,timeout_s=args.timeout)
            a=b.sample_actor(world,ego,carla,bb,expected_frame=frame)
            r=b.enrich(a,start,(phase,th,0.,br),j*DT);r.update(b.applied_control_readback(ego));rows.append(r)
            if j>=2:
                if (abs(r['applied_throttle']-th)>.02 or abs(r['applied_brake']-br)>.05
                    or not r['applied_manual_gear_shift'] or r['applied_gear']!=1
                    or r['applied_hand_brake'] or r['applied_reverse']):
                    raise RuntimeError('Control readback or manual gear mismatch')
            max_road=max(max_road,road_outside(r,road,rectangle))
            pure_safety(r,rows[-2],collisions)
            if j%10==0:
                print('t=%.2f speed=%.3f m/s phase=%s brake=%.4f'%(j*DT,r['forward_speed_mps'],phase,br))
                # Prevent a second tick-driving client or an unexpected new actor.
                import carla_feedback_track_m6b4b as track
                track.ensure_isolated_during_run(world,ego.id,obs)
            if seq.end_step(r['forward_speed_mps'],phase):break
        else:raise RuntimeError('Timed out before five consecutive stopped samples')
        if seq.test_pulses!=1 or not seq.reached_target or not seq.brake_phase_started:
            raise RuntimeError('Required pulse/stop sequence did not execute')
        status='completed'
    except KeyboardInterrupt:reason='Interrupted by user'
    except Exception as e:reason=type(e).__name__+': '+str(e)
    finally:
        if ego is not None:
                try:
                    ego.apply_control(carla.VehicleControl(throttle=0.,steer=0.,brake=1.))
                emergency=True
                if modified:b._get_tick(world,timeout_s=args.timeout)
            except Exception as e:cleanup['emergency_brake_error']=str(e)
        if sensor is not None:
            try:sensor.stop();cleanup['sensor_destroy_returned_success']=bool(sensor.destroy())
            except Exception as e:cleanup['sensor_cleanup_error']=str(e)
        else:cleanup['sensor_destroy_returned_success']=True
        if ego is not None:
            try:cleanup['vehicle_destroy_returned_success']=bool(ego.destroy())
            except Exception as e:cleanup['vehicle_cleanup_error']=str(e)
        else:cleanup['vehicle_destroy_returned_success']=True
        if modified:
            try:
                world.apply_settings(original_settings);s=world.get_settings()
                cleanup['settings_restored']=(s.synchronous_mode==original_settings.synchronous_mode and s.fixed_delta_seconds==original_settings.fixed_delta_seconds)
            except Exception as e:cleanup['settings_restore_error']=str(e)
        else:cleanup['settings_restored']=True
    if collisions and status=='completed':status='aborted';reason='Collision during cleanup'
    if not all(cleanup.get(k,False) for k in ('vehicle_destroy_returned_success','sensor_destroy_returned_success','settings_restored')):
        status='cleanup_or_restore_failed';reason=reason or 'Cleanup/settings could not be verified'
    result={'schema_version':'m6b6b-brake-pulse-v1','status':status,'abort_reason':reason,
        'test_brake':seq.test_brake,'observation_sha256':obs['sha256'],
        'source_hashes':provenance,'samples':len(rows),'sample_dt_s':DT,
        'max_road_outside_area_m2':max_road,'collisions':collisions,
        'preflight':pre,'manual_first_gear':True,'collision_sensor_enabled':True,
        'source_rulebook_planner_used':False,'scenic_used':False,
        'phase_sequence':{'pulse_count':seq.test_pulses,'target_speed_reached':seq.reached_target,
                          'stop_phase_entered':seq.brake_phase_started},
        'guards':{'max_speed_mps':MAX_SPEED,'max_distance_m':MAX_DISTANCE,
                  'max_lateral_m':MAX_LATERAL,'max_heading_deg':MAX_HEADING,
                  'max_decel_mps2':MAX_DECEL_PER_STEP,'max_steps':MAX_STEPS},
        'commands':commands,'warmup_ticks':warmups,'emergency_brake_attempted':emergency,
        'cleanup':cleanup}
    events=[r for r in rows if r['phase']=='test_pulse']
    if events:
        idx=rows.index(events[0]);r=rows[idx];prev=rows[idx-1]
        result['pulse_response']={'t_s':r['t_s'],'speed_before_mps':prev['forward_speed_mps'],
          'speed_after_mps':r['forward_speed_mps'],
          'delta_speed_mps':r['forward_speed_mps']-prev['forward_speed_mps'],
          'finite_difference_accel_mps2':(r['forward_speed_mps']-prev['forward_speed_mps'])/DT,
          'requested_brake':r['command_brake'],'applied_brake':r['applied_brake']}
    # The result directory was prechecked; never overwrite a previous physical run.
    args.out.mkdir(parents=True,exist_ok=False)
    if rows:
        with (args.out/'calibration_samples.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (args.out/'summary.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('BRAKE PULSE:',status,'reason:',reason,'pulse:',result.get('pulse_response'),'output:',args.out)
    return 0 if status=='completed' else 2


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',type=Path,default=b.DEFAULT_OBSERVATION)
    p.add_argument('--route',type=Path,default=gen.DEFAULT_ROUTE)
    p.add_argument('--map',type=Path,default=gen.DEFAULT_MAP)
    p.add_argument('--source-summary',type=Path,default=gen.DEFAULT_SUMMARY)
    p.add_argument('--out',type=Path,default=OUT)
    actions=p.add_mutually_exclusive_group()
    actions.add_argument('--inspect-server',action='store_true',help='Read-only CARLA Town01 preflight')
    actions.add_argument('--execute-probe',action='store_true',help='Execute the guarded one-pulse test')
    p.add_argument('--confirm-drive',action='store_true')
    p.add_argument('--test-brake',type=float,default=None)
    p.add_argument('--host',default='127.0.0.1');p.add_argument('--port',type=int,default=2000)
    p.add_argument('--timeout',type=float,default=10.)
    args=p.parse_args(argv)
    if args.execute_probe != args.confirm_drive:p.error('Driving requires --execute-probe AND --confirm-drive')
    if args.execute_probe != (args.test_brake is not None):p.error('Only live probe accepts/requires --test-brake')
    if not math.isfinite(args.timeout) or args.timeout<=0:p.error('Timeout must be positive')
    if args.execute_probe:
        try:args.test_brake=validate_brake(args.test_brake)
        except ValueError as e:p.error(str(e))
    if args.execute_probe and args.out.exists():p.error('Refusing to overwrite prior probe output directory')
    try:
        obs=b.read_stable_observation(args.observation)
        from carla_model_m6b4 import digest
        source=json.loads(args.source_summary.read_text(encoding='utf-8'))
        gen.check_4eb_provenance(source,args.route,args.map)
        geo=gen.geometry_from_project(args.route,args.map)
        route,road,_,pose_at,project,rectangle=geo
        s0,d0,yaw=project(route,*obs['body_center_cr_xy_m'])
        if abs(d0)>.02 or abs(math.degrees(b.wrap(obs['yaw_cr_rad']-yaw)))>.5:
            raise ValueError('Route and stable observation do not align')
        xy=obs['body_center_cr_xy_m']
        if rectangle(xy[0],xy[1],obs['yaw_cr_rad'],BODY_LENGTH,BODY_WIDTH).difference(road).area>1e-5:
            raise ValueError('Start vehicle footprint not within CommonRoad road polygon')
        provenance={'route_sha256':digest(args.route),'map_sha256':digest(args.map),
            'source_summary_sha256':digest(args.source_summary),'observation_sha256':obs['sha256']}
        print('SOURCE CHECK: Stable CARLA observation and Town01 route/map verified, no original Rulebook planner')
        if args.inspect_server:
            *_,info=b.preflight(args,obs,drive=False)
            print(json.dumps(info,indent=2));return 0
        if not args.execute_probe:
            print('OFFLINE ONLY: no CARLA connection, world tick, actor or control.');return 0
        return drive(args,obs,geo,provenance)
    except (ValueError,OSError,RuntimeError,KeyError,ImportError,TypeError) as e:
        print('BRAKE PROBE FAILED SAFE:',type(e).__name__,str(e));return 2

if __name__=='__main__':raise SystemExit(main())
