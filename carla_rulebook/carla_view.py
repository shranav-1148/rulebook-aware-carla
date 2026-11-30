"""Physics-disabled CARLA replay of canonical selected trajectories.

This is a visual demonstration, not vehicle execution or online planning.
No throttle/steer/brake commands are sent.
"""
from __future__ import annotations
from dataclasses import dataclass
from bisect import bisect_right
import json
import math
import queue
import time
from .project import load,last_plan

DT=.05 # CARLA physics tick interval
FPS=20 # Recorded video frame rate
SLOWDOWN=2 # Playback is shown at half speed
EXTENSION_M=14. # Length of the added visual trajectory extension
EXTENSION_SPEED_MPS=1.4 # Speed used to calculate that extension
# Debug-line RGB colors
BLUE=(112,157,182)
SAND=(194,163,124)
GREY=(147,153,162)

@dataclass(frozen=True)
class Pose:
    # A frozen dataclass representing a single trajectory position
    # x,y: position in CommonrRoad coordinates
    # yaw: vehicle heading
    # original: Whether this position belongs to the original trjaectory. False means visual-only extension
    x:float;y:float;yaw:float;original:bool=True

# Normalizes an angle to the range (-pi, pi), preventing discontinuities around 360/0
def _angle(v):return math.atan2(math.sin(v),math.cos(v))

"""Intermediate functions"""

def interpolate(rows,t):
    # Samples a pose from an archived trajectory at a specified time
    times=[float(r['t_s']) for r in rows]
    if len(times)<2 or any(b<=a for a,b in zip(times,times[1:])):raise ValueError('Invalid archived time grid')
    if t<=times[0]:r=rows[0];return Pose(float(r['x_m']),float(r['y_m']),float(r['yaw_rad']))
    if t>=times[-1]:r=rows[-1];return Pose(float(r['x_m']),float(r['y_m']),float(r['yaw_rad']))
    i=max(0,bisect_right(times,t)-1);a,b=rows[i:i+2]
    u=(t-times[i])/(times[i+1]-times[i]);yaw=float(a['yaw_rad'])
    return Pose(float(a['x_m'])+u*(float(b['x_m'])-float(a['x_m'])),
                float(a['y_m'])+u*(float(b['y_m'])-float(a['y_m'])),
                _angle(yaw+u*_angle(float(b['yaw_rad'])-yaw)))


def sequence(rows,extension_m=EXTENSION_M):
    # Creates the complete pose sequence used for replay.
    end=float(rows[-1]['t_s']);count=round(end/DT)
    src=[interpolate(rows,min(end,i*DT)) for i in range(count+1)]
    p=src[-1]
    extra=[]
    if extension_m:
        for i in range(1,math.ceil(extension_m/(EXTENSION_SPEED_MPS*DT))+1):
            d=min(extension_m,i*EXTENSION_SPEED_MPS*DT)
            extra.append(Pose(p.x+d*math.cos(p.yaw),p.y+d*math.sin(p.yaw),p.yaw,False))
    return src+extra

"""CARLA View Interface"""

def _road_z(world,carla,p,fallback=None):
    # Gets road height at a pose
    # Converting CommonRoad coordinates to CARLA location, queries the nearest waypoint
    # and returns the waypoints Z coordinate. If no waypoint is found
    # it uses a fallback or raises an error
    wp=world.get_map().get_waypoint(carla.Location(x=p.x,y=-p.y,z=1))
    if wp:return float(wp.transform.location.z)
    if fallback is not None:return fallback
    raise RuntimeError('No CARLA waypoint at route start')


def _transform(carla,p,z,bbox=None):
    # Converts a commonRoad pose into a CARLA actor transform
    yaw=-p.yaw
    bx=float(bbox.location.x) if bbox else 0.
    by=float(bbox.location.y) if bbox else 0.
    return carla.Transform(carla.Location(x=p.x-bx*math.cos(yaw)+by*math.sin(yaw),
                       y=-p.y-bx*math.sin(yaw)-by*math.cos(yaw),z=z),
                           carla.Rotation(yaw=-math.degrees(p.yaw)))


def _camera(carla,p,z,overview=False):
    # Creates the CARLA spectator or recording camera transform
    yaw=-p.yaw
    back,height,side,pitch=(7.,38.,0.,-80.) if overview else (10.,9.5,1.8,-33.)
    return carla.Transform(carla.Location(x=p.x-back*math.cos(yaw)-side*math.sin(yaw),
                         y=-p.y-back*math.sin(yaw)+side*math.cos(yaw),z=z+height),
                           carla.Rotation(yaw=math.degrees(yaw),pitch=pitch))


def _draw(world,carla,points,color,seconds,dotted=False):
    # Draws one polyline in the CARLA 3D world
    for i,(a,b) in enumerate(zip(points,points[1:])):
        if dotted and i%4>=2:continue
        if math.hypot(a.x-b.x,a.y-b.y)<1e-5:continue
        z=_road_z(world,carla,a,0.)+.25
        world.debug.draw_line(carla.Location(x=a.x,y=-a.y,z=z),
                              carla.Location(x=b.x,y=-b.y,z=z),thickness=.055,
                              color=carla.Color(*color),life_time=seconds,persistent_lines=False)


def _preflight(world):
    # Validates that replay is safe to start
    """
        Requires:
        - The loaded CARLA map to be Town01
        - The world not to be in sync mode
        - No existing vehicles, walkers, or sensors to be occupying the world
    """
    if world.get_map().name.split('/')[-1]!='Town01':raise RuntimeError('CARLA Town01 must be loaded')
    if world.get_settings().synchronous_mode:raise RuntimeError('CARLA world is already synchronous; another client may be controlling it')
    occupied=[a.type_id for a in world.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.'))]
    if occupied:raise RuntimeError(f'World is occupied ({len(occupied)} vehicles/walkers/sensors)')
    return {'map':world.get_map().name,'unoccupied':True,'asynchronous':True}


def run(name='encounter',mode='show'):

    # Connect to CARLA and verify matching versions
    try:import carla
    except ImportError as e:raise RuntimeError('Install CARLA 0.9.16 Python API in this environment to use CARLA playback') from e
    client=carla.Client('127.0.0.1',2000);client.set_timeout(12.)
    if client.get_client_version().strip()!='0.9.16' or client.get_server_version().strip()!='0.9.16':
        raise RuntimeError('Expected matching CARLA 0.9.16 client and server')

    # Validate world using preflight
    world=client.get_world();gate=_preflight(world)
    # If mode inspect then print  world information
    if mode=='inspect':print(json.dumps(gate,indent=2));return gate
    result_dir,report,traces=last_plan(name)
    # Load the scenario, its archived plan and trajectory traces
    doc=load(name)


    # convert traces into replay sequences
    sequences={key:sequence(rows) for key,rows in traces.items()}
    start=sequences['safety_first'][0]
    cone=doc['obstacle_center_cr_xy_m']

    # Save previous world settings and spectator transform
    old_settings=world.get_settings();spectator=world.get_spectator();old_spectator=spectator.get_transform()
    actor=prop=camera=None;changed=False;writer=None
    q=queue.Queue();events=[];cleanup={};status='aborted'
    video_path=result_dir/'trajectories.mp4'


    try:
        # Switch CARLA to sync, fixed-step mode and spawn a Tesla Model 3 with physics disabled
        current=world.get_settings();current.synchronous_mode=True;current.fixed_delta_seconds=DT
        current.no_rendering_mode=False;changed=True;world.apply_settings(current)

        road_z=_road_z(world,carla,start)

        blueprints=world.get_blueprint_library()
        bp=blueprints.find('vehicle.tesla.model3')
        if bp.has_attribute('role_name'):bp.set_attribute('role_name','canonical_visualization_only')
        actor=world.try_spawn_actor(bp,_transform(carla,start,road_z+.25))
        if actor is None:raise RuntimeError('Could not spawn visual vehicle')
        actor.set_autopilot(False);actor.set_simulate_physics(False)
        
        # The cone is a visual stand-in, not a verified match for the modeled polygon.
        cone_bp=blueprints.find('static.prop.constructioncone')
        cone_p=Pose(float(cone[0]),float(cone[1]),0.)
        cone_z=_road_z(world,carla,cone_p,road_z)+.04
        prop=world.try_spawn_actor(cone_bp,_transform(carla,cone_p,cone_z))

        if prop is None:raise RuntimeError('Could not spawn visual obstacle')

        if hasattr(prop,'set_simulate_physics'):prop.set_simulate_physics(False)
        if mode=='record':
            """In record mode:
                - Adds RGB CARLA camera
                - Captures CARLA frames
                - Writes 720p H.264 video to trajectories.mp4
                - Adds no trajectory text or data overlay"""
            import imageio_ffmpeg
            from PIL import Image
            sensor=blueprints.find('sensor.camera.rgb')
            sensor.set_attribute('image_size_x','1280');sensor.set_attribute('image_size_y','720')
            sensor.set_attribute('fov','88');sensor.set_attribute('sensor_tick','0.0')
            camera=world.spawn_actor(sensor,_camera(carla,start,road_z,True))
            camera.listen(q.put)
            writer=imageio_ffmpeg.write_frames(str(video_path),(1280,720),fps=FPS,
                codec='libx264',pix_fmt_out='yuv420p',output_params=['-movflags','+faststart'])
            writer.send(None)

        # Play overview, safety-first and corridor-first scenes
        overview=[Pose((start.x+cone_p.x)/2,(start.y+cone_p.y)/2,start.yaw)]*40

        for scene,playback in [('overview',overview),('safety_first',sequences['safety_first']),('corridor_first',sequences['corridor_first'])]:
            lifespan=len(playback)*DT+.3
            for profile,pts in sequences.items():
                original=[p for p in pts if p.original]
                extension=[original[-1]]+[p for p in pts if not p.original]
                _draw(world,carla,original,BLUE if profile=='safety_first' else SAND,lifespan)
                _draw(world,carla,extension,GREY,lifespan,dotted=True)
            for p in playback:
                begin=time.monotonic()
                z=_road_z(world,carla,p,road_z)+.25
                actor.set_transform(_transform(carla,p,z,actor.bounding_box))
                cam=_camera(carla,p,road_z,scene=='overview')
                spectator.set_transform(cam)
                if camera:camera.set_transform(cam)
                frame=int(world.tick(12.))
                if camera:
                    while True:
                        img=q.get(timeout=12.)
                        if int(img.frame)>=frame:break
                    if int(img.frame)!=frame:raise RuntimeError('Camera frame mismatch')
                    pixels=Image.frombytes('RGB',(img.width,img.height),bytes(img.raw_data),'raw','BGRX').tobytes()
                    writer.send(pixels);writer.send(pixels)  # half-speed movie; no data overlay
                else:
                    delay=DT*SLOWDOWN-(time.monotonic()-begin)
                    if delay>0:time.sleep(delay)
            events.append({'scene':scene,'frames':len(playback)})
        status='completed'

    finally:
        # Close and cleanup and reporting
        if writer:
            try:writer.close();cleanup['video_closed']=True
            except Exception as e:cleanup['video_close_error']=str(e)
        if camera:
            try:camera.stop();cleanup['camera_destroyed']=bool(camera.destroy())
            except Exception as e:cleanup['camera_error']=str(e)
        for name_obj,obj in [('cone',prop),('car',actor)]:
            if obj:
                try:cleanup[name_obj+'_destroyed']=bool(obj.destroy())
                except Exception as e:cleanup[name_obj+'_error']=str(e)
        try:spectator.set_transform(old_spectator);cleanup['spectator_restored']=True
        except Exception as e:cleanup['spectator_error']=str(e)
        if changed:
            try:
                world.apply_settings(old_settings)
                restored=world.get_settings()
                cleanup['world_settings_restored']=(restored.synchronous_mode==old_settings.synchronous_mode and restored.fixed_delta_seconds==old_settings.fixed_delta_seconds)
            except Exception as e:cleanup['settings_error']=str(e)
        (result_dir/'visualization.json').write_text(json.dumps({
            'status':status,'scenes':events,'cleanup':cleanup,
            'physics_enabled':False,'original_rulebook_used':False,
            'illustrative_extension_m':EXTENSION_M,'illustrative_extension_is_planned':False,
            'video':str(video_path) if mode=='record' else None},indent=2)+'\n')
        print('CARLA replay:',status,'|',result_dir)
    return {'status':status,'scenes':events}
