"""Independent bicycle-model candidate search and lexicographic PROXY rankings.

The objective names are inspired by Rulebooks; this is NOT the original research planner.
No archived experiment modules are imported at runtime.
"""
from __future__ import annotations
from collections import Counter,defaultdict
from dataclasses import dataclass,replace,asdict
import math
from shapely.geometry import Polygon
from shapely.prepared import prep
from .geometry import route_projection,vehicle_rectangle,pose_at,world_xy


# Normalizes an angle to -pi, pi. Prevents yaw values from discontinously wrapping
# around +-360
def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))

@dataclass(frozen=True)
class State:
    # Represents vehicle state
    # x and y represent rear-axle position
    x:float; y:float; yaw:float; v:float; steer:float

@dataclass
class Node:
    # One node in the motion-search tree
    node_id:int; layer:int; state:State; parent:int|None; action:tuple|None
    station:float; offset:float; heading_error:float; costs:tuple; samples:list

@dataclass(frozen=True)
class Model:
    # Configuration for the planner and bicycle model
    dt_s:float=1.; horizon_steps:int=8; integration_dt_s:float=.1
    speed_initial_mps:float=0.; speed_min_mps:float=0.; speed_max_mps:float=8.
    accelerations_mps2:tuple=(-1.,0.,1.)
    steering_rates_deg_s:tuple=(-8.,-4.,0.,4.,8.)
    max_abs_steering_deg:float=25.; wheelbase_m:float=2.7
    max_lateral_accel_mps2:float=3.; length_m:float=4.79178; width_m:float=2.16345
    road_area_tolerance_m2:float=1.e-5; max_abs_route_offset_m:float=2.5
    max_abs_heading_error_deg:float=35.; obstacle_station_m:float=21.
    obstacle_offset_m:float=-2.4; obstacle_radius_m:float=.65
    clearance_margin_m:float=1.6
    station_bin_m:float=2.; lateral_bin_m:float=.25; heading_bin_deg:float=5.
    speed_bin_mps:float=1.; steering_bin_deg:float=4.; beam_width:int=200


def model_from_dict(settings):
    # Validates and creates a Model from scenario JSON
    names=set(Model.__dataclass_fields__)
    extra=set(settings)-names
    if extra:raise ValueError(f'Unrecognized model parameters: {sorted(extra)}')
    d={k:(tuple(v) if k in {'accelerations_mps2','steering_rates_deg_s'} else v) for k,v in settings.items()}
    m=Model(**d)
    if not 1<=m.horizon_steps<=12 or not 1<=m.beam_width<=2000:raise ValueError('Horizon or beam width out of bounds')
    if not 0<=m.speed_min_mps<=m.speed_initial_mps<=m.speed_max_mps:raise ValueError('Invalid speed limits')
    if not 0<m.integration_dt_s<=m.dt_s or m.wheelbase_m<=0 or m.length_m<=0 or m.width_m<=0:raise ValueError('Invalid model geometry/timing')
    return m


def rk4_step(state,accel,rate,dt,wheelbase):
    # Advances one bicycle model state using fourth-order Runge-Kutta Integration
    q=(state.x,state.y,state.yaw,state.v,state.steer);omega=math.radians(rate)
    def fun(v):return (v[3]*math.cos(v[2]),v[3]*math.sin(v[2]),v[3]*math.tan(v[4])/wheelbase,accel,omega)
    def plus(v,d,s):return tuple(x+s*y for x,y in zip(v,d))
    k1=fun(q);k2=fun(plus(q,k1,dt/2));k3=fun(plus(q,k2,dt/2));k4=fun(plus(q,k3,dt))
    r=tuple(x+dt*(a+2*b+2*c+d)/6 for x,a,b,c,d in zip(q,k1,k2,k3,k4))
    return State(r[0],r[1],wrap(r[2]),r[3],r[4])


def body_center(q,cfg):
    # Calculates the vehicle body center
    return (q.x+.5*cfg.wheelbase_m*math.cos(q.yaw),q.y+.5*cfg.wheelbase_m*math.sin(q.yaw))


def footprint(q,cfg):
    # Creates the vehicle's oriented rectangular footprint using body_center
    # and the configured length and width
    return vehicle_rectangle(*body_center(q,cfg),q.yaw,cfg.length_m,cfg.width_m)


def evaluate(q,cfg,route,road,prepared,hard):
    # Checks whether a state is feasible and calculates its route metrics

    # Validation
    if not cfg.speed_min_mps-1e-7<=q.v<=cfg.speed_max_mps+1e-7:return None,'speed_limit'
    if abs(q.steer)>math.radians(cfg.max_abs_steering_deg)+1e-7:return None,'steering_limit'
    if q.v*q.v*abs(math.tan(q.steer))/cfg.wheelbase_m>cfg.max_lateral_accel_mps2+1e-7:return None,'lateral_accel_limit'
    s,d,tangent=route_projection(route,*body_center(q,cfg));yaw_err=wrap(q.yaw-tangent)
    if abs(d)>cfg.max_abs_route_offset_m+1e-7 or abs(yaw_err)>math.radians(cfg.max_abs_heading_error_deg)+1e-7:
        return None,'route_deviation_limit'
    rect=footprint(q,cfg)
    if not prepared.covers(rect) and rect.difference(road).area>cfg.road_area_tolerance_m2:
        return None,'road_footprint'
    if rect.intersects(hard):return None,'hard_obstacle_collision'
    clearance=rect.distance(hard)
    return (s,d,yaw_err,max(0.,cfg.clearance_margin_m-clearance),d*d),None


def primitive(parent,accel,rate,cfg,route,road,prepared,hard,finish_station=None):
    # Expands a parent node over one planning timestep

    # Checks that steering will not exceed limit
    if abs(parent.state.steer+math.radians(rate)*cfg.dt_s)>math.radians(cfg.max_abs_steering_deg)+1e-9:
        return None,'steering_limit'
    # Divide into smaller integration steps and run rk4_step for each substep
    count=max(2,math.ceil(cfg.dt_s/cfg.integration_dt_s));dt=cfg.dt_s/count
    curr=parent.state;prev,reason=evaluate(curr,cfg,route,road,prepared,hard)
    if reason:return None,'invalid_source_'+reason
    samples=[];r9=r5=0.
    for j in range(1,count+1):
        # Substep
        curr=rk4_step(curr,accel,rate,dt,cfg.wheelbase_m)
        cur,reason=evaluate(curr,cfg,route,road,prepared,hard)
        if reason:return None,reason
        r9+=dt*(prev[3]+cur[3])/2;r5+=dt*(prev[4]+cur[4])/2
        samples.append((j*dt,curr,cur[0],cur[1],cur[2]));prev=cur
        if finish_station is not None and cur[0] >= finish_station:
            break
    r4=samples[-1][0]*(accel*accel+(rate/8.)**2)
    return (samples,(r9,r5,r4),prev[0],prev[1],prev[2]),None


def bucket(n,cfg):
    # Converts a node into a discrete beam-search bucket
    return (round(n.station/cfg.station_bin_m),round(n.offset/cfg.lateral_bin_m),
            round(math.degrees(n.heading_error)/cfg.heading_bin_deg),
            round(n.state.v/cfg.speed_bin_mps),round(math.degrees(n.state.steer)/cfg.steering_bin_deg))


def select_diverse_candidates(candidates,cfg):
    # Reduces a layer of candidate nodes into a bounded set
    """Resource-bounded representative selection; no re-quantizing vehicle states."""
    winners={}

    # For each bucket
    for node in candidates:
        key=bucket(node,cfg)
        residual=sum(abs(value-key[i]) for i,value in enumerate((
            node.station/cfg.station_bin_m,node.offset/cfg.lateral_bin_m,
            math.degrees(node.heading_error)/cfg.heading_bin_deg,
            node.state.v/cfg.speed_bin_mps,math.degrees(node.state.steer)/cfg.steering_bin_deg)))
        if key not in winners or (residual,node.node_id)<winners[key][0]:
            winners[key]=((residual,node.node_id),node)

    # If still too many representatives:
    unique=[r[1] for r in winners.values()]
    if len(unique)<=cfg.beam_width:return sorted(unique,key=lambda n:n.node_id)
    groups=defaultdict(list)
    for node in unique:groups[(round(node.station/4.),round(node.offset/.5))].append(node)
    for group in groups.values():group.sort(key=lambda n:(abs(n.heading_error),abs(n.state.steer),n.node_id))
    keys=sorted(groups);selected=[]
    while keys and len(selected)<cfg.beam_width:
        future=[]
        for key in keys:
            if len(selected)==cfg.beam_width:break
            selected.append(groups[key].pop(0))
            if groups[key]:future.append(key)
        keys=future
    # Diversity pruning mechanism, not global optimality search
    return sorted(selected,key=lambda n:n.node_id)


def search(route,road,cfg,start,hard):
    # Runs the complete motion-tree search

    # Feasibility check
    prepared=prep(road)
    v,reason=evaluate(start,cfg,route,road,prepared,hard)
    if reason:raise ValueError('Initial state infeasible: '+reason)
    root=Node(0,0,start,None,None,v[0],v[1],v[2],(0.,0.,0.),[])
    nodes={0:root};layer=[root];layers=[];rejected=Counter();next_id=1
    for step in range(cfg.horizon_steps):
        candidates=[]
        for src in layer:
            for a in cfg.accelerations_mps2:
                for rate in cfg.steering_rates_deg_s:
                    result,reason=primitive(src,a,rate,cfg,route,road,prepared,hard)
                    if reason:
                        rejected[reason]+=1;continue
                    samples,cost,s,d,psi=result
                    candidates.append(Node(next_id,step+1,samples[-1][1],src.node_id,(a,rate),s,d,psi,
                                           tuple(src.costs[i]+cost[i] for i in range(3)),samples))
                    next_id+=1
        if not candidates:raise RuntimeError(f'No feasible candidates at step {step+1}: {dict(rejected)}')
        chosen=select_diverse_candidates(candidates,cfg)
        for n in chosen:nodes[n.node_id]=n
        layers.append({'step':step+1,'viable_candidates':len(candidates),'retained':len(chosen),'pruned':len(candidates)-len(chosen)})
        layer=chosen
    return nodes,layer,layers,dict(rejected)


def rank(node,profile,min_final_s):
    if node.station<min_final_s-1e-8:return None
    c=node.costs
    if profile=='safety_first':return (round(c[0],9),round(c[1],9),-node.station,round(c[2],9),node.node_id)
    if profile=='corridor_first':return (round(c[1],9),round(c[0],9),-node.station,round(c[2],9),node.node_id)
    raise ValueError('Unknown priority profile')


def select_path(nodes,terminals,profile,min_final_s):
    ranked=[(rank(n,profile,min_final_s),n) for n in terminals]
    ranked=[r for r in ranked if r[0] is not None]
    if not ranked:raise RuntimeError('No terminal path meets minimum progress')
    selected=min(ranked,key=lambda v:v[0])[1]
    path=[selected]
    while path[-1].parent is not None:path.append(nodes[path[-1].parent])
    return list(reversed(path))


def samples_of(path,cfg,profile):
    def row(q,t,s,d,psi,a,rate):
        x,y=body_center(q,cfg)
        return {'profile':profile,'t_s':t,'x_m':x,'y_m':y,'rear_axle_x_m':q.x,
                'rear_axle_y_m':q.y,'yaw_rad':q.yaw,'speed_mps':q.v,
                'steering_deg':math.degrees(q.steer),'station_m':s,'offset_m':d,
                'heading_error_deg':math.degrees(psi),'acceleration_mps2':a,
                'steering_rate_deg_s':rate}
    root=path[0];out=[row(root.state,0.,root.station,root.offset,root.heading_error,0.,0.)]
    for i,n in enumerate(path[1:]):
        a,r=n.action
        out.extend(row(q,i*cfg.dt_s+tau,s,d,psi,a,r) for tau,q,s,d,psi in n.samples)
    return out


def diagnostics(path,road,hard,cfg):
    qs=[path[0].state]+[q for n in path[1:] for _,q,*_ in n.samples]
    return {'sample_count':len(qs),
            'max_road_outside_area_m2':max(footprint(q,cfg).difference(road).area for q in qs),
            'min_obstacle_clearance_m':min(footprint(q,cfg).distance(hard) for q in qs),
            'hard_collision_sampled':any(footprint(q,cfg).intersects(hard) for q in qs)}


def separation(a,b):
    if len(a)!=len(b) or any(abs(x['t_s']-y['t_s'])>1e-7 for x,y in zip(a,b)):
        raise ValueError('Trajectory time grids differ')
    ds=[math.hypot(x['x_m']-y['x_m'],x['y_m']-y['y_m']) for x,y in zip(a,b)]
    return {'max_time_aligned_separation_m':max(ds),'final_separation_m':ds[-1],
            'max_station_difference_m':max(abs(x['station_m']-y['station_m']) for x,y in zip(a,b)),
            'max_lateral_offset_difference_m':max(abs(x['offset_m']-y['offset_m']) for x,y in zip(a,b))}
