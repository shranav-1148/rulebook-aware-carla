"""Compare moving Town01 snapshots or drive the staggered obstacle encounter to goal."""
import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import subprocess
from time import perf_counter
from types import SimpleNamespace

from shapely.geometry import Polygon
from . import carla_view as view, geometry, planning, project, route_preview
from . import straight_planning as sp
from .straight_planning import require

NAME = "staggered_obstacles"


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def correction(q, heading, cfg):
    """Add a bounded-rate recovery to the existing pulse library.

    For small angles, yaw change is v/L times the integral of steering.
    The quadratic steering correction starts at measured steer, ends at zero,
    and has integral -heading*L/v. Only the requested rates use this approximation.
    Actual states always follow the nonlinear RK4 model with rate saturation.
    """
    dt = cfg.integration_dt_s
    duration = 2.
    area = -heading * cfg.wheelbase_m / q.v
    def angle(t):
        u = min(t/duration, 1.)
        return q.steer*(1-u) + 6*(area/duration-q.steer/2)*u*(1-u)
    return [math.degrees(angle((i+1)*dt)-angle(i*dt))/dt
            for i in range(round(cfg.dt_s*cfg.horizon_steps/dt))]


def build_graph(ev, q, finish, progress, folder):
    cfg = ev.cfg
    first, reason = ev.sample(0.,q)
    require(not reason, f"Invalid initial state: {reason}")
    require(q.v > 0 and first["station_m"] < finish-1e-7, "Expected forward motion before finish")
    adjust = correction(q,first["heading_error_rad"],cfg)
    limit = max(map(abs,cfg.steering_rates_deg_s))
    goal = min(finish, first["station_m"]+progress)
    stations = [geometry.route_projection(ev.route,*o.shape.centroid.coords[0])[0]
                for o in ev.obstacles]
    nodes = [dict(first,vertex=0,parent=None,rate_deg_s=0.,edge_safety=0.,edge_corridor=0.)]
    states = [q]
    cache, leaves, rejected = {}, {}, Counter()
    keep = {0}
    for cid,(_,rates) in enumerate(sp.controls(cfg)):
        ids = [0]
        for i, pulse in enumerate(rates):
            p = ids[-1]
            rate = max(-limit,min(limit,pulse+adjust[i]))
            key = p,rate
            if key not in cache:
                prev = nodes[p]
                dt,state = sp.motion_step(ev,states[p],rate,finish)
                row,error = ev.sample(prev["time_s"]+dt,state)
                if not error and row["station_m"] <= prev["station_m"]:
                    error = "no_forward_progress"
                if error:
                    cache[key] = None,error
                else:
                    v = len(nodes)
                    row.update(vertex=v,parent=p,rate_deg_s=rate,
                               edge_safety=.5*dt*(prev["total_deficit_m"]+row["total_deficit_m"]),
                               edge_corridor=.5*dt*(prev["squared_offset_m2"]+row["squared_offset_m2"]))
                    nodes.append(row)
                    states.append(state)
                    cache[key] = v,None
            v,error = cache[key]
            if error:
                break
            ids.append(v)
            if nodes[v]["station_m"] >= finish-1e-7:
                break
        if error:
            rejected[error] += 1
        elif nodes[ids[-1]]["station_m"] < goal-1e-7:
            rejected["insufficient_progress"] += 1
        elif ids[-1] in leaves:
            rejected["duplicate"] += 1
        else:
            leaves[ids[-1]] = cid,ids
            keep.update(ids)
    stats = dict(generated=cid+1,feasible=len(leaves),rejections=dict(rejected))
    save(folder/"generation.json",stats)
    require(leaves,"No feasible continuations. See generation.json")
    remap = {old:new for new,old in enumerate(sorted(keep))}
    sink = len(remap)
    vertices,edges,checked = [],[],{}
    for old,v in remap.items():
        row = dict(nodes[old],vertex=v)
        if old:
            parent = remap[row["parent"]]
            row["parent"] = parent
            edges.append((parent,v,row["edge_safety"],row["edge_corridor"]))
        vertices.append(row)
    for old,(cid,ids) in leaves.items():
        path = [vertices[remap[i]] for i in ids]
        info = dict(candidate=cid,graph_vertex=remap[old],**sp.path_metrics(path,ev.obstacles,stations))
        checked[remap[old]] = info,path
        edges.append((remap[old],sink,0.,0.))
    raw = (f"{sink+1} {len(edges)}\n"+"".join(
        f"{a} {b} {x:.17g} {y:.17g}\n" for a,b,x,y in edges)).encode("ascii")
    (folder/"graph.txt").write_bytes(raw)
    project.save_csv(folder/"vertices.csv",vertices)
    project.save_csv(folder/"candidates.csv",[item for item,_ in checked.values()])
    return raw,sink,checked


def plan(ev,q,finish,progress,folder,solver,profiles=sp.PROFILES):
    start = perf_counter()
    raw,sink,checked = build_graph(ev,q,finish,progress,folder)
    report = dict(feasible=len(checked),graph_sha256=project.sha256(folder/"graph.txt"),
                  build_and_save_ms=1000*(perf_counter()-start))
    paths = {}
    for profile in profiles:
        start = perf_counter()
        result = subprocess.run([str(solver),profile],input=raw,capture_output=True,timeout=120)
        ms = 1000*(perf_counter()-start)
        require(result.returncode==0,result.stderr.decode(errors="replace") or "Solver failed")
        item,path = sp.verify_winner(checked,sink,list(map(int,result.stdout.split())),profile)
        row = path[0]
        err = math.dist((row["x_m"],row["y_m"]),planning.body_center(q,ev.cfg))
        require(err<1e-8 and (row["time_s"],row["yaw_rad"],row["speed_mps"],row["steer_rad"])
                ==(0.,q.yaw,q.v,q.steer),"Selected path start mismatch")
        report[profile] = dict(item,solver_call_ms=ms,start_error_m=err)
        project.save_csv(folder/(profile+".csv"),path)
        (folder/(profile+"_path.txt")).write_bytes(result.stdout)
        paths[profile] = path
    save(folder/"selection.json",report)
    return report,paths


def observe(carla,world,ego,cones,ref,frame,*,launch=None,diagnostics=None):
    from . import curve_drive
    snap = world.get_snapshot()
    require(snap.frame==frame, "Unexpected CARLA tick")
    q,row,points = curve_drive.measure(carla,world,ego,frame,ref)
    body = Polygon(points)
    require(body.is_valid and body.area>0, f"Frame {frame}: invalid vehicle footprint")
    outside = body.difference(ref.geometry.road).area
    row["outside_m2"] = outside
    limit = ref.cfg.road_area_tolerance_m2
    details = (f"frame {frame} | speed {q.v:.4f} m/s | station {row['station_m']:.3f} m | "
               f"offset {row['offset_m']:+.4f} m | outside {outside:.9f} m2 | limit {limit:.9f} m2")
    if launch is not None:
        launch.append(dict(row, footprint_cr_xy_m=points))
        print("Launch | "+details,flush=True)
    if diagnostics is not None:
        diagnostics.update(frame=frame,ego=row,footprint_cr_xy_m=points,obstacles=[])
    require(outside<=limit, "Measured footprint outside road | "+details)
    if launch is None:
        require(q.v>0, "No forward motion | "+details)
    else:
        require(q.v>=-.05, "Unexpected reverse motion during launch | "+details)
    obstacles,records = [],[]
    for cone in cones:
        shape,base = cone.geometry_at(snap)
        drift = max(shape.hausdorff_distance(cone.shape),abs(base-cone.base))
        require(drift<=.02, "Cone moved from its measured placement")
        info = cone.info
        hard = shape.buffer(info["hard_margin_m"])
        if diagnostics is not None:
            diagnostics["obstacles"].append(dict(name=info["name"],drift_m=drift,
                polygon_cr_xy_m=list(shape.exterior.coords),hard_margin_violation=body.intersects(hard),
                sampled_intersection=body.intersects(shape)))
        require(not body.intersects(hard), f"Measured hard margin violation: {info['name']} | {details}")
        obstacles.append(sp.Obstacle(info["name"],shape,hard,info["clearance_margin_m"]))
        records.append(dict(name=info["name"],actor_id=cone.actor.id,frame=frame,
                            polygon_cr_xy_m=list(shape.exterior.coords),drift_m=drift,
                            hard_margin_m=info["hard_margin_m"],preferred_m=info["clearance_margin_m"],
                            measured_gap_m=body.distance(shape)))
    require(world.get_snapshot().frame==frame,"Another client advanced CARLA while measuring")
    return q,tuple(obstacles),dict(ego_actor_id=ego.id,ego=row,footprint_cr_xy_m=points,
                                   state=asdict(q),obstacles=records)


TICK = .05
WINDOW = 10
TIMEOUT = 30.
COMMAND_GAIN_DEG = 55.


def reference(path,t):
    """Interpolate the selected path at a physics tick, including a fractional endpoint."""
    t = min(t,path[-1]["time_s"])
    for a,b in zip(path,path[1:]):
        if t<=b["time_s"]:
            u = (t-a["time_s"])/(b["time_s"]-a["time_s"])
            result = {k:a[k]+u*(b[k]-a[k]) for k in ("x_m","y_m","speed_mps","steer_rad")}
            result["yaw_rad"] = planning.wrap(a["yaw_rad"]+u*planning.wrap(b["yaw_rad"]-a["yaw_rad"]))
            return result
    raise ValueError("Selected path has no usable segment")


def command(q,row,path,t,cfg):
    now = reference(path,t)
    ahead = reference(path,t+TICK)
    yaw = now["yaw_rad"]
    lateral = ((row["y_m"]-now["y_m"])*math.cos(yaw)
               -(row["x_m"]-now["x_m"])*math.sin(yaw))
    # Feed forward the planned steering and correct signed position and heading errors.
    delta = ahead["steer_rad"] + .65*planning.wrap(yaw-q.yaw) - .18*lateral
    limit = cfg.max_abs_steering_deg
    wheel = max(-limit,min(limit,math.degrees(delta)))
    demand = max(-1.,min(1.,.6*(ahead["speed_mps"]-q.v)))
    return dict(steer=-wheel/COMMAND_GAIN_DEG,throttle=max(0.,demand),brake=max(0.,-demand))


def measured_row(measurement,first_frame):
    row = dict(measurement["ego"])
    row.update(t_s=(row["frame"]-first_frame)*TICK,source_frame=None,reference_frame=None,
               reference_time_s=None,position_error_m=None,steer=None,throttle=None,brake=None)
    body = Polygon(measurement["footprint_cr_xy_m"])
    row["total_deficit_m"] = 0.
    row["squared_offset_m2"] = row["offset_m"]**2
    for obj in measurement["obstacles"]:
        name = obj["name"]
        hard = Polygon(obj["polygon_cr_xy_m"]).buffer(obj["hard_margin_m"])
        gap = body.distance(hard)
        row[name+"_gap_m"] = obj["measured_gap_m"]
        row[name+"_buffered_gap_m"] = gap
        row[name+"_deficit_m"] = max(0.,obj["preferred_m"]-gap)
        row["total_deficit_m"] += row[name+"_deficit_m"]
    return row


def summarize(report,rows,decisions,root):
    def area(key):
        return math.fsum(.5*TICK*(a[key]+b[key]) for a,b in zip(rows,rows[1:]))
    last = rows[-1]
    report.update(terminal_frame=last["frame"],duration_s=last["t_s"],
                  final_station_m=last["station_m"],decisions=len(decisions),
                  verified_decisions=sum(d["verified"] for d in decisions),
                  actual_route_progress_m=last["station_m"]-rows[0]["station_m"],
                  max_abs_offset_m=max(abs(r["offset_m"]) for r in rows),
                  max_position_error_m=max(r["position_error_m"] or 0. for r in rows),
                  min_road_clearance_m=min(r["edge_clearance_m"] for r in rows),
                  max_outside_m2=max(r["outside_m2"] for r in rows),
                  realized_safety_cost=area("total_deficit_m"),
                  realized_corridor_cost=area("squared_offset_m2"))
    objects = report["obstacle_placement"]
    offsets = sp.offsets_at(rows,[o["measured_station_m"] for o in objects])
    report["cones"] = {}
    for obj,offset in zip(objects,offsets):
        name = obj["name"]
        closest = min(rows,key=lambda r:r[name+"_gap_m"])
        report["cones"][name] = dict(actor_id=obj["actor_id"],offset_at_cone_m=offset,
            min_clearance_m=closest[name+"_gap_m"],closest_frame=closest["frame"],
            min_buffered_clearance_m=min(r[name+"_buffered_gap_m"] for r in rows),
            realized_safety_cost=area(name+"_deficit_m"))
    report["crosses_between_cones"] = any(
        a is not None and b is not None and min(abs(a),abs(b))>=.01 and a*b<0
        for a,b in zip(offsets,offsets[1:]))
    project.save_csv(root/"tracking.csv",rows)
    if decisions:
        project.save_csv(root/"decisions.csv",decisions)


def drive_to_goal(carla,world,ego,cones,ref,route,solver,root,report,overlay,q,obs,measurement):
    profile = report["profile"]
    finish = report["finish_station_m"]
    first = frame = measurement["ego"]["frame"]
    report.update(start_frame=frame,ego_actor_id=ego.id,commands=0,timeout_s=TIMEOUT,
                  tick_s=TICK,replan_s=TICK*WINDOW,command_gain_deg=COMMAND_GAIN_DEG)
    rows = [measured_row(measurement,first)]
    decisions = []
    diagnostics = {}
    try:
        while rows[-1]["station_m"] < finish-1e-7:
            require(frame-first < round(TIMEOUT/TICK),"Simulation timeout before goal")
            source = frame
            folder = root/f"decision_{len(decisions)+1:02d}"
            folder.mkdir()
            save(folder/"measurement.json",measurement)
            ev = sp.Evaluator(route,ref.geometry.road,replace(ref.cfg,speed_initial_mps=q.v),obs)
            report["phase"] = "planning"
            print(f"Frame {source} | station {rows[-1]['station_m']:.3f} m | "
                  f"{q.v:.3f} m/s | building graph",flush=True)
            stats,paths = plan(ev,q,finish,report["min_progress_m"],folder,solver,(profile,))
            path = paths[profile]
            decision = dict(frame=source,station_m=rows[-1]["station_m"],commands=0,
                            **{k:v for k,v in stats.items() if k!=profile},**stats[profile])
            require(decision["verified"],"Unverified plan")
            decisions.append(decision)
            require(world.get_snapshot().frame==frame,"World advanced during planning")
            print(f"{stats['feasible']} feasible | candidate {decision['candidate']} | "
                  f"offset {rows[-1]['offset_m']:+.3f} m | cone gaps "
                  f"{rows[-1]['cone_1_gap_m']:.3f}, {rows[-1]['cone_2_gap_m']:.3f} m | verified",flush=True)
            overlay.draw([(p["x_m"],p["y_m"]) for p in path],(0,225,255),WINDOW*TICK,.09)
            report["phase"] = "tracking"
            for step in range(WINDOW):
                if step*TICK >= path[-1]["time_s"]-1e-8:
                    break
                require(frame-first < round(TIMEOUT/TICK),"Simulation timeout before goal")
                control = command(q,rows[-1],path,step*TICK,ref.cfg)
                require(world.get_snapshot().frame==frame,"World advanced before control")
                rows[-1].update(source_frame=source,**control)
                ego.apply_control(carla.VehicleControl(**control))
                decision["commands"] += 1
                report["commands"] += 1
                following = world.tick(12.)
                require(following==frame+1,"Skipped physics tick")
                frame = following
                diagnostics = {}
                q,obs,measurement = observe(carla,world,ego,cones,ref,frame,diagnostics=diagnostics)
                diagnostics.clear()
                row = measured_row(measurement,first)
                elapsed = min((step+1)*TICK,path[-1]["time_s"])
                target = reference(path,elapsed)
                row.update(reference_frame=source,reference_time_s=elapsed,
                           position_error_m=math.hypot(row["x_m"]-target["x_m"],row["y_m"]-target["y_m"]))
                overlay.draw([(r["x_m"],r["y_m"]) for r in (rows[-1],row)],(40,255,80),TIMEOUT,.13)
                rows.append(row)
                if row["station_m"]>=finish-1e-7:
                    break
            require(decision["commands"]>0,"Empty control window")
            summarize(report,rows,decisions,root)
            save(root/"summary.json",report)
        report.update(status="goal_reached",phase="finished",
                      hard_margin_violation=any(r[o.name+"_buffered_gap_m"]<=0 for r in rows for o in obs),
                      sampled_intersection=any(r[o.name+"_gap_m"]<=0 for r in rows for o in obs))
    except BaseException:
        report["failure_frame"] = frame
        if diagnostics:
            save(root/"failure_measurement.json",diagnostics)
        raise
    finally:
        summarize(report,rows,decisions,root)


def capture(carla,world,route,data,solver,root,report):
    import time
    from . import curve_drive
    template = project.load("encounter")
    cfg = planning.model_from_dict(template["model"])
    start = view.Pose(*data.route[0][1:],data.samples[0]["yaw_rad"])
    finish = data.report["finish_station_m"]
    z = view._road_z(world,carla,start)
    with ExitStack() as stack:
        stack.callback(world.apply_settings,world.get_settings())
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        spectator = world.get_spectator()
        stack.callback(spectator.set_transform,spectator.get_transform())
        cones = [curve_drive.LiveCone(carla,world,replace(data,report={"obstacle":info}),stack)
                 for info in data.report["obstacles"]]
        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        ego = world.try_spawn_actor(bp,view._transform(carla,start,z+.5))
        require(ego is not None,"Tesla spawn failed")
        stack.callback(ego.destroy)
        box = ego.bounding_box
        ego.set_transform(view._transform(carla,start,z+.5,box))
        cfg = replace(cfg,speed_initial_mps=4.,length_m=2*box.extent.x,width_m=2*box.extent.y)
        ref = SimpleNamespace(cfg=cfg,geometry=data)
        report.update(model=asdict(cfg),min_progress_m=template["min_progress_m"],
                      finish_station_m=finish,obstacle_placement=data.report["obstacles"])
        stable = 0
        for i in range(120):
            frame = world.tick(12.)
            v = ego.get_velocity()
            stable = stable+1 if i>=12 and math.hypot(v.x,v.y,v.z)<.05 else 0
            if stable>=10:
                break
        require(stable>=10,"Tesla did not settle")
        state,row,_ = curve_drive.measure(carla,world,ego,frame,ref)
        require(math.hypot(row["x_m"]-start.x,row["y_m"]-start.y)<.05 and
                abs(planning.wrap(state.yaw-start.yaw))<math.radians(.5)
                and not ego.get_control().hand_brake,"Unexpected settled ego state")
        overlay = curve_drive.Overlay(carla,world,data,spectator,z)
        for cone in cones:
            cone.draw(overlay)
        # CARLA uses the opposite y sign to the planner. Launch along measured yaw.
        target = float(template["start_state"]["v"])
        velocity = carla.Vector3D(x=target*math.cos(state.yaw),y=-target*math.sin(state.yaw),z=0.)
        minimum = template["min_progress_m"]/(cfg.dt_s*cfg.horizon_steps)
        launch = report["launch"] = []
        ego.apply_control(carla.VehicleControl(throttle=0.,brake=0.,steer=0.,hand_brake=False))
        for attempt in range(6):
            # Give each velocity request up to two physics ticks to take effect.
            if attempt%2==0:
                ego.set_target_velocity(velocity)
            following = world.tick(12.)
            require(following==frame+1,"Skipped CARLA frame during launch")
            frame = following
            q,obs,measurement = observe(carla,world,ego,cones,ref,frame,launch=launch)
            if q.v>=minimum:
                break
        else:
            raise ValueError(f"Launch failed at frame {frame}: measured {q.v:.4f} m/s, "
                             f"need at least {minimum:.3f} m/s for the prediction horizon")
        if report.get("planner_controls_vehicle"):
            return drive_to_goal(carla,world,ego,cones,ref,route,solver,root,report,overlay,q,obs,measurement)
        # These short test inputs are independent of both solver outputs.
        for index,steer in enumerate((0.,-.045,.045)):
            for _ in range(9 if index else 0):
                ego.apply_control(carla.VehicleControl(steer=steer))
                following = world.tick(12.)
                require(following==frame+1,"Skipped CARLA frame")
                frame = following
                q,obs,measurement = observe(carla,world,ego,cones,ref,frame)
            folder = root/f"frame_{frame}"
            folder.mkdir()
            row = measurement["ego"]
            measurement.update(scripted_steer=steer,scripted_ticks=10 if index else 0)
            save(folder/"measurement.json",measurement)
            print(f"Frame {frame} | station {row['station_m']:.3f} m | {q.v:.3f} m/s | "
                  f"offset {row['offset_m']:+.4f} m | heading {row['heading_error_deg']:+.3f} deg | "
                  f"steering {row['steering_deg']:+.3f} deg | building graph",flush=True)
            ev = sp.Evaluator(route,data.road,replace(cfg,speed_initial_mps=q.v),obs)
            result,paths = plan(ev,q,finish,template["min_progress_m"],folder,solver)
            require(world.get_snapshot().frame==frame,"CARLA advanced during search")
            report["frames"].append(dict(**row,**result))
            save(root/"summary.json",report)
            print(f"{result['feasible']} feasible | safety {result['safety_first']['candidate']} | "
                  f"corridor {result['corridor_first']['candidate']} | both verified | "
                  f"build + save {result['build_and_save_ms']:.0f} ms",flush=True)
            for profile,color in zip(sp.PROFILES,[(0,255,255),(255,130,20)]):
                overlay.draw([(p["x_m"],p["y_m"]) for p in paths[profile]],color,.45,.07)
            # Flush debug drawing on a simulation tick. Count this tick in the next interval.
            command = (-.045,.045,0.)[index]
            ego.apply_control(carla.VehicleControl(steer=command))
            following = world.tick(12.)
            require(following==frame+1,"Skipped display frame")
            frame = following
            observe(carla,world,ego,cones,ref,frame)
            time.sleep(2.)
            require(world.get_snapshot().frame==frame,"Unexpected tick during overlay")
        later = report["frames"][1:]
        require(all(max(abs(r[key]) for r in later)>tol for key,tol in
                    (("offset_m",.005),("heading_error_deg",.1),("steering_deg",.1))),
                "Insufficient variation in measured offsets, headings or steering")
        report.update(status="completed",verified_decisions=2*len(report["frames"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario",choices=[NAME],default=NAME)
    parser.add_argument("--solver",type=Path,default=Path("planner.exe"))
    parser.add_argument("--closed-loop",action="store_true",help="Drive to the finish using the selected priority")
    parser.add_argument("--profile", choices=sp.PROFILES,
                        help="Closed-loop priority (default: safety_first). Shadow runs compare both.")
    args = parser.parse_args()
    if args.profile is not None and not args.closed_loop:
        parser.error("--profile requires --closed-loop. Omit --profile to compare both in shadow mode.")
    solver = args.solver.resolve()
    require(solver.is_file(),f"Missing solver: {solver}")
    import carla
    data = route_preview.build_route(args.scenario)
    # Use the full reference for finish interpolation. The preview stops at the goal.
    route,_,hashes = project.assets()
    client = carla.Client("127.0.0.1",2000)
    client.set_timeout(12.)
    require({client.get_client_version().strip(),client.get_server_version().strip()}=={"0.9.16"},
            "CARLA 0.9.16 required")
    world = client.get_world()
    view._preflight(world)
    root = project.next_run(("planning_to_goal_" if args.closed_loop else "straight_shadow_")+NAME)
    root.mkdir(parents=True)
    report = dict(status="running",scenario=NAME,frames=[],solver_sha256=project.sha256(solver),
                  planner_controls_vehicle=args.closed_loop,**hashes)
    if args.closed_loop:
        report.pop("frames")
        report.update(profile=args.profile or "safety_first",phase="launch")
        print(f"Closed-loop {report['profile']} | {NAME} | {root}",flush=True)
    else:
        print(f"Moving shadow comparison | {root}",flush=True)
    try:
        capture(carla,world,route,data,solver,root,report)
    except BaseException as exc:
        report.update(status="failed",error=str(exc))
        raise
    finally:
        save(root/"summary.json",report)
    if args.closed_loop:
        print(json.dumps({k:v for k,v in report.items() if k not in ("model","launch","obstacle_placement")},indent=2))
        print(f"Goal run results | {root}")
    else:
        print(f"3 live states | 6 verified decisions | {root}")


if __name__ == "__main__":
    main()
