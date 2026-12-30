"""Synchronous Town01 driving from measured vehicle states."""
from contextlib import ExitStack
from dataclasses import asdict, replace
import json
import math
import time

import numpy as np

from shapely.geometry import LineString, MultiPoint, Point, Polygon

from . import carla_view as view, curve_motion, planning, project, route_preview, track
from .geometry import route_projection

DT = track.DT
INTERVAL = 10
TIMEOUT = 30.
EDGE_MARGIN_M = .12
PLANNED_STEER_WEIGHT = .8

# Town01 Model 3, low-speed bend. Fit from measured yaw increments, using
# sum(v * tan(mean wheel angle) * dt / wheelbase) over each half second.
WHEEL_CURVATURE_GAIN = .88
# Local conversion from equivalent bicycle angle to normalized CARLA input.
# The low-speed data gives about 54-57 deg per unit, not a full-lock angle.
COMMAND_GAIN_DEG = 55.


def bicycle_state(measured):
    return replace(measured, steer=math.atan(WHEEL_CURVATURE_GAIN * math.tan(measured.steer)))

NAME = "curved_encounter"


def write(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


class Overlay:
    def __init__(self, carla, world, geometry, spectator, z):
        self.carla, self.world, self.z = carla, world, z
        route = geometry.samples
        lines = [[(p[key+"x_m"], p[key+"y_m"]) for p in route]
                 for key in ("left_", "", "right_")]
        xs, ys = zip(*(p for line in lines for p in line))
        height = .8 * max(max(xs)-min(xs), 1.9*(max(ys)-min(ys)))
        pos = carla.Location((min(xs)+max(xs))/2, -(min(ys)+max(ys))/2, z+height)
        spectator.set_transform(carla.Transform(pos, carla.Rotation(pitch=-90, yaw=90)))
        for line, color in zip(lines, [(255,215,30), (255,255,255), (255,215,30)]):
            self.draw(line, color, TIMEOUT+2, .06)
        for i, color in [(0,(255,135,10)), (-1,(255,45,50))]:
            self.draw([lines[0][i], lines[2][i]], color, TIMEOUT+2, .19)

    def draw(self, xy, color, seconds, width):
        points = [self.carla.Location(x, -y, self.z + .15 + width) for x, y in xy]
        for a, b in zip(points, points[1:]):
            self.world.debug.draw_line(a, b, thickness=width, color=self.carla.Color(*color),
                                       life_time=seconds)


class LiveCone:
    """Spawn once and reconstruct the cone from the same snapshot as the Tesla."""

    def __init__(self, carla, world, geometry, cleanup):
        self.info = info = geometry.report["obstacle"]
        x, y = info["requested_cr_xy_m"]
        yaw = -info["road_yaw_cr_rad"]
        z = view._road_z(world, carla, view.Pose(x, y, -yaw))
        bp = world.get_blueprint_library().find(info["blueprint"])
        self.actor = world.try_spawn_actor(bp, carla.Transform(carla.Location(x,-y,z+3.), carla.Rotation()))
        if self.actor is None:
            raise RuntimeError("Unable to spawn construction cone")
        cleanup.callback(self.actor.destroy)
        self.local = route_preview.local_cone_box(self.actor.bounding_box)
        world.tick(12.)
        zero = self.verify_pose(world.get_snapshot(), 0.)
        bx, by, bz = self.local.center
        origin = carla.Location(x-bx*math.cos(yaw)+by*math.sin(yaw),
                                -y-bx*math.sin(yaw)-by*math.cos(yaw),
                                z+.02-bz+self.local.size[2]/2)
        self.actor.set_transform(carla.Transform(origin, carla.Rotation(yaw=math.degrees(yaw))))
        for _ in range(16):
            world.tick(12.)
        snap = world.get_snapshot()
        rotated = self.verify_pose(snap, yaw)
        self.shape, self.base = self.geometry_at(snap)
        center = self.shape.centroid
        s, d, _ = route_projection(geometry.route, center.x, center.y)
        hard = self.shape.buffer(info["hard_margin_m"])
        if (math.dist(center.coords[0], (x,y)) > .02 or abs(self.base-z) > .10
                or math.hypot(s-info["station_m"], d-info["offset_m"]) > .03
                or hard.intersects(geometry.road)
                or not hard.buffer(info["clearance_margin_m"]).intersects(geometry.road)):
            raise RuntimeError("Unexpected live cone placement or clearance regions")
        info.update(status="live", actor_id=self.actor.id, first_frame=snap.frame,
                    measured_polygon_cr_xy_m=list(self.shape.exterior.coords),
                    measured_station_m=s, measured_offset_m=d, local_dimensions_m=self.local.size,
                    zero_yaw_comparison=zero, rotated_comparison=rotated)
        print(f"Live cone {self.actor.id} | station {s:.3f} m | offset {d:+.3f} m | "
              f"area {self.shape.area:.6f} m2", flush=True)

    def transform(self, snap):
        actor = snap.find(self.actor.id)
        if actor is None:
            raise RuntimeError(f"Cone missing at frame {snap.frame}")
        return actor.get_transform()

    def geometry_at(self, snap):
        return route_preview.cone_footprint(self.local, self.transform(snap))

    def verify_pose(self, snap, yaw):
        tf = self.transform(snap)
        shape, _ = route_preview.cone_footprint(self.local, tf)
        check = route_preview.compare_vertices(self.actor.bounding_box, tf, shape)
        if not check["agrees"] or abs(route_preview.angle_deg(math.radians(tf.rotation.yaw)-yaw)) > .1:
            raise RuntimeError(f"Cone pose or world vertex mismatch at frame {snap.frame}")
        return check

    def draw(self, overlay):
        hard = self.shape.buffer(self.info["hard_margin_m"])
        overlay.draw(list(hard.exterior.coords), (255,40,40), TIMEOUT+2, .06)
        preferred = hard.buffer(self.info["clearance_margin_m"])
        overlay.draw(list(preferred.exterior.coords), (190,60,255), TIMEOUT+2, .055)

    def update(self, snap, ref, body, record):
        shape, base = self.geometry_at(snap)
        drift = max(shape.hausdorff_distance(self.shape), abs(base-self.base))
        obs = curve_motion.Obstacle(shape, self.info["hard_margin_m"],
                                    self.info["clearance_margin_m"], EDGE_MARGIN_M)
        ref.obstacle = obs
        gap = body.distance(obs.hard)
        record.update(cone_x_m=shape.centroid.x, cone_y_m=shape.centroid.y, cone_drift_m=drift,
                      obstacle_clearance_m=body.distance(shape), buffered_clearance_m=gap,
                      obstacle_intersection=body.intersects(shape),
                      obstacle_margin_violation=body.intersects(obs.hard),
                      obstacle_displacement=drift > .02, squared_offset_m2=record["offset_m"]**2,
                      clearance_deficit_m=max(0., obs.preferred-gap))


def measure(carla, world, ego, frame, ref, cone=None):
    snap = world.get_snapshot()
    actor = snap.find(ego.id)
    if snap.frame != frame or actor is None:
        raise RuntimeError("Unexpected frame or missing ego vehicle")
    tf, velocity = actor.get_transform(), actor.get_velocity()
    body = MultiPoint([(p.x, -p.y) for p in ego.bounding_box.get_world_vertices(tf)]).convex_hull
    x, y = body.centroid.coords[0]
    yaw = -math.radians(tf.rotation.yaw)
    speed = velocity.x * math.cos(yaw) - velocity.y * math.sin(yaw)
    wheels = carla.VehicleWheelLocation
    left, right = [ego.get_wheel_steer_angle(w) for w in (wheels.FL_Wheel, wheels.FR_Wheel)]
    if not all(map(math.isfinite, (x, y, yaw, speed, left, right))):
        raise ValueError("Non-finite CARLA measurement")
    half = ref.cfg.wheelbase_m / 2
    q = planning.State(x-half*math.cos(yaw), y-half*math.sin(yaw), yaw, speed,
                       -math.radians((left+right)/2))
    s, d, tangent = route_projection(ref.geometry.route, x, y)
    record = dict(frame=frame, x_m=x, y_m=y, yaw_rad=yaw, speed_mps=speed,
                  left_wheel_carla_deg=left, right_wheel_carla_deg=right,
                  steering_deg=math.degrees(q.steer), station_m=s, offset_m=d,
                  heading_error_deg=math.degrees(planning.wrap(yaw-tangent)),
                  edge_clearance_m=body.distance(ref.geometry.road.boundary),
                  outside_m2=body.difference(ref.geometry.road).area)
    if cone:
        cone.update(snap, ref, body, record)
    return q, record, list(body.exterior.coords)


def plan(folder, ref, q, solver, profile, frame, stats):
    candidates = curve_motion.generate(ref, q)
    boundary = ref.geometry.road.boundary
    # A measured state inside the margin must recover it over one second.
    initial = min(EDGE_MARGIN_M, planning.footprint(q, ref.cfg).distance(boundary))
    table = []
    count = 0
    for i, c in enumerate(candidates):
        clearance = c.min_edge
        # Obstacle rollouts already enforce the same road recovery constraint.
        if not c.reason and ref.obstacle is None:
            gaps = [(t, planning.footprint(state, ref.cfg).distance(boundary))
                    for t, state, *_ in c.samples[1:]]
            clearance = min(gap for _, gap in gaps)
            if any(gap < initial + (EDGE_MARGIN_M-initial)*min(1., t)
                   for t, gap in gaps):
                c.reason = "road_clearance"
        count += int(not c.reason)
        table.append(dict(candidate=i, min_edge_clearance_m=clearance, target_offset_m=c.target, preview_shift_m=c.lead,
                          status=c.reason or "feasible", graph_vertex="" if c.reason else count,
                          last_valid_station_m=c.samples[-1][2], corridor_cost="" if c.reason else c.cost))
        if ref.obstacle:
            table[-1].update(safety_cost="" if c.reason else c.safety,
                             min_obstacle_clearance_m=c.min_obstacle)
    project.save_csv(folder / "candidates.csv", table)
    stats["feasible"] = count
    if not count:
        raise ValueError("No feasible maneuver. See candidates.csv")
    built, ids = curve_motion.build_graph(ref, q, candidates)
    (folder / "graph.txt").write_text(built[-1], encoding="ascii")
    checked = curve_motion.verify_costs(ref, candidates, ids) if ref.obstacle else None
    chosen, rows, _ = curve_motion.solve(built, ids, candidates, solver, profile, checked)
    winner = candidates[chosen]
    if ref.obstacle:
        stats.update(safety_cost=winner.safety, min_planned_obstacle_clearance_m=winner.min_obstacle,
                     verified_optimal=True)
        for row, (_, state, *_) in zip(rows, winner.samples, strict=True):
            body = planning.footprint(state, ref.cfg)
            row.update(obstacle_clearance_m=body.distance(ref.obstacle.shape),
                       buffered_clearance_m=body.distance(ref.obstacle.hard),
                       edge_clearance_m=body.distance(boundary))
    stats.update(min_planned_clearance_m=table[chosen]["min_edge_clearance_m"], candidate=chosen, corridor_cost=winner.cost, planned_end_m=rows[-1]["station_m"])
    for row in rows:
        row["source_frame"] = frame
    project.save_csv(folder / "selected_trajectory.csv", rows)
    return rows


def control(q, sample, rows, times, path, center, elapsed, wheelbase, max_angle, steering_limit_deg):
    target = track.reference(rows, times, elapsed)
    x, y = sample["x_m"], sample["y_m"]
    sample.update(reference_x_m=target["x_m"], reference_y_m=target["y_m"],
                  position_error_m=math.hypot(x-target["x_m"], y-target["y_m"]),
                  path_distance_m=center.distance(Point(x, y)))
    gain = min(max_angle, math.radians(COMMAND_GAIN_DEG))
    request = track.steering(path, q.x, q.y, q.yaw, q.v, wheelbase, gain)
    if "obstacle_clearance_m" in sample:
        # Follow the next planned wheel angle with a Pure Pursuit correction.
        planned = np.interp(elapsed+DT, times, [r["steering_deg"] for r in rows])
        request = (1-PLANNED_STEER_WEIGHT)*request - PLANNED_STEER_WEIGHT*math.radians(planned)/gain
    limit = min(1., math.radians(steering_limit_deg) / max_angle)
    steer = max(-limit, min(limit, request))
    demand = max(-1., min(1., .6 * (target["speed_mps"] - q.v)))
    return dict(steer=steer, throttle=max(0., demand), brake=max(0., -demand))


def drive(carla, world, ego, ref, frame, solver, profile, overlay, root, cone=None):
    initial = frame
    log, decisions = [], []
    reason = "tracking_failure"
    report = dict(profile=profile, encounter_name=ref.geometry.report["encounter"], ego_actor_id=ego.id, start_frame=initial,
                  goal_station_m=ref.finish, timeout_s=TIMEOUT, edge_margin_m=EDGE_MARGIN_M, route=ref.geometry.report,
                  wheel_curvature_gain=WHEEL_CURVATURE_GAIN, command_gain_deg=COMMAND_GAIN_DEG,
                  solver_sha256=project.sha256(solver))
    try:
        maximum = math.radians(max(w.max_steer_angle for w in ego.get_physics_control().wheels))
        if not math.isfinite(maximum) or maximum <= 0:
            raise ValueError("Missing physical steering range")
        remaining = 0
        while True:
            reason = "tracking_failure"
            measured, row, polygon = measure(carla, world, ego, frame, ref, cone)
            q = bicycle_state(measured)
            row["model_steering_deg"] = math.degrees(q.steer)
            row.update(t_s=(frame-initial)*DT, source_frame=None, reference_frame=None, reference_x_m=None,
                       reference_y_m=None, position_error_m=None, path_distance_m=None,
                       steer=None, throttle=None, brake=None)
            if log:
                overlay.draw([(r["x_m"], r["y_m"]) for r in (log[-1], row)], (40,255,80), TIMEOUT, .14)
                row["reference_frame"] = source
                command = control(q, row, rows, times, path, center, (frame-source)*DT,
                                  ref.cfg.wheelbase_m, maximum, ref.cfg.max_abs_steering_deg)
            log.append(row)
            if cone:
                for flag in ("obstacle_intersection", "obstacle_margin_violation", "obstacle_displacement"):
                    if row[flag]:
                        reason = flag
                        raise RuntimeError(f"{flag} at frame {frame}")
            if row["outside_m2"] > ref.cfg.road_area_tolerance_m2:
                reason = "road_departure"
                raise RuntimeError("Measured vehicle footprint left the modeled road")
            if row["station_m"] >= ref.finish - 1.e-7:
                report["status"] = "goal_reached"
                break
            if row["t_s"] >= TIMEOUT:
                reason = "timeout"
                raise RuntimeError("Simulation timeout before finish")
            if remaining == 0:
                reason = "invalid_initial_state"
                source = frame
                index = len(decisions)+1
                folder = root / f"decision_{index:02d}"
                folder.mkdir()
                stats = dict(decision=index, frame=source, station_m=row["station_m"], speed_mps=q.v,
                             steering_deg=row["steering_deg"], min_planned_clearance_m=None, feasible=None, candidate=None,
                             corridor_cost=None, planned_end_m=None, commands=0)
                extra = {}
                if cone:
                    stats.update(safety_cost=None, min_planned_obstacle_clearance_m=None,
                                 verified_optimal=False, obstacle_clearance_m=row["obstacle_clearance_m"])
                    extra = dict(cone_actor_id=cone.actor.id, obstacle_polygon_cr_xy_m=list(ref.obstacle.shape.exterior.coords),
                                 hard_margin_m=cone.info["hard_margin_m"],
                                 clearance_margin_m=ref.obstacle.preferred, edge_margin_m=EDGE_MARGIN_M)
                decisions.append(stats)
                write(folder / "scenario.json", dict(encounter_name=ref.geometry.report["encounter"], observed_frame=source,
                      captured_from_carla=True, profile=profile, start_state=asdict(q), **extra,
                      measured_state=asdict(measured), wheel_curvature_gain=WHEEL_CURVATURE_GAIN,
                      measured_ego_polygon_cr_xy_m=polygon, goal_station_m=ref.finish,
                      model=asdict(replace(ref.cfg, speed_initial_mps=q.v))))
                _, invalid = ref.measure(measured)
                if invalid or q.v <= 0:
                    raise ValueError(invalid or "Non-positive forward speed")
                reason = "solver_failure"
                rows = plan(folder, ref, q, solver, profile, frame, stats)
                reason = "tracking_failure"
                times = [r["t_s"] for r in rows]
                path = LineString([(r["rear_axle_x_m"], r["rear_axle_y_m"]) for r in rows])
                center = LineString([(r["x_m"], r["y_m"]) for r in rows])
                remaining = min(INTERVAL, round(times[-1]/DT))
                if remaining < 1:
                    raise ValueError("Trajectory shorter than one physics tick")
                overlay.draw(list(center.coords), (0,225,255), remaining*DT, .10)
                # Preserve the incoming segment's tracking error at the switch.
                if row["reference_frame"] is None:
                    row["reference_frame"] = source
                    command = control(q, row, rows, times, path, center, 0., ref.cfg.wheelbase_m, maximum, ref.cfg.max_abs_steering_deg)
                else:
                    command = control(q, dict(row), rows, times, path, center, 0., ref.cfg.wheelbase_m, maximum, ref.cfg.max_abs_steering_deg)
                details = (f" | cone gap {row['obstacle_clearance_m']:.3f} m | "
                           f"safety {stats['safety_cost']:.4f} | corridor {stats['corridor_cost']:.4f}"
                           if cone else "")
                print(f"Frame {frame} | station {row['station_m']:.2f} m | {q.v:.3f} m/s | "
                      f"steering {row['steering_deg']:.2f} deg | {stats['feasible']} feasible | "
                      f"candidate {stats['candidate']}{details}", flush=True)
            if world.get_snapshot().frame != frame:
                raise RuntimeError("Another client advanced CARLA during planning")
            ego.apply_control(carla.VehicleControl(**command))
            row.update(command, source_frame=source)
            stats["commands"] += 1
            following = world.tick(12.)
            if following != frame+1:
                raise RuntimeError("Unexpected CARLA tick during control")
            remaining -= 1
            frame = following
            time.sleep(DT)
    except BaseException as exc:
        if decisions and decisions[-1]["feasible"] == 0:
            reason = "no_feasible_candidates"
        report.update(status=reason, error=str(exc), failure_frame=frame)
        raise
    finally:
        if log:
            project.save_csv(root / "tracking.csv", log)
            report.update(min_measured_clearance_m=min(r["edge_clearance_m"] for r in log),
                          terminal_frame=log[-1]["frame"], duration_s=log[-1]["t_s"],
                          final_station_m=log[-1]["station_m"],
                          actual_route_progress_m=log[-1]["station_m"]-log[0]["station_m"])
            for field in ("position_error_m", "path_distance_m", "offset_m", "heading_error_deg",
                          "steering_deg", "outside_m2"):
                report["max_abs_"+field] = max((abs(r[field]) for r in log if r[field] is not None),
                                                default=None)
        if cone and log:
            nearest = min(log, key=lambda r: r["obstacle_clearance_m"])
            report.update(planned_steer_weight=PLANNED_STEER_WEIGHT, cone_actor_id=cone.actor.id, hard_margin_m=cone.info["hard_margin_m"],
                          preferred_clearance_m=cone.info["clearance_margin_m"],
                          min_obstacle_clearance_m=nearest["obstacle_clearance_m"],
                          min_buffered_clearance_m=min(r["buffered_clearance_m"] for r in log),
                          closest_frame=nearest["frame"], closest_station_m=nearest["station_m"],
                          signed_centerline_offset_at_min_clearance_m=nearest["offset_m"],
                          max_cone_drift_m=max(r["cone_drift_m"] for r in log),
                          sampled_intersection=any(r["obstacle_intersection"] for r in log),
                          hard_margin_violation=any(r["obstacle_margin_violation"] for r in log),
                          verified_decisions=sum(d["verified_optimal"] for d in decisions))
            # Integrate executed samples only. Planned horizons overlap each other.
            for field, key in (("realized_safety_cost", "clearance_deficit_m"),
                               ("realized_corridor_cost", "squared_offset_m2")):
                report[field] = math.fsum((b["t_s"]-a["t_s"])*(a[key]+b[key])/2
                                          for a,b in zip(log,log[1:]))
        if decisions:
            project.save_csv(root / "decisions.csv", decisions)
        report.update(decisions=len(decisions), commands=sum(d["commands"] for d in decisions),
                      min_feasible_candidates=min((d["feasible"] for d in decisions
                                                   if d["feasible"] is not None), default=None))
        write(root / "summary.json", report)
        print(json.dumps({k:v for k,v in report.items() if k != "route"}, indent=2))
        print("Curved run results |", root)
    return root


def run(solver, profile, name=NAME):
    import carla
    geometry = route_preview.build_route(name)
    cfg = planning.model_from_dict(project.load("encounter")["model"])
    start = view.Pose(*geometry.route[0][1:], geometry.samples[0]["yaw_rad"])
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(12.)
    if {client.get_client_version().strip(), client.get_server_version().strip()} != {"0.9.16"}:
        raise RuntimeError("CARLA 0.9.16 client and server required")
    world = client.get_world()
    view._preflight(world)
    z = view._road_z(world, carla, start)
    with ExitStack() as cleanup:
        cleanup.callback(world.apply_settings, world.get_settings())
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        spectator = world.get_spectator()
        cleanup.callback(spectator.set_transform, spectator.get_transform())
        cone = None
        if name == "curved_obstacle":
            cone = LiveCone(carla, world, geometry, cleanup)
        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        ego = world.try_spawn_actor(bp, view._transform(carla, start, z+.5))
        if ego is None:
            raise RuntimeError("Could not spawn the Tesla at route start")
        cleanup.callback(ego.destroy)
        bbox = ego.bounding_box
        ego.set_transform(view._transform(carla, start, z+.5, bbox))
        cfg = replace(cfg, length_m=2*bbox.extent.x, width_m=2*bbox.extent.y)
        ref = curve_motion.Reference(geometry, cfg)
        stable = 0
        for i in range(120):
            frame = world.tick(12.)
            v = ego.get_velocity()
            stable = stable+1 if i >= 12 and math.hypot(v.x, v.y, v.z) < .05 else 0
            if stable >= 10:
                break
        else:
            raise RuntimeError("Vehicle did not settle at route start")
        state, row, _ = measure(carla, world, ego, frame, ref)
        if (math.hypot(row["x_m"]-start.x, row["y_m"]-start.y) > .05 or
                abs(planning.wrap(state.yaw-start.yaw)) > math.radians(.5) or ego.get_control().hand_brake):
            raise RuntimeError("Unexpected settled position, heading or handbrake")
        overlay = Overlay(carla, world, geometry, spectator, z)
        root = project.next_run("planning_to_goal_"+name)
        root.mkdir(parents=True)
        print(f"Curved driving | yaw gain {WHEEL_CURVATURE_GAIN:.2f} | edge margin {EDGE_MARGIN_M:.2f} m | {profile} | finish {ref.finish:.3f} m | {root}", flush=True)
        if cone:
            print(f"Live obstacle planning | planned steering weight {PLANNED_STEER_WEIGHT:.2f} | "
                  f"hard margin {cone.info['hard_margin_m']:.2f} m | preferred {cone.info['clearance_margin_m']:.2f} m")
            cone.draw(overlay)
        direction = ego.get_transform().get_forward_vector()
        ego.set_target_velocity(carla.Vector3D(4.*direction.x, 4.*direction.y, 4.*direction.z))
        return drive(carla, world, ego, ref, world.tick(12.), solver, profile, overlay, root, cone)
