"""Track one archived planning trajectory with the Town01 vehicle physics enabled."""
import argparse
import csv
import json
import math
import time
from bisect import bisect_right
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory

from shapely.geometry import LineString, MultiPoint, Point, Polygon

from . import carla_view as view
from . import project
from .geometry import route_projection

DT = 0.05


def load_plan(folder):
    scenario = json.loads((folder / "scenario.json").read_text(encoding="utf-8"))
    frame = int(scenario["observed_frame"])
    source = folder / f"safety_first_frame_{frame}.csv"
    fields = ("t_s", "x_m", "y_m", "rear_axle_x_m", "rear_axle_y_m",
              "yaw_rad", "speed_mps", "station_m")
    rows = []
    with source.open(newline="", encoding="utf-8-sig") as stream:
        for raw in csv.DictReader(stream):
            if int(raw["source_frame"]) != frame or raw["profile"] != "safety_first":
                raise ValueError("CSV profile or source frame disagrees with the selected decision")
            row = {key: float(raw[key]) for key in fields}
            if not all(map(math.isfinite, row.values())):
                raise ValueError("Non-finite trajectory sample")
            rows.append(row)
    times = [row["t_s"] for row in rows]
    if len(rows) < 2 or times[0] != 0 or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Expected a strictly increasing trajectory starting at zero")
    if abs(times[-1] / DT - round(times[-1] / DT)) > 1e-6:
        raise ValueError("Final trajectory time is off the controller tick grid")
    center = Polygon(scenario["measured_ego_polygon_cr_xy_m"]).centroid
    if center.distance(Point(rows[0]["x_m"], rows[0]["y_m"])) > 0.10:
        raise ValueError("First CSV position disagrees with the recorded ego footprint")
    return scenario, source, rows, times


def reference(rows, times, t):
    i = min(bisect_right(times, t) - 1, len(rows) - 2)
    a, b = rows[i:i+2]
    u = (t - times[i]) / (times[i+1] - times[i])
    out = {k: a[k] + u*(b[k]-a[k]) for k in ("x_m", "y_m", "speed_mps")}
    angle = b["yaw_rad"] - a["yaw_rad"]
    out["yaw_rad"] = a["yaw_rad"] + u * math.atan2(math.sin(angle), math.cos(angle))
    return out


def steering(path, x, y, yaw, speed, wheelbase, max_angle):
    rear = Point(x, y)
    station = path.project(rear)
    ahead = station + max(2.0, 0.8 * speed)
    target = path.interpolate(min(ahead, path.length))
    dx, dy = target.x-x, target.y-y
    if ahead > path.length:
        # Continue the final tangent for steering through the last timed sample.
        a, b = path.coords[-2:]
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        dx += (ahead-path.length)*math.cos(heading)
        dy += (ahead-path.length)*math.sin(heading)
    lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
    angle = math.atan2(2*wheelbase*lateral, max(dx*dx+dy*dy, 1e-9))
    return max(-1.0, min(1.0, -angle/max_angle))


def follow_segment(carla, world, ego, route, decision, frame, steps):
    """Issue one control per tick, then measure the terminal state without advancing."""
    scenario, rows = decision
    times = [r["t_s"] for r in rows]
    if steps * DT > times[-1] + 1e-7:
        raise ValueError("Control segment exceeds the reference horizon")
    rear_path = LineString([(r["rear_axle_x_m"], r["rear_axle_y_m"]) for r in rows])
    center_path = LineString([(r["x_m"], r["y_m"]) for r in rows])
    obstacle = Polygon(scenario["obstacle_polygon_cr_xy_m"])
    wheelbase = scenario["model"]["wheelbase_m"]
    max_angle = math.radians(max(w.max_steer_angle for w in ego.get_physics_control().wheels))
    if max_angle <= 0:
        raise ValueError("Vehicle has no steering range")
    last = None
    log = []
    for k in range(steps+1):
        snap = world.get_snapshot()
        if snap.frame != frame:
            raise RuntimeError("Unexpected tick during tracking")
        actor = snap.find(ego.id)
        tf = actor.get_transform()
        corners = ego.bounding_box.get_world_vertices(tf)
        body = MultiPoint([(p.x, -p.y) for p in corners]).convex_hull
        x, y = body.centroid.coords[0]
        yaw = -math.radians(tf.rotation.yaw)
        velocity = actor.get_velocity()
        v = velocity.x*math.cos(yaw) - velocity.y*math.sin(yaw)
        ref = reference(rows, times, k*DT)
        point = Point(x,y)
        foot = center_path.project(point)
        a = center_path.interpolate(max(0, foot-.01))
        b = center_path.interpolate(min(center_path.length, foot+.01))
        tangent = math.atan2(b.y-a.y,b.x-a.x)
        nearest = center_path.interpolate(foot)
        lateral = -(x-nearest.x)*math.sin(tangent)+(y-nearest.y)*math.cos(tangent)
        item = dict(t_s=k*DT, frame=frame, source_frame=scenario["observed_frame"], x_m=x, y_m=y, yaw_rad=yaw, speed_mps=v,
                    reference_x_m=ref["x_m"], reference_y_m=ref["y_m"],
                    reference_yaw_rad=ref["yaw_rad"], reference_speed_mps=ref["speed_mps"],
                    station_m=route_projection(route,x,y)[0], lateral_error_m=lateral,
                    position_error_m=math.hypot(x-ref["x_m"], y-ref["y_m"]),
                    clearance_m=body.distance(obstacle), intersects=body.intersects(obstacle),
                    steer=None, throttle=None, brake=None)
        log.append(item)
        pose = view.Pose(x,y,yaw)
        if last is not None:
            view._draw(world, carla, [last,pose], (255,145,25),times[-1]+2)
        last = pose
        finish = scenario.get("goal_station_m")
        if k == steps or (finish is not None and item["station_m"] >= finish):
            break
        steer = steering(rear_path, x-wheelbase/2*math.cos(yaw), y-wheelbase/2*math.sin(yaw),
                         yaw, v, wheelbase, max_angle)
        demand = max(-1., min(1., .6*(ref["speed_mps"]-v)))
        throttle, brake = max(0., demand), max(0., -demand)
        ego.apply_control(carla.VehicleControl(steer=steer, throttle=throttle, brake=brake))
        item.update(steer=steer, throttle=throttle, brake=brake)
        next_frame = world.tick(12.)
        if next_frame != frame+1:
            raise RuntimeError("Another client advanced the tracking frame")
        frame = next_frame
        time.sleep(DT)
    return log


def track(folder):
    import carla

    scenario, source, rows, times = load_plan(folder)
    route, _, _ = project.assets()
    start = view.Pose(rows[0]["x_m"], rows[0]["y_m"], rows[0]["yaw_rad"])
    poses = [view.Pose(r["x_m"], r["y_m"], r["yaw_rad"]) for r in rows]
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(12.)
    if {client.get_client_version().strip(), client.get_server_version().strip()} != {"0.9.16"}:
        raise RuntimeError("CARLA 0.9.16 client and server required")
    world = client.get_world()
    view._preflight(world)
    with ExitStack() as cleanup:
        old = world.get_settings()
        cleanup.callback(world.apply_settings, old)
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        spectator = world.get_spectator()
        cleanup.callback(spectator.set_transform, spectator.get_transform())

        def spawn(blueprint, pose, z):
            bp = world.get_blueprint_library().find(blueprint)
            actor = world.try_spawn_actor(bp, view._transform(carla, pose, z))
            if actor is None:
                raise RuntimeError(f"Could not spawn {blueprint}")
            cleanup.callback(actor.destroy)
            return actor

        z = view._road_z(world, carla, start)
        ego = spawn("vehicle.tesla.model3", start, z+.5)
        ego.set_transform(view._transform(carla, start, z+.5, ego.bounding_box))
        cone_pose = view.Pose(*scenario["obstacle_center_cr_xy_m"], 0.)
        cz = view._road_z(world, carla, cone_pose)
        cone = spawn("static.prop.constructioncone", cone_pose, cz+2)
        box = cone.bounding_box
        cone.set_transform(view._transform(carla, cone_pose, cz+.02-box.location.z+box.extent.z, box))
        cone.set_simulate_physics(False)
        for _ in range(30):
            world.tick(12.)
        spectator.set_transform(view._camera(carla, poses[len(poses)//2], z, True))
        view._draw(world, carla, poses, (30,210,255), times[-1]+2)
        direction = ego.get_transform().get_forward_vector()
        speed = scenario["start_state"]["v"]
        ego.set_target_velocity(carla.Vector3D(direction.x*speed, direction.y*speed, direction.z*speed))
        frame = world.tick(12.)
        log = follow_segment(carla, world, ego, route, (scenario, rows), frame, round(times[-1]/DT))
    summary = dict(source_csv=str(source.resolve()), source_frame=scenario["observed_frame"],
                   duration_s=log[-1]["t_s"], start_position_error_m=log[0]["position_error_m"],
                   start_speed_difference_mps=log[0]["speed_mps"]-rows[0]["speed_mps"],
                   planned_progress_m=rows[-1]["station_m"]-rows[0]["station_m"],
                   actual_progress_m=log[-1]["station_m"]-log[0]["station_m"],
                   max_abs_lateral_error_m=max(abs(r["lateral_error_m"]) for r in log),
                   final_position_error_m=log[-1]["position_error_m"],
                   min_sampled_clearance_m=min(r["clearance_m"] for r in log),
                   sampled_intersection=any(r["intersects"] for r in log))
    dest = project.next_run("planning_tracking")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dest.parent) as staging:
        result = Path(staging)/"result"
        result.mkdir()
        project.save_csv(result/"tracking.csv", log)
        (result/"summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        result.rename(dest)
    print(json.dumps(summary, indent=2))
    print("Tracking completed |", dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Folder containing the recorded decision")
    track(parser.parse_args().folder)
