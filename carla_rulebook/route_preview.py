"""Build a route from connected lanelet boundaries and preview it in CARLA."""
import argparse
from contextlib import ExitStack, contextmanager
from bisect import bisect_right
from dataclasses import dataclass
import json
import math
import time
import xml.etree.ElementTree as ET

from shapely.geometry import LineString, Polygon, Point, MultiPoint

from . import geometry, project


@dataclass
class RouteGeometry:
    route: list
    road: Polygon
    samples: list
    report: dict


def midpoint(a, b):
    return ((a[0]+b[0])/2, (a[1]+b[1])/2)


def heading(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def angle_deg(delta):
    return math.degrees(math.atan2(math.sin(delta), math.cos(delta)))


def read_chain(path, ids):
    elements = {int(e.attrib["id"]): e for e in ET.parse(path).getroot()
                if geometry._name(e.tag) == "lanelet" and int(e.attrib["id"]) in ids}
    chain = []
    joins = []
    for index, lane_id in enumerate(ids):
        if lane_id not in elements:
            raise ValueError(f"Missing lanelet {lane_id}")
        lane = elements[lane_id]
        types = {e.text for e in lane if geometry._name(e.tag) == "laneletType"}
        if "urban" not in types or "sidewalk" in types:
            raise ValueError(f"Expected an urban driving lanelet at {lane_id}")
        left, right = [geometry._points(geometry._child(lane, side))
                       for side in ("leftBound", "rightBound")]
        if len(left) != len(right) or len(left) < 2:
            raise ValueError(f"Unpaired boundary samples on lanelet {lane_id}")
        if not Polygon(left + right[::-1]).is_valid:
            raise ValueError(f"Invalid lanelet polygon at {lane_id}")
        section = list(zip(left, right))
        if index:
            previous = ids[index-1]
            for src, relation, dest in ((previous, "successor", lane_id),
                                        (lane_id, "predecessor", previous)):
                if not any(geometry._name(e.tag) == relation and int(e.get("ref")) == dest
                           for e in elements[src]):
                    raise ValueError(f"Missing {relation} from {src} to {dest}")
            a, b = chain[-1][-1], section[0]
            gaps = [math.dist(x, y) for x, y in zip(a, b)]
            incoming = heading(midpoint(*chain[-1][-2]), midpoint(*a))
            outgoing = heading(midpoint(*b), midpoint(*section[1]))
            turn = abs(angle_deg(outgoing-incoming))
            joins.append(dict(lanelets=[previous, lane_id], boundary_gaps_m=gaps,
                              heading_change_deg=turn))
            if max(gaps) > 0.001 or turn > 5:
                raise ValueError(f"Discontinuous lanelet join: {joins[-1]}")
            # Share a single cross-section at sub-millimetre export seams.
            chain[-1][-1] = section[0] = tuple(midpoint(x, y) for x, y in zip(a, b))
        chain.append(section)
    return chain, joins


def straight_route(name, config):
    """Keep the original straight planner's station coordinates and full road polygon."""
    original, (road, _), hashes = project.assets()
    finish = config["goal_station_m"]
    ids = config["lanelet_ids"]
    if ids != [38, 40] or config["map"] != "Town01" or not 0 < finish <= original[-1][0]:
        raise ValueError("Expected the Town01 straight approach and a valid finish")
    chain, joins = read_chain(project.DATA / "road.xml", ids)
    # Project the actual XML cross-sections onto the same reference used by capture.
    sections = chain[0] + chain[1][1:]
    stations = [geometry.route_projection(original, *midpoint(*pair))[0] for pair in sections]
    if (stations[0] > 1e-5 or finish > stations[-1]
            or any(a >= b for a, b in zip(stations, stations[1:]))):
        raise ValueError("Lane boundaries do not span the straight route in order")
    route = [row for row in original if row[0] < finish]
    route.append((finish, *geometry.pose_at(original, finish)[:2]))
    samples = []
    widths = []
    outside = 0.
    model = project.load("encounter")["model"]
    for step in range(math.ceil(finish*10)+1):
        s = min(step/10, finish)
        x, y, yaw = geometry.pose_at(route, s)
        body = geometry.vehicle_rectangle(x, y, yaw, model["length_m"], model["width_m"])
        outside = max(outside, body.difference(road).area)
        if step % 5 and s < finish:
            continue
        i = max(0, min(bisect_right(stations, s)-1, len(stations)-2))
        u = (s-stations[i])/(stations[i+1]-stations[i])
        l, r = [tuple(a+u*(b-a) for a,b in zip(p,q))
                for p,q in zip(sections[i], sections[i+1])]
        widths.append(math.dist(l, r))
        samples.append(dict(station_m=s, x_m=x, y_m=y, yaw_rad=yaw,
                            left_x_m=l[0], left_y_m=l[1], right_x_m=r[0], right_y_m=r[1]))
    if outside > model["road_area_tolerance_m2"]:
        raise ValueError("Centered vehicle leaves the modeled road")
    report = dict(encounter=name, map=config["map"], lanelet_ids=ids, joins=joins,
                  start_station_m=0., finish_station_m=finish, min_width_m=min(widths),
                  max_centered_footprint_outside_m2=outside, status="offline_targets_only", **hashes)
    data = RouteGeometry(route, road, samples, report)
    specs = config["obstacles"]
    if len(specs) < 2 or len({o["name"] for o in specs}) != len(specs):
        raise ValueError("Expected at least two uniquely named cones")
    for i, spec in enumerate(specs):
        if (not spec["name"] or spec["blueprint"] != "static.prop.constructioncone"
                or not math.isfinite(spec["offset_m"])
                or (i and (spec["station_m"] <= specs[i-1]["station_m"]
                            or spec["offset_m"] * specs[i-1]["offset_m"] >= 0))):
            raise ValueError("Cones must alternate sides in increasing station order")
    report["obstacles"] = [obstacle_target(data, spec) for spec in specs]
    return data


def build_route(name="curved_encounter"):
    if not name.isidentifier():
        raise ValueError("Use an encounter name without a file extension")
    config = json.loads((project.HERE / "encounters" / (name+".json")).read_text(encoding="utf-8"))
    if name == "staggered_obstacles":
        return straight_route(name, config)
    ids = config["lanelet_ids"]
    if len(ids) < 3 or len(set(ids)) != len(ids):
        raise ValueError("Expected distinct approach, turn and exit lanelets")
    path = project.DATA / "road.xml"
    if project.sha256(path) != project.MAP_HASH:
        raise ValueError(f"Canonical input data SHA256 mismatch: {path}")
    chain, joins = read_chain(path, ids)
    sections = [chain[0][0]]
    stations = [0.]
    ends = []
    for lane in chain:
        for pair in lane[1:]:
            distance = math.dist(midpoint(*sections[-1]), midpoint(*pair))
            if not math.isfinite(distance) or distance < 1e-6:
                raise ValueError("Degenerate centerline segment")
            sections.append(pair)
            stations.append(stations[-1]+distance)
        ends.append(stations[-1])
    start = ends[0]-config["approach_m"]
    finish = ends[-2]+config["exit_m"]
    if not 0 <= start < ends[0] < ends[-2] < finish <= ends[-1]:
        raise ValueError("Approach or exit extends outside the lanelet chain")

    # Use the full road so the vehicle can straddle either endpoint of the route.
    left, right = zip(*sections)
    road = Polygon(left + right[::-1])
    if not road.is_valid:
        raise ValueError("Combined driving corridor is invalid")

    def cross_section(s):
        i = min(bisect_right(stations, s)-1, len(stations)-2)
        u = (s-stations[i])/(stations[i+1]-stations[i])
        return [tuple(x+u*(y-x) for x,y in zip(a,b))
                for a,b in zip(sections[i], sections[i+1])]

    selected = [start] + [s for s in stations if start < s < finish] + [finish]
    bounds = [cross_section(s) for s in selected]
    route = [(s-start, *midpoint(*pair)) for s,pair in zip(selected, bounds)]
    if not road.covers(LineString([r[1:] for r in route])):
        raise ValueError("The reference line leaves the selected road")
    model = project.load("encounter")["model"]
    samples = []
    for i, ((s,x,y), (l,r)) in enumerate(zip(route, bounds)):
        yaw = heading(route[max(0,i-1)][1:], route[min(len(route)-1,i+1)][1:])
        samples.append(dict(station_m=s, x_m=x, y_m=y, yaw_rad=yaw,
                            left_x_m=l[0], left_y_m=l[1], right_x_m=r[0], right_y_m=r[1]))
    outside = 0.
    for i in range(math.ceil(route[-1][0]/0.1)+1):
        pose = geometry.pose_at(route, min(i*0.1, route[-1][0]))
        shape = geometry.vehicle_rectangle(*pose, model["length_m"], model["width_m"])
        outside = max(outside, shape.difference(road).area)
    if outside > model["road_area_tolerance_m2"]:
        raise ValueError(f"Centered vehicle exceeds road by up to {outside:.6f} square metres")
    report = dict(encounter=name, map=config["map"], lanelet_ids=ids, joins=joins,
                  start_station_m=0., turn_entry_m=ends[0]-start, turn_exit_m=ends[-2]-start,
                  finish_station_m=finish-start, heading_change_deg=angle_deg(
                      samples[-1]["yaw_rad"]-samples[0]["yaw_rad"]),
                  min_width_m=min(math.dist(l,r) for l,r in bounds),
                  max_centered_footprint_outside_m2=outside, map_sha256=project.MAP_HASH)
    data = RouteGeometry(route, road, samples, report)
    if "obstacle" in config:
        report["obstacle"] = obstacle_target(data, config["obstacle"])
    return data


def other_lanelets(shape, selected):
    hits = []
    for lane in ET.parse(project.DATA / "road.xml").getroot():
        if geometry._name(lane.tag) != "lanelet" or int(lane.get("id")) in selected:
            continue
        left, right = [geometry._points(geometry._child(lane, side))
                       for side in ("leftBound", "rightBound")]
        if len(left) >= 2 and len(right) >= 2 and Polygon(left + right[::-1]).intersects(shape):
            hits.append(int(lane.get("id")))
    return sorted(hits)


def obstacle_target(data, spec):
    s, offset = spec["station_m"], spec["offset_m"]
    if not (0 < s < data.route[-1][0] and math.isfinite(offset)
            and 0 < spec["hard_margin_m"] < 2 and 0 < spec["clearance_margin_m"] < 10):
        raise ValueError("Invalid obstacle station, offset or margins")
    x, y = geometry.world_xy(data.route, s, offset)
    station, lateral, yaw = geometry.route_projection(data.route, x, y)
    if math.hypot(station-s, lateral-offset) > .01:
        raise ValueError("Ambiguous projection of the cone onto the route")
    point = Point(x, y)
    if data.road.covers(point):
        raise ValueError("Expected the cone center outside the selected corridor")
    return dict(spec, requested_cr_xy_m=[x, y], requested_carla_xy_m=[x, -y],
                road_yaw_cr_rad=yaw, center_to_corridor_m=point.distance(data.road),
                other_lanelets_at_center=other_lanelets(point, data.report["lanelet_ids"]),
                status="offline_target_only")


@dataclass(frozen=True)
class ConeBox:
    center: tuple
    size: tuple
    yaw_deg: float


def local_cone_box(box):
    """Freeze the local dimensions before changing the static prop's orientation."""
    center = tuple(float(getattr(box.location, k)) for k in "xyz")
    size = tuple(2*float(getattr(box.extent, k)) for k in "xyz")
    rotation = box.rotation
    if not all(math.isfinite(v) for v in (*center, *size, rotation.yaw, rotation.pitch, rotation.roll)):
        raise ValueError("Non-finite local cone box")
    if max(abs(rotation.pitch), abs(rotation.roll)) > .1:
        raise ValueError("Expected an upright local cone box")
    # The construction cone has a square base. Never use a collapsed local box.
    if not all(0 < v <= 2 for v in size) or min(size[:2]) < .9*max(size[:2]):
        raise ValueError(f"Unexpected construction cone dimensions at zero yaw: {size}")
    return ConeBox(center, size, float(rotation.yaw))


def cone_footprint(local, tf):
    """Project the upright local rectangle into CommonRoad coordinates."""
    if max(abs(tf.rotation.pitch), abs(tf.rotation.roll)) > .1:
        raise RuntimeError("Cone tilted; upright footprint assumption failed")
    a = math.radians(tf.rotation.yaw)
    bx, by, bz = local.center
    cx = tf.location.x + bx*math.cos(a) - by*math.sin(a)
    cy = tf.location.y + bx*math.sin(a) + by*math.cos(a)
    length, width, height = local.size
    yaw = -(a + math.radians(local.yaw_deg))
    shape = geometry.vehicle_rectangle(cx, -cy, yaw, length, width)
    sides = [math.dist(p, q) for p, q in zip(shape.exterior.coords, list(shape.exterior.coords)[1:])]
    if (not shape.is_valid or not math.isclose(shape.area, length*width, abs_tol=1e-9)
            or any(abs(v-w) > 1e-7 for v,w in zip(sorted(sides), sorted([length,width]*2)))):
        raise RuntimeError("Local cone dimensions changed under rotation")
    return shape, tf.location.z + bz - height/2


def compare_vertices(box, tf, shape):
    vertices = box.get_world_vertices(tf)
    points = [(float(p.x), -float(p.y)) for p in vertices]
    raw = MultiPoint(points).convex_hull
    gap = shape.hausdorff_distance(raw) if not raw.is_empty else None
    return dict(actor_yaw_carla_deg=tf.rotation.yaw,
                reported_dimensions_m=[2*box.extent.x, 2*box.extent.y, 2*box.extent.z],
                world_vertices_cr_xy_m=points, world_vertices_area_m2=raw.area,
                hausdorff_distance_m=gap,
                agrees=gap is not None and gap <= .002 and abs(raw.area-shape.area) <= .001)


def observe_cone(world, cone, local, comparison=None):
    snapshot = world.wait_for_tick(5.)
    actor = snapshot.find(cone.id)
    if actor is None:
        raise RuntimeError("Cone missing from CARLA snapshot")
    tf = actor.get_transform()
    shape, base = cone_footprint(local, tf)
    if comparison is not None:
        comparison.update(compare_vertices(cone.bounding_box, tf, shape))
    return snapshot.frame, shape, base


@contextmanager
def placed_cone(carla, world, data, info):
    x, y = info["requested_cr_xy_m"]
    yaw = -info["road_yaw_cr_rad"]
    wp = world.get_map().get_waypoint(carla.Location(x, -y, 1.), project_to_road=True,
                                      lane_type=carla.LaneType.Driving)
    if wp is None:
        raise RuntimeError("No driving waypoint at cone")
    z = wp.transform.location.z
    bp = world.get_blueprint_library().find(info["blueprint"])
    rotation = carla.Rotation(yaw=math.degrees(yaw))
    print("Cone geometry | zero-yaw reference and rotated footprint", flush=True)
    cone = world.try_spawn_actor(bp, carla.Transform(carla.Location(x, -y, z+3.), carla.Rotation()))
    if cone is None:
        raise RuntimeError("Cone spawn failed")
    try:
        local = local_cone_box(cone.bounding_box)
        length, width, height = local.size
        initial = {}
        info.update(footprint_source="local_box_with_measured_actor_pose",
                    local_dimensions_m=list(local.size), local_center_m=list(local.center),
                    local_yaw_deg=local.yaw_deg, local_area_m2=length*width,
                    zero_yaw_comparison=initial)
        observe_cone(world, cone, local, initial)
        if abs(angle_deg(math.radians(initial["actor_yaw_carla_deg"]))) > .1 or not initial["agrees"]:
            raise RuntimeError("Zero-yaw cone reference disagrees with CARLA vertices")
        bx, by, bz = local.center
        origin = carla.Location(x-bx*math.cos(yaw)+by*math.sin(yaw),
                                -y-bx*math.sin(yaw)-by*math.cos(yaw),
                                z+.02-bz+height/2)
        cone.set_transform(carla.Transform(origin, rotation))
        time.sleep(.8)
        rotated = {}
        frame, shape, base = observe_cone(world, cone, local, rotated)
        yaw_error = abs(angle_deg(math.radians(rotated["actor_yaw_carla_deg"])-yaw))
        info.update(rotated_comparison=rotated, yaw_error_deg=yaw_error,
                    reconstructed_area_m2=shape.area,
                    area_error_m2=abs(shape.area-length*width))
        print(f"Cone base {length:.4f} x {width:.4f} m | local {length*width:.6f} m2 | "
              f"rotated {shape.area:.6f} m2 | CARLA vertices {rotated['world_vertices_area_m2']:.6f} m2")
        if yaw_error > .1:
            raise RuntimeError("Cone did not reach the requested orientation")
        if not rotated["agrees"]:
            print("WARNING: rotated CARLA vertices disagree. Inspect rotated_comparison in summary.json.")
        center = shape.centroid
        s, d, _ = geometry.route_projection(data.route, center.x, center.y)
        error = math.hypot(center.x-x, center.y-y)
        hard = shape.buffer(info["hard_margin_m"])
        preferred = hard.buffer(info["clearance_margin_m"])
        hits = other_lanelets(shape, data.report["lanelet_ids"])
        info.update(status="measuring", actor_id=cone.id, first_frame=frame,
                    measured_cr_xy_m=[center.x, center.y], measured_station_m=s,
                    measured_offset_m=d, placement_error_m=error, base_above_waypoint_m=base-z,
                    measured_polygon_cr_xy_m=list(shape.exterior.coords),
                    footprint_to_corridor_m=shape.distance(data.road),
                    hard_region_to_corridor_m=hard.distance(data.road),
                    preferred_overlap_m2=preferred.intersection(data.road).area,
                    other_lanelets_touching_cone=hits)
        if error > .02 or math.hypot(s-info["station_m"], d-info["offset_m"]) > .03:
            raise RuntimeError("Measured cone placement differs from target")
        if abs(base-z) > .10 or hard.intersects(data.road) or not preferred.intersects(data.road):
            raise RuntimeError("Check cone height or clearance regions against the selected road")
        print(f"Cone | station {s:.3f} m | offset {d:+.3f} m | other lanelets {hits}", flush=True)
        yield cone, local, shape, base, hard, preferred
    finally:
        if not cone.destroy():
            raise RuntimeError("CARLA did not confirm cone removal")


def draw_cone(carla, world, shape, base, hard, preferred, seconds, label):
    center = shape.centroid
    for region, rgb in [(preferred,(185,45,255)), (hard,(255,25,25)), (shape,(255,130,0))]:
        ring = [carla.Location(px,-py,base+.25) for px,py in region.exterior.coords]
        for a,b in zip(ring,ring[1:]):
            world.debug.draw_line(a,b,thickness=.055,color=carla.Color(*rgb),life_time=seconds+.5)
    world.debug.draw_string(carla.Location(center.x,-center.y,base+1.),label,
                            draw_shadow=True,color=carla.Color(255,135,0),life_time=seconds+.5)


def preview_cone(carla, world, data, seconds):
    from . import carla_view
    carla_view._preflight(world)
    info = data.report["obstacle"]
    with placed_cone(carla, world, data, info) as (cone, local, shape, base, hard, preferred):
        draw_cone(carla, world, shape, base, hard, preferred, seconds, "CONE")
        end = time.monotonic()+seconds
        drift = 0.
        count = 1
        while time.monotonic() < end:
            last, current, height = observe_cone(world, cone, local)
            count += 1
            drift = max(drift, shape.hausdorff_distance(current), abs(height-base))
            info.update(last_frame=last, observations=count, max_footprint_or_height_drift_m=drift)
            if drift > .02:
                raise RuntimeError("Cone moved more than 2 cm during preview")
        if count < 3:
            raise RuntimeError("Too few cone measurements")
        info["status"] = "stationary"


def preview_staggered(carla, world, data, seconds, draw_route):
    """Hold all actors together, then measure all footprints on each common snapshot."""
    from . import carla_view
    carla_view._preflight(world)
    report = data.report
    report["status"] = "placing"
    with ExitStack() as stack:
        placed = []
        for info in report["obstacles"]:
            cone, local, shape, base, hard, preferred = stack.enter_context(
                placed_cone(carla, world, data, info))
            if not info["rotated_comparison"]["agrees"]:
                raise RuntimeError(f"{info['name']} rotated footprint disagrees with CARLA")
            if any(hard.intersects(other[5]) for other in placed):
                raise RuntimeError("Cone hard exclusion regions overlap")
            placed.append((info, cone, local, shape, base, hard, preferred))
        if len({row[1].id for row in placed}) != len(placed):
            raise RuntimeError("Expected distinct cone actors")
        draw_route()
        for info, cone, local, shape, base, hard, preferred in placed:
            draw_cone(carla, world, shape, base, hard, preferred, seconds, info["name"].upper())
            info.update(placement_frame=info["first_frame"], max_footprint_or_height_drift_m=0.)
            print(f"{info['name']} | actor {cone.id} | hard gap {info['hard_region_to_corridor_m']:.3f} m"
                  f" | preferred overlap {info['preferred_overlap_m2']:.3f} m2", flush=True)
        report["status"] = "measuring"
        count = 0
        start = time.monotonic()
        while time.monotonic()-start < seconds:
            snapshot = world.wait_for_tick(5.)
            if snapshot is None or (count and snapshot.frame <= report["last_frame"]):
                raise RuntimeError("Expected an advancing CARLA snapshot")
            for info, cone, local, shape, base, _, _ in placed:
                actor = snapshot.find(cone.id)
                if actor is None:
                    raise RuntimeError(f"{info['name']} missing at frame {snapshot.frame}")
                current, height = cone_footprint(local, actor.get_transform())
                drift = max(info["max_footprint_or_height_drift_m"],
                            shape.hausdorff_distance(current), abs(height-base))
                info.update(last_frame=snapshot.frame, observations=count+1,
                            max_footprint_or_height_drift_m=drift)
                if not count:
                    info.update(first_frame=snapshot.frame,
                                common_frame_polygon_cr_xy_m=list(current.exterior.coords))
                if not math.isfinite(drift) or drift > .02:
                    raise RuntimeError(f"{info['name']} failed the 2 cm drift check")
            if not count:
                report["first_frame"] = snapshot.frame
            count += 1
            report.update(last_frame=snapshot.frame, common_observations=count)
        if count < 3:
            raise RuntimeError("Too few simultaneous cone measurements")
        for info in report["obstacles"]:
            info["status"] = "stationary"
    report["status"] = "preview_completed"
    print(f"{len(placed)} stationary cones | {count} shared snapshots | preview completed")


def display(data, seconds):
    import carla
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(12.)
    world = client.get_world()
    town = world.get_map()
    if town.name.split("/")[-1] != data.report["map"]:
        raise RuntimeError(f"Load {data.report['map']} before previewing")
    if world.get_settings().synchronous_mode or world.get_settings().no_rendering_mode:
        raise RuntimeError("Preview requires an asynchronous world with rendering enabled")
    points = []
    for sample in data.samples:
        x, y = sample["x_m"], -sample["y_m"]
        wp = town.get_waypoint(carla.Location(x=x, y=y, z=1.), project_to_road=True,
                               lane_type=carla.LaneType.Driving)
        if wp is None:
            raise RuntimeError(f"No CARLA driving waypoint near station {sample['station_m']:.2f}")
        pose = wp.transform
        sample["carla_waypoint_distance_m"] = math.hypot(pose.location.x-x, pose.location.y-y)
        sample["carla_yaw_difference_deg"] = abs(angle_deg(
            math.radians(pose.rotation.yaw)+sample["yaw_rad"]))
        sample["carla_junction"] = bool(wp.is_junction)
        z = pose.location.z + .18
        points.append([carla.Location(x=sample[k+"x_m"], y=-sample[k+"y_m"], z=z)
                       for k in ("left_", "", "right_")])
    data.report.update(max_waypoint_distance_m=max(s["carla_waypoint_distance_m"] for s in data.samples),
                       max_waypoint_yaw_difference_deg=max(s["carla_yaw_difference_deg"] for s in data.samples))
    spectator = world.get_spectator()
    previous = spectator.get_transform()
    xs = [p.x for row in points for p in row]
    ys = [p.y for row in points for p in row]
    height = max(max(xs)-min(xs), 1.9*(max(ys)-min(ys))) * .78
    camera = carla.Location((min(xs)+max(xs))/2, (min(ys)+max(ys))/2,
                            max(row[1].z for row in points)+height)
    def draw_route():
        colors = [carla.Color(255,180,30), carla.Color(0,230,255), carla.Color(255,180,30)]
        lifetime = seconds + 1.
        for a,b in zip(points, points[1:]):
            for p,q,color in zip(a,b,colors):
                world.debug.draw_line(p,q,thickness=.09,color=color,life_time=lifetime)
        for row,label,color in [(points[0],"START",carla.Color(40,255,75)),
                                (points[-1],"FINISH",carla.Color(255,65,100))]:
            world.debug.draw_line(row[0],row[2],thickness=.23,color=color,life_time=lifetime)
            world.debug.draw_string(row[1],label,draw_shadow=True,color=color,life_time=lifetime)
        print(f"Route visible for {seconds} seconds. Inspect the route and lane boundaries.")

    try:
        spectator.set_transform(carla.Transform(camera, carla.Rotation(pitch=-90, yaw=90)))
        if "obstacles" in data.report:
            preview_staggered(carla, world, data, seconds, draw_route)
        else:
            draw_route()
            if "obstacle" in data.report:
                preview_cone(carla, world, data, seconds)
            else:
                time.sleep(seconds)
    finally:
        spectator.set_transform(previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="curved_encounter")
    parser.add_argument("--offline", action="store_true", help="Only build and check map geometry")
    args = parser.parse_args()
    data = build_route(args.scenario)
    folder = project.next_run("route_preview_"+args.scenario)
    folder.mkdir(parents=True)
    try:
        if not args.offline:
            display(data, 15.)
    except Exception as exc:
        data.report.update(status="preview_failed", error=str(exc))
        print("Preview diagnostics |", folder)
        raise
    finally:
        project.save_csv(folder/"route.csv", data.samples)
        (folder/"summary.json").write_text(json.dumps(data.report, indent=2), encoding="utf-8")
    print(json.dumps(data.report, indent=2))
    print("Route preview results |", folder)


if __name__ == "__main__":
    main()
