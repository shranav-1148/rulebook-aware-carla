"""Evaluate straight-road motion samples against a measured list of static cones."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

from shapely.geometry import Polygon
from shapely.prepared import prep
from . import geometry, planning, project


@dataclass(frozen=True)
class Obstacle:
    name: str
    shape: Polygon
    hard: Polygon
    preferred: float


def require(condition, message):
    if not condition:
        raise ValueError(message)


def load_preview(name, path):
    """Accept only a completed live measurement matching this route and specification."""
    if path is None:
        root = project.RUNS / ("route_preview_" + name)
        for candidate in sorted(root.glob("run_*/summary.json"),
                                key=lambda p: p.stat().st_mtime_ns, reverse=True):
            if json.loads(candidate.read_text(encoding="utf-8-sig")).get("status") == "preview_completed":
                path = candidate
                break
        if path is None:
            raise ValueError(f"No completed CARLA preview found under {root}")
    if path.is_dir():
        path = path / "summary.json"
    doc = json.loads(path.read_text(encoding="utf-8-sig"))
    spec = json.loads((project.HERE / "encounters" / (name + ".json")).read_text(encoding="utf-8-sig"))
    route, (road, _), hashes = project.assets()
    finish = spec["goal_station_m"]
    require(doc.get("status") == "preview_completed" and doc["encounter"] == name
            and doc["map"] == spec["map"] and doc["lanelet_ids"] == spec["lanelet_ids"]
            and all(doc.get(k) == v for k,v in hashes.items())
            and doc["start_station_m"] == 0 and doc["finish_station_m"] == finish
            and 0 < finish <= route[-1][0], "Preview does not match the canonical encounter")
    entries = doc["obstacles"]
    require(len(entries) == len(spec["obstacles"]) >= 2
            and len({o["actor_id"] for o in entries}) == len(entries)
            and len({o["name"] for o in entries}) == len(entries)
            and 3 <= doc["common_observations"] <= doc["last_frame"]-doc["first_frame"]+1,
            "Incomplete or duplicate obstacle measurements")
    obstacles = []
    for o, target in zip(entries, spec["obstacles"]):
        label = o["name"]
        require(label.isidentifier() and all(o.get(k) == v for k,v in target.items())
                and o["status"] == "stationary" and o["observations"] == doc["common_observations"]
                and all(o[k] == doc[k] for k in ("first_frame", "last_frame"))
                and 0 <= o["max_footprint_or_height_drift_m"] <= .02
                and all(o[k]["agrees"] is True for k in ("zero_yaw_comparison","rotated_comparison")),
                f"{label}: invalid placement or shared measurement")
        shape = Polygon(o["common_frame_polygon_cr_xy_m"])
        require(shape.is_valid and shape.area > 0 and abs(shape.area-o["local_area_m2"]) < 1e-6
                and shape.hausdorff_distance(Polygon(o["measured_polygon_cr_xy_m"])) <= .020001,
                f"{label}: invalid measured footprint")
        s, d, _ = geometry.route_projection(route, shape.centroid.x, shape.centroid.y)
        hard = shape.buffer(o["hard_margin_m"])
        preferred = o["clearance_margin_m"]
        require(0 < s < finish and math.hypot(s-o["station_m"], d-o["offset_m"]) <= .03
                and 0 < o["hard_margin_m"] < 2 and 0 < preferred < 10
                and not hard.intersects(road) and hard.buffer(preferred).intersection(road).area > 0
                and not any(hard.intersects(other.hard) for other in obstacles),
                f"{label}: unexpected measured position or clearance regions")
        obstacles.append(Obstacle(label, shape, hard, preferred))
    return path, doc, route, road, finish, tuple(obstacles)


class Evaluator:
    """Return the hard rejection reason and separate rule contributions for each pose."""
    def __init__(self, route, road, cfg, obstacles):
        self.route, self.road, self.cfg = route, road, cfg
        self.prepared = prep(road)
        self.obstacles = tuple(obstacles)
        self.empty = Polygon()

    def pose(self, q):
        if not all(math.isfinite(x) for x in (q.x, q.y, q.yaw, q.steer, q.v)):
            raise ValueError("Non-finite vehicle state")
        body = planning.footprint(q, self.cfg)
        gaps = {}
        for obj in self.obstacles:
            if body.intersects(obj.hard):
                return None, "hard_obstacle_collision:" + obj.name
            gap = body.distance(obj.hard)
            gaps[obj.name] = (body.distance(obj.shape), gap, max(0., obj.preferred-gap))
        # Retain the canonical motion and road checks. Ignore the single-cone cost.
        metrics, reason = planning.evaluate(q, self.cfg, self.route, self.road, self.prepared, self.empty)
        if reason:
            return None, reason
        s, d, yaw_error = metrics[:3]
        return (s, d, yaw_error, gaps), None

    def sample(self,t,q):
        pose, reason = self.pose(q)
        if reason:
            return None, reason
        s, d, yaw_error, gaps = pose
        x, y = planning.body_center(q, self.cfg)
        row = dict(time_s=t, x_m=x, y_m=y, yaw_rad=q.yaw, speed_mps=q.v,
                   steer_rad=q.steer, station_m=s, offset_m=d, heading_error_rad=yaw_error,
                   squared_offset_m2=d*d)
        for label, (physical, buffered, deficit) in gaps.items():
            row[label+"_gap_m"] = physical
            row[label+"_buffered_gap_m"] = buffered
            row[label+"_deficit_m"] = deficit
        row["total_deficit_m"] = math.fsum(g[2] for g in gaps.values())
        return row,None

    def evaluate(self, samples, required_progress=None, finish=None):
        """Integrate a sequence of (time, State) pairs including the initial pose.

        Leave required_progress unset for a single edge. Enforce it at a path endpoint.
        """
        rows = []
        for t, q in samples:
            if not math.isfinite(t) or (rows and t <= rows[-1]["time_s"]):
                raise ValueError("Sample times must be finite and strictly increasing")
            row, reason = self.sample(t,q)
            if reason:
                return None,rows,reason
            if rows and row["station_m"] <= rows[-1]["station_m"]:
                return None,rows,"no_forward_progress"
            rows.append(row)
        require(len(rows) >= 2, "Include both endpoints of the motion")
        start, end = rows[0]["station_m"], rows[-1]["station_m"]
        if required_progress is not None:
            goal = start + required_progress
            if finish is not None:
                goal = min(goal, finish)
            if end < goal - 1e-7:
                return None, rows, "insufficient_progress"

        def integral(key):
            return math.fsum((b["time_s"]-a["time_s"])*(a[key]+b[key])*.5
                             for a,b in zip(rows,rows[1:]))

        result = dict(start_m=start, end_m=end, progress_m=end-start, samples=len(rows),
                      safety_cost=integral("total_deficit_m"), corridor_cost=integral("squared_offset_m2"))
        parts = []
        for obj in self.obstacles:
            k = obj.name
            cost = integral(k+"_deficit_m")
            result[k+"_cost"] = cost
            parts.append(cost)
            for field in ("_gap_m", "_buffered_gap_m"):
                result[k+"_min"+field] = min(row[k+field] for row in rows)
        require(math.isclose(result["safety_cost"], math.fsum(parts), abs_tol=1e-10, rel_tol=1e-10),
                "Total deficit disagrees with the sum of obstacle costs")
        return result, rows, None


def straight_samples(evaluator, station, finish):
    """One independent zero-steering prediction from the centerline."""
    cfg = evaluator.cfg
    route = evaluator.route
    x,y,yaw = geometry.pose_at(route, station)
    half = cfg.wheelbase_m/2
    q = planning.State(x-half*math.cos(yaw), y-half*math.sin(yaw), yaw, cfg.speed_initial_mps, 0.)
    yield 0., q
    steps = max(2, math.ceil(cfg.dt_s/cfg.integration_dt_s))
    dt = cfg.dt_s/steps
    for i in range(1, cfg.horizon_steps*steps+1):
        def advance(h):
            state = planning.rk4_step(q, 0., 0., h, cfg.wheelbase_m)
            s = geometry.route_projection(route, *planning.body_center(state, cfg))[0]
            return state, s

        nxt, s = advance(dt)
        if s >= finish-1e-7:
            # Resolve the crossing inside the last interval, without clipping the pose.
            lo, hi = 0., dt
            if s > finish+1e-7:
                for _ in range(32):
                    mid = (lo+hi)/2
                    if advance(mid)[1] >= finish:
                        hi = mid
                    else:
                        lo = mid
                nxt, _ = advance(hi)
            yield (i-1)*dt+hi, nxt
            break
        q = nxt
        yield i*dt, q


# Integer ticks give identical prefixes identical keys, even after a fractional pulse.
RATES = (1, -1, 2, -2, 4, -4, 6, -6, 8, -8)
INTERVALS = (.8, 1.)
START_SPACING = .5


def controls(cfg):
    """Enumerate no pulse, one pulse, then two non-overlapping pulses, without costs."""
    dt = cfg.integration_dt_s

    def ticks(t):
        n = round(t/dt)
        require(n > 0 and math.isclose(n*dt, t), "Pulse timing must align with integration ticks")
        return n

    n = ticks(cfg.dt_s*cfg.horizon_steps)
    spacing = ticks(START_SPACING)
    require(max(map(abs,RATES)) <= max(map(abs,cfg.steering_rates_deg_s)), "Rate exceeds model limit")

    def options(earliest):
        for h in INTERVALS:
            width = ticks(h)
            # Delay is measured from the end of the preceding pulse.
            for start in range(earliest, n-4*width+1, spacing):
                for rate in RATES:
                    yield start, width, rate

    def pulse(width, rate):
        return (rate,)*width + (-rate,)*(2*width) + (rate,)*width

    yield (), (0,)*n
    for a,w,r in options(0):
        prefix = (0,)*a + pulse(w,r)
        yield ((a,w,r),), prefix + (0,)*(n-len(prefix))
    for a,w,r in options(0):
        prefix = (0,)*a + pulse(w,r)
        for b,v,u in options(len(prefix)):
            seq = prefix + (0,)*(b-len(prefix)) + pulse(v,u)
            yield ((a,w,r),(b,v,u)), seq + (0,)*(n-len(seq))


def motion_step(ev, q, rate, finish):
    cfg = ev.cfg
    dt = cfg.integration_dt_s
    def advance(h):
        return planning.rk4_step(q, 0., rate, h, cfg.wheelbase_m)

    nxt = advance(dt)
    def station(state):
        return geometry.route_projection(ev.route, *planning.body_center(state, cfg))[0]
    if station(nxt) > finish+1e-7:
        lo, hi = 0., dt
        for _ in range(32):
            mid = (lo+hi)/2
            if station(advance(mid)) >= finish:
                hi = mid
            else:
                lo = mid
        dt = hi
        nxt = advance(dt)
    return dt, nxt


def offsets_at(path, stations):
    """Interpolate measured lateral position at each cone station for reporting only."""
    values = []
    for s in stations:
        value = None
        for a,b in zip(path,path[1:]):
            if a["station_m"] <= s <= b["station_m"]:
                f = (s-a["station_m"])/(b["station_m"]-a["station_m"])
                value = a["offset_m"] + f*(b["offset_m"]-a["offset_m"])
                break
        values.append(value)
    return values


def path_metrics(path, obstacles, stations):
    # Check sums of edge costs against a separate trapezoidal integral over all poses.
    def area(field):
        return math.fsum((b["time_s"]-a["time_s"])*(a[field]+b[field])*.5
                         for a,b in zip(path, path[1:]))
    metrics = dict(end_m=path[-1]["station_m"], duration_s=path[-1]["time_s"])
    offsets = offsets_at(path, stations)
    parts = []
    for obj, offset in zip(obstacles, offsets):
        key = obj.name
        parts.append(area(key+"_deficit_m"))
        metrics[key+"_cost"] = parts[-1]
        metrics[key+"_min_gap_m"] = min(row[key+"_gap_m"] for row in path)
        metrics[key+"_offset_m"] = offset
    for key, expected in (("safety", math.fsum(parts)), ("corridor", area("squared_offset_m2"))):
        value = math.fsum(row["edge_"+key] for row in path[1:])
        require(math.isclose(value,expected,rel_tol=1e-10,abs_tol=1e-10), "Edge sum mismatch")
        metrics[key+"_cost"] = value
    # Ignore millimetric reference-line noise. Opposite pulse signs alone prove no crossing.
    metrics["crosses_between_cones"] = any(
        a is not None and b is not None and min(abs(a),abs(b)) >= .01 and a*b < 0
        for a,b in zip(offsets,offsets[1:]))
    return metrics


def write_table(path, rows):
    fields = dict.fromkeys(k for row in rows for k in row)
    project.save_csv(path, [dict(fields, **row) for row in rows])


def build_station(ev, station, finish, progress, folder):
    from collections import Counter
    folder.mkdir()
    cfg = ev.cfg
    dt = cfg.integration_dt_s
    reference = list(straight_samples(ev,station,finish))
    baseline, _, reason = ev.evaluate(reference,progress,finish)
    require(not reason, f"Straight reference rejected at {station} m: {reason}")
    initial = reference[0][1]
    cone_stations = [geometry.route_projection(ev.route,o.shape.centroid.x,o.shape.centroid.y)[0]
                     for o in ev.obstacles]
    states = [initial]
    first, reason = ev.sample(0.,initial)
    require(not reason, f"Invalid start: {reason}")
    nodes = [dict(first, parent=None, rate_deg_s=0, edge_safety=0., edge_corridor=0.)]
    cache = {}
    results, traces, leaves = [], [], {}
    rejected = Counter()
    live = {0}
    for cid,(pulses,series) in enumerate(controls(cfg)):
        row = dict(candidate=cid, planned_pulses=len(pulses))
        for j,(start,width,rate) in enumerate(pulses,1):
            row[f"start_{j}_s"] = round(start*dt,8)
            row[f"interval_{j}_s"] = round(width*dt,8)
            row[f"rate_{j}_deg_s"] = rate
        results.append(row)
        ids = [0]
        reason = None
        for i,rate in enumerate(series):
            parent = ids[-1]
            key = (parent,rate)
            if key not in cache:
                prev = nodes[parent]
                step,q = motion_step(ev,states[parent],rate,finish)
                sample, failure = ev.sample(i*dt+step,q)
                if not failure and sample["station_m"] <= prev["station_m"]:
                    failure = "no_forward_progress"
                if failure:
                    cache[key] = (None,failure)
                else:
                    safety = .5*step*(prev["total_deficit_m"]+sample["total_deficit_m"])
                    corridor = .5*step*(prev["squared_offset_m2"]+sample["squared_offset_m2"])
                    cache[key] = (len(nodes),None)
                    nodes.append(dict(sample,parent=parent,rate_deg_s=rate,
                                      edge_safety=safety,edge_corridor=corridor))
                    states.append(q)
            child,reason = cache[key]
            if reason:
                break
            ids.append(child)
            if nodes[child]["station_m"] >= finish-1e-7:
                break
        end = ids[-1]
        if not reason and nodes[end]["station_m"] < min(station+progress,finish)-1e-7:
            reason = "insufficient_progress"
        if not reason and end in leaves:
            row["duplicate_of"] = leaves[end]["candidate"]
            reason = "duplicate"
        if reason:
            row.update(status=reason, valid_steps=len(ids)-1)
            rejected[reason] += 1
            continue
        path = [nodes[k] for k in ids]
        completed = sum((a+4*w)*dt <= path[-1]["time_s"]+1e-8 for a,w,_ in pulses)
        started = [r for a,w,r in pulses if a < len(ids)-1]
        row.update(status="feasible",valid_steps=len(ids)-1,completed_pulses=completed,
                   alternating=len(started)==2 and started[0]*started[1]<0,
                   **path_metrics(path,ev.obstacles,cone_stations))
        leaves[end] = row
        live.update(ids)
        traces.append((row,path))

    require(results[0]["status"]=="feasible", "Missing straight baseline")
    for field in ("safety_cost","corridor_cost","end_m"):
        require(math.isclose(results[0][field],baseline[field],abs_tol=1e-9), "Baseline mismatch")
    # Compact only after all branches have been considered. No cost-based pruning.
    remap = {old:new for new,old in enumerate(sorted(live))}
    sink = len(remap)
    edges, vertices = [], []
    for old,vid in remap.items():
        record = nodes[old].copy()
        record["vertex"] = vid
        if old:
            parent = remap[record["parent"]]
            record["parent"] = parent
            edges.append((parent,vid,record["edge_safety"],record["edge_corridor"]))
        vertices.append(record)
    for old,row in leaves.items():
        row["graph_vertex"] = remap[old]
        edges.append((remap[old],sink,0.,0.))
    vertices.append(dict.fromkeys(vertices[0],None))
    vertices[-1]["vertex"] = sink
    require(all(a<b and math.isfinite(x+y) and min(x,y)>=0 for a,b,x,y in edges), "Invalid graph")
    with (folder/"graph.txt").open("w",encoding="ascii",newline="\n") as f:
        f.write(f"{sink+1} {len(edges)}\n")
        for a,b,x,y in edges:
            f.write(f"{a} {b} {x:.17g} {y:.17g}\n")
    project.save_csv(folder/"vertices.csv",vertices)
    write_table(folder/"candidates.csv",results)
    feasible = list(leaves.values())
    tradeoffs = [r for r in feasible if r["safety_cost"] < baseline["safety_cost"]-1e-9
                 and r["corridor_cost"] > baseline["corridor_cost"]+1e-9]
    stats = dict(station_m=station, generated=len(results), feasible=len(feasible),
                 vertices=sink+1, edges=len(edges), removed_dead_vertices=len(nodes)-sink,
                 duplicate=rejected.pop("duplicate",0), rejected=sum(rejected.values()),
                 rejection_reasons=dict(rejected), straight_safety=baseline["safety_cost"],
                 straight_corridor=baseline["corridor_cost"],
                 single_complete=sum(r["planned_pulses"]==r["completed_pulses"]==1 for r in feasible),
                 double_complete=sum(r["completed_pulses"]==2 for r in feasible),
                 alternating_complete=sum(r["alternating"] and r["completed_pulses"]==2 for r in feasible),
                 crossings=sum(r["crosses_between_cones"] for r in feasible),
                 tradeoffs=len(tradeoffs), crossing_tradeoffs=sum(r["crosses_between_cones"] for r in tradeoffs),
                 graph_sha256=project.sha256(folder/"graph.txt"))
    return stats, traces, initial


def plot_station(folder, ev, finish, stats, traces, initial):
    from matplotlib.figure import Figure
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from matplotlib.ticker import MultipleLocator

    fig = Figure(figsize=(12,8), layout="constrained")
    top, mid, low = fig.subplots(3,1,gridspec_kw={"height_ratios":[1.45,1,1]})
    navy, blue, green = "#162c43", "#397ab3", "#018364"
    fig.suptitle(f"Staggered obstacles   /   start {stats['station_m']} m   /   "
                 f"{stats['feasible']} feasible paths", fontsize=16, weight="bold", color=navy)
    for ax in (top,mid,low):
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
        ax.grid(alpha=.14)
        ax.set_axisbelow(True)
    # Clip the full XML road to the visible segment before projecting the edges.
    x0,y0,_ = geometry.pose_at(ev.route,0)
    x1,y1,_ = geometry.pose_at(ev.route,finish)
    from shapely.geometry import box
    visible = ev.road.intersection(box(min(x0,x1)-3,min(y0,y1)-3,max(x0,x1)+3,max(y0,y1)+3))
    def sd(coords):
        # Extend station behind the start for the rear of the initial vehicle.
        yaw = geometry.pose_at(ev.route,0)[2]
        def point(x,y):
            s,d,_ = geometry.route_projection(ev.route,x,y)
            if s <= 1e-8:
                s = min(0.,(x-x0)*math.cos(yaw)+(y-y0)*math.sin(yaw))
            return s,d
        return list(zip(*(point(x,y) for x,y in coords)))
    for part in getattr(visible,"geoms",[visible]):
        if part.geom_type == "Polygon":
            top.plot(*sd(part.exterior.coords),color=navy,lw=1.5)
    for obj in ev.obstacles:
        for shape,c,alpha in ((obj.hard.buffer(obj.preferred),"#8651b6",.19),
                              (obj.hard,"#c93c4f",.8),(obj.shape,navy,1)):
            top.fill(*sd(shape.exterior.coords),color=c,alpha=alpha)
        s,d,_ = geometry.route_projection(ev.route,obj.shape.centroid.x,obj.shape.centroid.y)
        top.text(s,3.45 if d>0 else -3.45,obj.name.replace("_"," "),ha="center",
                 fontsize=10,color=navy,weight="bold")
        mid.axvline(s,ls=":",color="#8651b6",lw=1)
    top.fill(*sd(planning.footprint(initial,ev.cfg).exterior.coords),color="#df8813",alpha=.48)
    for ax,xk,yk,scale in ((top,"station_m","offset_m",1),(mid,"station_m","offset_m",1),
                           (low,"time_s","steer_rad",180/math.pi)):
        for cross,color in ((False,blue),(True,green)):
            lines = [[(r[xk],r[yk]*scale) for r in path] for row,path in traces
                     if row["crosses_between_cones"] == cross]
            if lines:
                ax.add_collection(LineCollection(lines,colors=color,linewidths=.8,
                                                  alpha=max(.085,min(.55,5/math.sqrt(len(lines))))))
        ax.axhline(0.,ls="--",color=navy,lw=1)
        ax.autoscale_view()
    top.set(xlim=(-2.8,finish+1),ylim=(-4.65,4.65),ylabel="Offset (m)",xlabel="Route station (m)")
    mid.set(xlim=(0,finish),ylim=(-1.05,1.05),ylabel="Centerline offset (m)",xlabel="Route station (m)")
    low.set(xlim=(0,ev.cfg.horizon_steps*ev.cfg.dt_s),ylabel="Steering angle (°)",xlabel="Prediction time (s)")
    for ax in (top,mid):
        ax.xaxis.set_major_locator(MultipleLocator(5))
    legend = [Line2D([],[],color=blue,label="Feasible"),Line2D([],[],color=green,label="Crosses between cones"),
              Patch(color="#df8813",label="Start"),Patch(color=navy,label="Cone"),
              Patch(color="#c93c4f",label="Hard buffer"),Patch(color="#8651b6",alpha=.35,label="Preferred")]
    top.legend(handles=legend,loc="lower center",bbox_to_anchor=(.5,1.01),frameon=False,ncol=6,fontsize=9)
    fig.savefig(folder/"trajectories.png",dpi=145)
    fig.clear()


def graph_run(name, path, doc, ev, finish, progress):
    root = project.next_run("straight_graph_"+name)
    root.mkdir(parents=True)
    print(f"Graph construction | shared frame {doc['first_frame']} | {root}",flush=True)
    report = dict(status="building",scenario=name,solver_used=False,preview=str(path.resolve()),
                  preview_sha256=project.sha256(path), common_frame=doc["first_frame"],
                  model=vars(ev.cfg), finish_station_m=finish, min_progress_m=progress,
                  rates_deg_s=RATES, intervals_s=INTERVALS, delay_spacing_s=START_SPACING,
                  crossing_min_offset_m=.01, stations=[])
    (root/"preview.json").write_bytes(path.read_bytes())
    def save():
        (root/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False),encoding="utf-8")
        if report["stations"]:
            project.save_csv(root/"station_comparison.csv",
                             [dict(s,rejection_reasons=json.dumps(s["rejection_reasons"]))
                              for s in report["stations"]])
    try:
        for station in range(0,math.ceil(finish),5):
            folder = root/f"station_{station:02d}"
            stats, traces, initial = build_station(ev,station,finish,progress,folder)
            plot_station(folder,ev,finish,stats,traces,initial)
            report["stations"].append(stats)
            del traces
            save()
            print(f"{station:2d} m | {stats['feasible']}/{stats['generated']} feasible | "
                  f"{stats['vertices']} vertices | {stats['edges']} edges | "
                  f"{stats['alternating_complete']} full alternating | {stats['crossings']} crossings | "
                  f"{stats['tradeoffs']} trade-offs | {stats['crossing_tradeoffs']} crossing trade-offs | "
                  f"{stats['duplicate']} duplicates | rejections {stats['rejection_reasons']}",flush=True)
        report["status"] = "completed"
    except Exception as exc:
        report.update(status="failed", error=str(exc))
        raise
    finally:
        save()
    print(f"{len(report['stations'])} graphs | baseline and edge sums verified | {root}")


# The upstream optimal-subgraph filter admits a 1e-9 absolute cost difference.
SOLVER_EPS = 1e-9
PROFILES = ("safety_first", "corridor_first")


def close_value(actual, expected, label):
    require(math.isfinite(actual) and math.isfinite(expected) and abs(actual-expected) <= 1e-9,
            f"{label} mismatch: {actual} versus {expected}")


def csv_records(path):
    import csv
    with path.open(encoding="utf-8-sig",newline="") as stream:
        yield from csv.DictReader(stream)


def read_station(folder, stats, ev, progress, finish):
    """Audit the archive independently of the solver and the stored path totals."""
    import hashlib
    raw = (folder/"graph.txt").read_bytes()
    require(hashlib.sha256(raw).hexdigest()==stats["graph_sha256"], f"Graph digest mismatch in {folder}")
    lines = raw.splitlines()
    n,m = map(int,lines[0].split())
    require(n==stats["vertices"] and m==stats["edges"]==len(lines)-1,"Graph size mismatch")
    sink = n-1
    incoming, ends = {}, set()
    for line in lines[1:]:
        a,b,x,y = line.split()
        a,b,x,y = int(a),int(b),float(x),float(y)
        require(0<=a<b<=sink and min(x,y)>=0 and math.isfinite(x+y),"Invalid graph edge")
        if b==sink:
            require(a>0 and x==y==0 and a not in ends,"Invalid goal edge")
            ends.add(a)
        else:
            require(b not in incoming,"Expected one parent per state")
            incoming[b] = (a,x,y)
    require(len(incoming)==n-2 and len(ends)==stats["feasible"],"Incomplete graph")
    del lines
    vertices = []
    for i,r in enumerate(csv_records(folder/"vertices.csv")):
        require(i==int(r["vertex"]) and i<=sink,"Vertex numbering mismatch")
        if i==sink:
            require(not r["parent"] and not r["time_s"],"Expected a virtual goal")
            vertices.append(None)
            continue
        t,x,y,yaw,v,steer = (float(r[k]) for k in
                              ("time_s","x_m","y_m","yaw_rad","speed_mps","steer_rad"))
        require(all(math.isfinite(f) for f in (t,x,y,yaw,v,steer)),"Non-finite pose")
        half = ev.cfg.wheelbase_m/2
        q = planning.State(x-half*math.cos(yaw), y-half*math.sin(yaw), yaw,v,steer)
        # Recompute obstacle distances and offsets from each unique saved pose only once.
        sample,reason = ev.sample(t,q)
        require(not reason,f"Invalid saved state {i}: {reason}")
        for key,value in sample.items():
            close_value(value,float(r[key]),f"vertex {i} {key}")
        sample.update(vertex=i,rate_deg_s=float(r["rate_deg_s"]))
        if i==0:
            require(t==0 and not r["parent"],"Invalid source")
            close_value(sample["station_m"],stats["station_m"],"Initial station")
            sample.update(parent=None,edge_safety=0.,edge_corridor=0.)
        else:
            parent,safety,corridor = incoming[i]
            require(parent==int(r["parent"]),"Graph and vertex parents differ")
            prev = vertices[parent]
            dt = t-prev["time_s"]
            require(0<dt<=ev.cfg.integration_dt_s+1e-8 and
                    prev["station_m"] < sample["station_m"] <= finish+1e-6,"Invalid motion interval")
            for cost,field,value in (("safety","total_deficit_m",safety),
                                     ("corridor","squared_offset_m2",corridor)):
                close_value(value,.5*dt*(prev[field]+sample[field]),f"edge {i} {cost}")
                close_value(value,float(r["edge_"+cost]),f"stored edge {i} {cost}")
            sample.update(parent=parent,edge_safety=safety,edge_corridor=corridor)
        vertices.append(sample)
    require(len(vertices)==n,"Missing vertices")
    checked = {}
    used = set()
    for r in csv_records(folder/"candidates.csv"):
        if r["status"]!="feasible":
            continue
        leaf = int(r["graph_vertex"])
        require(leaf in ends and leaf not in checked,"Candidate endpoint mismatch")
        seq = []
        i = leaf
        while i is not None:
            seq.append(vertices[i])
            used.add(i)
            i = vertices[i]["parent"]
        seq.reverse()
        require(len(seq)==int(r["valid_steps"])+1 and
                seq[-1]["station_m"]>=min(finish,stats["station_m"]+progress)-1e-7,
                "Invalid path length or progress")
        # Integrate each rule from the measured geometry, independently of graph weights.
        def integrate(field):
            return math.fsum((a[field]+b[field])*(b["time_s"]-a["time_s"])*.5
                             for a,b in zip(seq,seq[1:]))
        costs = {}
        for obj in ev.obstacles:
            k = obj.name
            costs[k+"_cost"] = integrate(k+"_deficit_m")
            costs[k+"_min_gap_m"] = min(p[k+"_gap_m"] for p in seq)
        costs["safety_cost"] = math.fsum(costs[o.name+"_cost"] for o in ev.obstacles)
        costs["corridor_cost"] = integrate("squared_offset_m2")
        for key,value in costs.items():
            close_value(value,float(r[key]),f"candidate {r['candidate']} {key}")
        for rule in ("safety","corridor"):
            close_value(costs[rule+"_cost"],math.fsum(p["edge_"+rule] for p in seq),"Path sum")
        checked[leaf] = (dict(candidate=int(r["candidate"]),graph_vertex=leaf,**costs),seq)
    require(set(checked)==ends and len(used)==sink and
            len({r["candidate"] for r,_ in checked.values()})==len(ends),"Candidate coverage mismatch")
    return raw,sink,checked


def verify_winner(checked, sink, ids, profile):
    require(len(ids)>=3 and ids[-1]==sink and ids[-2] in checked,"Unknown solver endpoint")
    item,path = checked[ids[-2]]
    require(ids[:-1]==[p["vertex"] for p in path],"Solver path differs from graph ancestry")
    primary,secondary = ("safety_cost","corridor_cost") if profile=="safety_first" else ("corridor_cost","safety_cost")
    rows = [r for r,_ in checked.values()]
    best = min(r[primary] for r in rows)
    tied = [r for r in rows if r[primary]<=best+SOLVER_EPS]
    second = min(r[secondary] for r in tied)
    require(item[primary]<=best+SOLVER_EPS and item[secondary]<=second+SOLVER_EPS,
            f"{profile} failed independent optimality check for candidate {item['candidate']}")
    return dict(item,primary_minimum=best,primary_ties=len(tied),secondary_minimum=second,
                verified=True),path


def compare_station(src,dst,stats,ev,progress,finish,solver):
    import subprocess
    from time import perf_counter
    raw,sink,checked = read_station(src,stats,ev,progress,finish)
    dst.mkdir()
    winners = {}
    summary = dict(station_m=stats["station_m"],feasible=len(checked),graph_sha256=stats["graph_sha256"])
    for profile in PROFILES:
        start = perf_counter()
        run = subprocess.run([str(solver),profile],input=raw,capture_output=True,timeout=120)
        elapsed = (perf_counter()-start)*1000
        require(run.returncode==0, f"{profile} solver exited {run.returncode}: {run.stderr.decode(errors='replace')}")
        ids = list(map(int,run.stdout.split()))
        item,path = verify_winner(checked,sink,ids,profile)
        item["solver_call_ms"] = elapsed
        winners[profile] = item,path
        summary.update({profile+"_"+key:value for key,value in item.items()})
        project.save_csv(dst/(profile+".csv"),path)
        (dst/(profile+"_path.txt")).write_bytes(run.stdout)
    a,b = [winners[p][1] for p in PROFILES]
    prefix = [(u,v) for u,v in zip(a,b) if max(u["time_s"],v["time_s"])<=.5+1e-8]
    require(prefix and all(abs(u["time_s"]-v["time_s"])<1e-8 for u,v in prefix)
            and prefix[-1][0]["time_s"]>=.5-1e-8,"Incomplete half-second control interval")
    gap = max(math.hypot(u["x_m"]-v["x_m"],u["y_m"]-v["y_m"]) for u,v in prefix)
    summary.update(different_path=a[-1]["vertex"]!=b[-1]["vertex"],
                   first_half_second_max_separation_m=gap,different_prefix=gap>1e-6)
    plot_winners(dst,ev,finish,stats,checked,winners)
    return summary


def solve_graphs(name,source,solver):
    import time
    source = source.resolve()
    solver = solver.resolve()
    require(solver.is_file(),f"Missing solver: {solver}")
    doc = json.loads((source/"summary.json").read_text(encoding="utf-8-sig"))
    require(doc["status"]=="completed" and doc["scenario"]==name and
            [r["station_m"] for r in doc["stations"]]==list(range(0,45,5)),
            "Expected a completed nine-station staggered graph run")
    preview = source/"preview.json"
    require(project.sha256(preview)==doc["preview_sha256"],"Archived preview digest mismatch")
    _,measured,route,road,finish,obstacles = load_preview(name,preview)
    require(measured["first_frame"]==doc["common_frame"] and finish==doc["finish_station_m"],
            "Frame or finish differs from graph run")
    ev = Evaluator(route,road,planning.model_from_dict(doc["model"]),obstacles)
    root = project.next_run("straight_planning_"+name)
    root.mkdir(parents=True)
    print(f"Saved graph search | {source} | shared frame {doc['common_frame']}",flush=True)
    print("Comparison output |",root,flush=True)
    report = dict(status="running",scenario=name,graph_run=str(source),common_frame=doc["common_frame"],
                  solver_sha256=project.sha256(solver),preview_sha256=doc["preview_sha256"],
                  cost_tolerance=SOLVER_EPS,timing="Solver process, graph input, search and path output",
                  stations=[])
    rows = report["stations"]
    def save():
        (root/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False),encoding="utf-8")
        if rows:
            project.save_csv(root/"station_comparison.csv",rows)
    try:
        for stats in doc["stations"]:
            s = stats["station_m"]
            folder = f"station_{s:02d}"
            require(project.sha256(solver)==report["solver_sha256"],"Solver executable changed during replay")
            t = time.perf_counter()
            row = compare_station(source/folder,root/folder,stats,ev,doc["min_progress_m"],finish,solver)
            row["station_total_s"] = time.perf_counter()-t
            rows.append(row)
            save()
            print(f"{s:2d} m | {row['feasible']} feasible | safety {row['safety_first_candidate']} | "
                  f"corridor {row['corridor_first_candidate']} | first 0.5 s gap "
                  f"{100*row['first_half_second_max_separation_m']:.3f} cm | solver calls "
                  f"{row['safety_first_solver_call_ms']:.1f}, {row['corridor_first_solver_call_ms']:.1f} ms",
                  flush=True)
        report.update(status="completed",verified_decisions=2*len(rows),
                      different_paths=sum(r["different_path"] for r in rows),
                      different_prefixes=sum(r["different_prefix"] for r in rows))
    except Exception as exc:
        report.update(status="failed", failed_station_m=s, error=str(exc))
        print("Comparison stopped |",root,flush=True)
        raise
    finally:
        save()
    print(f"{report['verified_decisions']} verified decisions | {report['different_paths']}/{len(rows)} "
          f"different paths | {report['different_prefixes']}/{len(rows)} different first half-seconds (>1 micrometre)")
    print("Saved graph comparison completed |",root)


def plot_winners(dst, ev, finish, stats, checked, winners):
    from matplotlib.figure import Figure
    from matplotlib.lines import Line2D
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Patch
    from shapely.geometry import box

    station = stats["station_m"]
    fig = Figure(figsize=(13,10),layout="constrained")
    grid = fig.add_gridspec(4,2,height_ratios=[1.28,1,1,1])
    road,offset,steer = (fig.add_subplot(grid[i,:]) for i in range(3))
    gaps = [fig.add_subplot(grid[3,i]) for i in range(2)]
    navy = "#203449"
    colors = ("#00795f","#c94b06")
    labels = ("Safety first","Corridor first")
    fig.suptitle(f"Staggered cones   /   start {station} m   /   {len(checked)} feasible paths",
                 fontsize=16,weight="bold",color=navy)
    def sd(shape):
        x0,y0,yaw = geometry.pose_at(ev.route,0)
        points = []
        for x,y in shape.exterior.coords:
            s,d,_ = geometry.route_projection(ev.route,x,y)
            if s<=1e-8:
                s = min(0.,(x-x0)*math.cos(yaw)+(y-y0)*math.sin(yaw))
            points.append((s,d))
        return zip(*points)
    x0,y0,_ = geometry.pose_at(ev.route,0)
    x1,y1,_ = geometry.pose_at(ev.route,finish)
    bounds = box(min(x0,x1)-3,min(y0,y1)-3,max(x0,x1)+3,max(y0,y1)+3)
    visible = ev.road.intersection(bounds)
    for poly in getattr(visible,"geoms",[visible]):
        if poly.geom_type=="Polygon":
            road.plot(*sd(poly),color=navy,lw=1.4)
    for ax in [road,offset,steer,*gaps]:
        ax.grid(alpha=.17)
        ax.set_axisbelow(True)
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
    for ax in (road,offset):
        ax.axhline(0.,color="#677380",ls=":",lw=1)
    road.set(xlim=(-2.8,finish+1),ylim=(-4.6,4.6),ylabel="Lane offset (m)")
    offset.set(xlim=(station,finish),ylim=(-1,1),ylabel="Centerline offset (m)",xlabel="Route station (m)")
    steer.set(xlabel="Prediction time (s)",ylabel="Steering angle (°)")
    steer.axvspan(0,.5,color="#e2e7ed",alpha=.7)
    start = winners[PROFILES[0]][1][0]
    body = geometry.vehicle_rectangle(start["x_m"],start["y_m"],start["yaw_rad"],
                                      ev.cfg.length_m,ev.cfg.width_m)
    road.fill(*sd(body),color="#e7a43c",alpha=.45)
    legend = []
    for ax,obj in zip(gaps,ev.obstacles):
        s,d,_ = geometry.route_projection(ev.route,obj.shape.centroid.x,obj.shape.centroid.y)
        for shape,c,alpha in ((obj.hard.buffer(obj.preferred),"#9761bc",.18),
                              (obj.hard,"#c22241",.9),(obj.shape,navy,1)):
            road.fill(*sd(shape),color=c,alpha=alpha)
        label = obj.name.replace("_"," ").capitalize()
        road.text(s,3.5 if d>0 else -3.5,label,ha="center",va="center",weight="bold")
        if s>=station:
            offset.axvline(s,ls=":",color="#9666ac")
        ax.set(title=label+"  /  gap to hard buffer",xlabel="Route station (m)",ylabel="Gap (m)")
        ax.axhline(obj.preferred,color="#8753ae",ls=":",lw=1.7)
        ax.axhline(0,color="#c22241",ls=":",lw=1.4)
        end = max(path[-1]["station_m"] for item,path in winners.values())
        left,right = max(station,s-6),min(end,s+6)
        if right-left < 1:
            left,right = station,end
        ax.set_xlim(left,right)
        # Include the nearest sample beyond the window so neither line is cropped.
        padding = ev.cfg.speed_max_mps*ev.cfg.integration_dt_s
        peak = max(r[obj.name+"_buffered_gap_m"] for _,path in winners.values() for r in path
                   if left-padding <= r["station_m"] <= right+padding)
        ax.set_ylim(-.08,max(2.2,peak*1.07))
    for ax,x,y,factor in [(road,"station_m","offset_m",1),(offset,"station_m","offset_m",1),
                          (steer,"time_s","steer_rad",180/math.pi)]:
        lines = [[(r[x],r[y]*factor) for r in path] for _,path in checked.values()]
        ax.add_collection(LineCollection(lines,colors="#85aaca",linewidths=.7,alpha=.18))
        ax.autoscale_view()
    for i,profile in enumerate(PROFILES):
        item,path = winners[profile]
        style = dict(color=colors[i],ls="--" if i else "-",lw=2.25,zorder=6+i)
        stations = [r["station_m"] for r in path]
        for ax in (road,offset):
            ax.plot(stations,[r["offset_m"] for r in path],**style)
        steer.plot([r["time_s"] for r in path],[math.degrees(r["steer_rad"]) for r in path],**style)
        for ax,obj in zip(gaps,ev.obstacles):
            ax.plot(stations,[r[obj.name+"_buffered_gap_m"] for r in path],**style)
        legend.append(Line2D([],[],label=f"{labels[i]}   /   {item['candidate']}",**style))
    legend.extend([Line2D([],[],color="#85aaca",label="Feasible"),Patch(color="#e7a43c",label="Start"),
                   Patch(color="#c22241",label="Hard buffer"),Patch(color="#9761bc",alpha=.35,label="Preferred")])
    road.legend(handles=legend,ncol=6,loc="lower center",bbox_to_anchor=(.5,1),frameon=False)
    fig.savefig(dst/"trajectories.png",dpi=145)
    fig.clear()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["staggered_obstacles"], default="staggered_obstacles")
    parser.add_argument("--preview", type=Path, help="Measured preview folder or summary.json")
    parser.add_argument("--solver", type=Path, help="Planning executable for saved graph comparison")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--solve-graphs", type=Path, metavar="RUN", help="Solve both priorities on a saved graph run")
    mode.add_argument("--build-graph", action="store_true", help="Generate feasible graphs and plots without search")
    mode.add_argument("--evaluate-only", action="store_true",
                        help="Evaluate straight baseline predictions without a solver")
    args = parser.parse_args()
    if args.solve_graphs:
        if args.preview:
            parser.error("Saved graphs already contain their measured preview")
        return solve_graphs(args.scenario,args.solve_graphs,args.solver or Path("planner.exe"))
    if args.solver:
        parser.error("Use --solver with --solve-graphs RUN")
    path, doc, route, road, finish, obstacles = load_preview(args.scenario, args.preview)
    template = project.load("encounter")
    cfg = planning.model_from_dict(dict(template["model"], speed_initial_mps=4.))
    evaluator = Evaluator(route, road, cfg, obstacles)
    if args.build_graph:
        return graph_run(args.scenario,path,doc,evaluator,finish,template["min_progress_m"])
    root = project.next_run("straight_evaluation_"+args.scenario)
    root.mkdir(parents=True)
    print(f"Measured preview | {path} | shared frame {doc['first_frame']}")
    print(f"Straight predictions | {cfg.speed_initial_mps:g} m/s | {len(obstacles)} obstacles | {root}")
    report = dict(status="running", scenario=args.scenario, preview=str(path.resolve()),
                  preview_sha256=project.sha256(path), common_frame=doc["first_frame"],
                  speed_mps=cfg.speed_initial_mps, horizon_s=cfg.dt_s*cfg.horizon_steps,
                  integration_dt_s=cfg.integration_dt_s, finish_station_m=finish,
                  min_progress_m=template["min_progress_m"], obstacles=doc["obstacles"],
                  solver_used=False, stations=[])
    try:
        for station in range(0, math.ceil(finish), 5):
            result, rows, reason = evaluator.evaluate(straight_samples(evaluator, station, finish),
                                                     template["min_progress_m"], finish)
            if rows:
                project.save_csv(root/f"station_{station:02d}.csv", rows)
            entry = dict(station_m=station, status=reason or "feasible", **(result or {}))
            report["stations"].append(entry)
            if reason:
                print(f"{station:2d} m | rejected | {reason}")
                continue
            details = " | ".join(f"{o.name} {result[o.name+'_cost']:.6f}" for o in obstacles)
            print(f"{station:2d} m | {details} | safety {result['safety_cost']:.6f}"
                  f" | corridor {result['corridor_cost']:.6f} | end {result['end_m']:.2f} m")
        keys = dict.fromkeys(k for r in report["stations"] for k in r)
        project.save_csv(root/"station_comparison.csv", [dict(keys, **r) for r in report["stations"]])
        count = sum(r["status"]=="feasible" for r in report["stations"])
        report["feasible_stations"] = count
        report["status"] = "completed" if count == len(report["stations"]) else "rejections"
        print(f"{count}/{len(report['stations'])} feasible straight predictions | {root}")
    except Exception as exc:
        report.update(status="failed", error=str(exc))
        raise
    finally:
        (root/"summary.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")


if __name__ == "__main__":
    main()
