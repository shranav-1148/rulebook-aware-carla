"""Offline Town01 bend experiment using the planning repository executable."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from matplotlib.figure import Figure
from shapely.geometry import Polygon

from . import curve_motion as curve
from . import planning as motion
from . import project, route_preview


def plot(ref, candidates, index, folder, show_rejected):
    fig = Figure(figsize=(12, 8), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=(1.55, 1))
    ax = fig.add_subplot(grid[:, 0])
    for side in ("left", "right"):
        ax.plot(*zip(*[(p[side+"_x_m"], p[side+"_y_m"]) for p in ref.geometry.samples]),
                color="#192938", lw=1.3)
    labels = set()
    def draw(c, label, color, width, alpha):
        points = [motion.body_center(q, ref.cfg) for _, q, *_ in c.samples]
        ax.plot(*zip(*points), color=color, lw=width, alpha=alpha,
                label=label if label not in labels else None)
        labels.add(label)
    if show_rejected:
        for c in candidates:
            if c.reason and c.reason != "duplicate":
                draw(c, "Rejected prefix", "#cc4949", .8, .5)
    for c in candidates:
        if not c.reason:
            draw(c, "Feasible", "#56b4e9", 1, .75)
    ax.plot(ref.x, ref.y, "--", color="#78818a", lw=1.3, label="Reference")
    chosen = candidates[index]
    draw(chosen, "Selected", "#008045", 2, 1)
    ax.fill(*motion.footprint(chosen.samples[0][1], ref.cfg).exterior.xy,
            color="#ed942b", label="Start")
    ax.set(aspect="equal", xlabel="CommonRoad x (m)", ylabel="CommonRoad y (m)")
    ax.legend(loc="best", fontsize=9)
    stations = [p[2] for p in chosen.samples]
    for row, title, x, y in (
            (0, "Centerline curvature (1/m)", ref.s, ref.k),
            (1, "Selected steering (degrees)", stations,
             [math.degrees(p[1].steer) for p in chosen.samples])):
        a = fig.add_subplot(grid[row, 1])
        a.axvspan(stations[0], stations[-1], color="#e0f3eb")
        a.plot(x, y, color="#15648a")
        a.set(xlim=(0, ref.finish), xlabel="Route station (m)", title=title)
        a.grid(alpha=.2)
    offsets = fig.add_subplot(grid[2, 1])
    for c in candidates:
        if not c.reason:
            offsets.plot([p[2] for p in c.samples], [p[3] for p in c.samples],
                         color="#56b4e9", lw=1, alpha=.75)
    offsets.axhline(0, color="#78818a", linestyle="--", lw=1)
    offsets.plot(stations, [p[3] for p in chosen.samples], color="#008045", lw=2)
    offsets.set(title="Lateral offset from centerline (m)", xlabel="Route station (m)")
    offsets.grid(alpha=.2)
    fig.suptitle(f"Station {stations[0]:.1f} m   /   candidate {index}   /   corridor cost {chosen.cost:.5f}")
    fig.savefig(folder / "trajectories.png", dpi=145)


def load_measurement(route, requested):
    """Read only a validated, matching live preview. Never substitute a nominal cone."""
    base = project.RUNS / "route_preview_curved_obstacle"
    paths = [requested] if requested else sorted(base.glob("run_*/summary.json"), reverse=True)
    target = route.report["obstacle"]
    for path in paths:
        if path.is_dir():
            path = path / "summary.json"
        doc = json.loads(path.read_text(encoding="utf-8-sig"))
        info = doc.get("obstacle", {})
        if (doc.get("status") == "preview_failed" or info.get("status") != "stationary"
                or not all(doc.get(k) == route.report[k] for k in
                           ("map", "map_sha256", "lanelet_ids", "encounter", "finish_station_m"))
                or not all(info.get(k) == target[k] for k in
                           ("blueprint", "station_m", "offset_m", "hard_margin_m", "clearance_margin_m"))
                or not all(info.get(k, {}).get("agrees") is True for k in
                           ("zero_yaw_comparison", "rotated_comparison"))
                or info.get("observations", 0) < 3
                or info.get("max_footprint_or_height_drift_m", math.inf) > .02):
            continue
        polygon = Polygon(info["measured_polygon_cr_xy_m"])
        if (not polygon.is_valid or polygon.area <= 0
                or not math.isclose(polygon.area, info["local_area_m2"], abs_tol=1e-8)
                or math.dist(polygon.centroid.coords[0], target["requested_cr_xy_m"]) > .02):
            raise ValueError(f"Inconsistent measured footprint in {path}")
        route.report["obstacle"] = info
        route.report["measurement_file"] = str(path.resolve())
        route.report["measurement_sha256"] = project.sha256(path)
        print(f"Measured cone | {path} | {polygon.area:.6f} m2")
        return curve.Obstacle(polygon, target["hard_margin_m"], target["clearance_margin_m"])
    raise ValueError(f"No matching verified curved_obstacle preview in {requested or base}")


def plot_comparison(ref, candidates, results, traces, folder, show_rejected):
    fig = Figure(figsize=(12, 8), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=(1.25, 1))
    ax = fig.add_subplot(grid[:, 0])
    panels = [fig.add_subplot(grid[i, 1]) for i in range(3)]
    obs = ref.obstacle
    for side in ("left", "right"):
        points = [(p[side+"_x_m"], p[side+"_y_m"]) for p in ref.geometry.samples]
        ax.plot(*zip(*points), color="#142b39", lw=1.5)
    ax.plot(ref.x, ref.y, "--", color="#77818a", lw=1, label="Centerline")
    for shape, color, label, alpha in (
            (obs.hard.buffer(obs.preferred), "#9855bd", "Preferred region", .2),
            (obs.hard, "#c72c42", "Hard exclusion", .5),
            (obs.shape, "#9e1835", "Cone", 1.)):
        ax.fill(*shape.exterior.xy, color=color, alpha=alpha, label=label)
    start = candidates[0].samples[0]
    ax.fill(*motion.footprint(start[1], ref.cfg).exterior.xy, color="#ee9e36", label="Start", alpha=.75)
    labeled = set()
    for c in candidates:
        if c.reason and (not show_rejected or c.reason == "duplicate"):
            continue
        label, color = ("Rejected", "#db695f") if c.reason else ("Feasible", "#52b0e8")
        points = [motion.body_center(q, ref.cfg) for _, q, *_ in c.samples]
        ax.plot(*zip(*points), color=color, lw=1, alpha=.6, label=None if label in labeled else label)
        labeled.add(label)
        panels[0].plot([p[0] for p in c.samples], [p[3] for p in c.samples],
                       color=color, lw=.8, alpha=.55)
    panels[1].axhline(obs.preferred, color="#9453b8", ls=":", label="Preferred")
    panels[1].axhline(0, color="#c72c42", lw=1)
    for profile, label, color, style in (
            ("safety_first", "Safety first", "#007c60", "-"),
            ("corridor_first", "Corridor first", "#c45b13", "--")):
        rows = traces[profile]
        ix = results[profile]["candidate"]
        ax.plot([p["x_m"] for p in rows], [p["y_m"] for p in rows], style, color=color,
                lw=2.2, label=f"{label}  /  {ix}")
        for panel, key in zip(panels, ("offset_m", "buffered_clearance_m", "steering_deg")):
            panel.plot([p["t_s"] for p in rows], [p[key] for p in rows], style, lw=2, color=color)
    for panel, title in zip(panels, ("Lateral offset (m)", "Gap to hard exclusion region (m)",
                                     "Steering angle (degrees)")):
        panel.set(title=title, xlabel="Plan time (s)")
        panel.grid(alpha=.18)
    close_times = [r["t_s"] for rows in traces.values() for r in rows
                   if r["buffered_clearance_m"] < obs.preferred + .5]
    if close_times:
        panels[1].set(xlim=(max(0., min(close_times)-.2), max(close_times)+.2),
                      ylim=(-.1, obs.preferred+1.5),
                      title="Near cone: gap to hard exclusion region (m)")
    panels[1].legend(fontsize=8)
    ax.set(aspect="equal", xlabel="CommonRoad x (m)", ylabel="CommonRoad y (m)")
    ax.legend(loc="lower right", fontsize=8)
    fig.suptitle(f"Station {start[2]:.1f} m   /   {sum(not c.reason for c in candidates)} feasible maneuvers")
    fig.savefig(folder / "trajectories.png", dpi=145)


def experiment(ref, station, args, root):
    folder = root / f"station_{station:03d}"
    folder.mkdir()
    start = ref.start(station, offset=args.offset, yaw_error_deg=args.yaw_error)
    candidates = curve.generate(ref, start)
    project.save_csv(folder / "candidates.csv", [
        dict(candidate=i, graph_vertex=sum(not p.reason for p in candidates[:i+1]) if not c.reason else "",
             target_offset_m=c.target, preview_shift_m=c.lead,
             status=c.reason or "feasible", last_valid_station_m=c.samples[-1][2],
             corridor_cost=c.cost if not c.reason else "", safety_cost=c.safety if not c.reason else "",
             min_obstacle_clearance_m=c.min_obstacle, min_edge_clearance_m=c.min_edge)
        for i, c in enumerate(candidates)])
    counts = Counter(c.reason or "feasible" for c in candidates)
    if counts["feasible"] < (1 if ref.obstacle else 2):
        raise RuntimeError(f"Station {station}: insufficient alternatives {counts}")
    built, by_id = curve.build_graph(ref, start, candidates)
    (folder / "graph.txt").write_text(built[-1], encoding="ascii")
    results, traces = {}, {}
    obs = ref.obstacle
    checked = curve.verify_costs(ref, candidates, by_id) if obs else None
    for profile in ("safety_first", "corridor_first"):
        index, rows, best = curve.solve(built, by_id, candidates, args.solver, profile, checked)
        chosen = candidates[index]
        outside = max(motion.footprint(p[1], ref.cfg).difference(ref.geometry.road).area
                      for p in chosen.samples)
        steer = max(abs(r["steering_deg"]) for r in rows)
        rate = max(abs(r["steering_rate_deg_s"]) for r in rows)
        if outside > 0 or steer > ref.cfg.max_abs_steering_deg + 1e-7 or rate > ref.rate + 1e-7:
            raise RuntimeError(f"Invalid selected trajectory at {station} m")
        results[profile] = dict(candidate=index, safety_cost=chosen.safety, corridor_cost=chosen.cost,
                                minimum_cost=best, end_station_m=rows[-1]["station_m"],
                                duration_s=rows[-1]["t_s"], max_abs_steering_deg=steer,
                                max_abs_rate_deg_s=rate, max_outside_m2=outside)
        if obs:
            for row, (_, q, *_) in zip(rows, chosen.samples, strict=True):
                body = motion.footprint(q, ref.cfg)
                row.update(obstacle_clearance_m=body.distance(obs.shape),
                           buffered_clearance_m=body.distance(obs.hard),
                           edge_clearance_m=body.distance(ref.geometry.road.boundary))
            traces[profile] = rows
            results[profile].update(min_obstacle_clearance_m=chosen.min_obstacle,
                                    min_edge_clearance_m=chosen.min_edge,
                                    minimum_cost_rule=profile.split("_")[0],
                                    verified_optimal=True)
        name = "selected_trajectory" if profile == "safety_first" else "corridor_first"
        project.save_csv(folder / (name+".csv"), rows)
    first, second = [r["candidate"] for r in results.values()]
    if obs:
        plot_comparison(ref, candidates, results, traces, folder, args.show_rejected)
        print(f"{station:2d} m | {len(by_id):2d} feasible | safety {first}, corridor {second} | "
              f"physical gaps {candidates[first].min_obstacle:.3f}, {candidates[second].min_obstacle:.3f} m")
        return dict(station_m=station, counts=dict(counts), profiles=results,
                    different_paths=first != second, candidates_with_safety_cost=sum(
                        c.safety > 0 and not c.reason for c in candidates))
    plot(ref, candidates, first, folder, args.show_rejected)
    if first != second:
        extra = folder / "corridor_first"
        extra.mkdir()
        plot(ref, candidates, second, extra, args.show_rejected)
    print(f"{station:2d} m | {len(by_id):2d} feasible | safety {first}, corridor {second} | "
          f"minimum {best:.6f} | end {rows[-1]['station_m']:.2f} m")
    return dict(station_m=station, counts=dict(counts), profiles=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("curved_encounter", "curved_obstacle"),
                        default="curved_encounter")
    parser.add_argument("--preview", type=Path, help="Choose a specific verified preview folder or summary.json")
    parser.add_argument("--solver", required=True, type=Path)
    parser.add_argument("--show-rejected", action="store_true")
    parser.add_argument("--offset", type=float, default=0., help="Initial lateral offset in meters")
    parser.add_argument("--yaw-error", type=float, default=0., help="Initial yaw error in degrees")
    args = parser.parse_args()
    if not args.solver.is_file():
        parser.error("Provide an existing planner executable")
    if not all(map(math.isfinite, (args.offset, args.yaw_error))):
        parser.error("Initial deviations must be finite")
    cfg = motion.model_from_dict(project.load("encounter")["model"])
    if args.preview and args.scenario != "curved_obstacle":
        parser.error("--preview requires --scenario curved_obstacle")
    route = route_preview.build_route(args.scenario)
    obstacle = load_measurement(route, args.preview) if args.scenario == "curved_obstacle" else None
    ref = curve.Reference(route, cfg, obstacle)
    root = project.next_run("curve_planning_curved_obstacle" if obstacle else "curve_planning")
    root.mkdir(parents=True)
    print("Offline curve planning |", root, flush=True)
    project.save_csv(root / "curvature.csv", [
        dict(station_m=s, x_m=x, y_m=y, yaw_rad=yaw, curvature_per_m=k,
             nominal_steering_deg=math.degrees(ref.steering(s, 4.)))
        for s, x, y, yaw, k in zip(ref.s, ref.x, ref.y, ref.yaw, ref.k)])
    report = dict(route=ref.geometry.report, solver_sha256=project.sha256(args.solver),
                  speed_mps=4., initial_offset_m=args.offset, yaw_error_deg=args.yaw_error,
                  status="running", tests=[])
    try:
        for station in (0, 15, 25, 32, 39, 48):
            report["tests"].append(experiment(ref, station, args, root))
        if obstacle:
            report["edge_margin_m"] = obstacle.edge_margin
            report["different_paths"] = sum(t["different_paths"] for t in report["tests"])
            project.save_csv(root / "comparison.csv", [
                dict(station_m=t["station_m"], feasible=t["counts"]["feasible"], profile=profile, **info)
                for t in report["tests"] for profile,info in t["profiles"].items()])
            print(f"Different paths: {report['different_paths']} of {len(report['tests'])}")
        report["status"] = "completed"
    except Exception as exc:
        report.update(status="failed", error=str(exc))
        raise
    finally:
        (root / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("6 stations | both profiles matched the best available costs |", root)


if __name__ == "__main__":
    main()
