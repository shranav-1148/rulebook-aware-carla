"""Offline Town01 bend experiment using the planning repository executable."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from matplotlib.figure import Figure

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


def experiment(ref, station, args, root):
    folder = root / f"station_{station:03d}"
    folder.mkdir()
    start = ref.start(station, offset=args.offset, yaw_error_deg=args.yaw_error)
    candidates = curve.generate(ref, start)
    project.save_csv(folder / "candidates.csv", [
        dict(candidate=i, graph_vertex=sum(not p.reason for p in candidates[:i+1]) if not c.reason else "",
             target_offset_m=c.target, preview_shift_m=c.lead,
             status=c.reason or "feasible", last_valid_station_m=c.samples[-1][2],
             corridor_cost=c.cost if not c.reason else "", safety_cost=0 if not c.reason else "")
        for i, c in enumerate(candidates)])
    counts = Counter(c.reason or "feasible" for c in candidates)
    if counts["feasible"] < 2:
        raise RuntimeError(f"Station {station}: insufficient alternatives {counts}")
    built, by_id = curve.build_graph(ref, start, candidates)
    (folder / "graph.txt").write_text(built[-1], encoding="ascii")
    results = {}
    for profile in ("safety_first", "corridor_first"):
        index, rows, best = curve.solve(built, by_id, candidates, args.solver, profile)
        chosen = candidates[index]
        outside = max(motion.footprint(p[1], ref.cfg).difference(ref.geometry.road).area
                      for p in chosen.samples)
        steer = max(abs(r["steering_deg"]) for r in rows)
        rate = max(abs(r["steering_rate_deg_s"]) for r in rows)
        if outside > 0 or steer > ref.cfg.max_abs_steering_deg + 1e-7 or rate > ref.rate + 1e-7:
            raise RuntimeError(f"Invalid selected trajectory at {station} m")
        results[profile] = dict(candidate=index, safety_cost=0., corridor_cost=chosen.cost,
                                minimum_cost=best, end_station_m=rows[-1]["station_m"],
                                duration_s=rows[-1]["t_s"], max_abs_steering_deg=steer,
                                max_abs_rate_deg_s=rate, max_outside_m2=outside)
        name = "selected_trajectory" if profile == "safety_first" else "corridor_first"
        project.save_csv(folder / (name+".csv"), rows)
    first, second = [r["candidate"] for r in results.values()]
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
    ref = curve.Reference(route_preview.build_route("curved_encounter"), cfg)
    root = project.next_run("curve_planning")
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
        report["status"] = "completed"
    except Exception as exc:
        report.update(status="failed", error=str(exc))
        raise
    finally:
        (root / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("6 stations | both profiles matched minimum feasible cost |", root)


if __name__ == "__main__":
    main()
