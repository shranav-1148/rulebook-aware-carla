"""Compare rule priorities on identical graphs and on recorded Town01 drives."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from . import project
from .geometry import route_projection
from .planning_planner_run import build_graph, select_graph

PROFILES = ("safety_first", "corridor_first")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def compare_frame(folder, solver):
    doc = read_json(folder / "scenario.json")
    built = build_graph(doc)
    result = dict(decision=folder.name, frame=doc["observed_frame"], candidates=len(built[1]),
                  graph_sha256=hashlib.sha256(built[3].encode()).hexdigest())
    samples = []
    ids = []
    for profile in PROFILES:
        rows, path = select_graph(built, solver, profile)
        samples.append(rows)
        ids.append([n.node_id for n in path])
        for i, name in enumerate(("clearance_deficit", "squared_offset")):
            result[f"{profile}_{name}"] = sum(n.costs[i] for n in path[1:])
    distances = [(a["t_s"], math.hypot(a["x_m"]-b["x_m"], a["y_m"]-b["y_m"]))
                 for a, b in zip(*samples)]
    result.update(shared_duration_s=distances[-1][0], same_path=ids[0] == ids[1], max_separation_m=max(d for _, d in distances),
                  first_half_second_max_separation_m=max(d for t,d in distances if t <= 0.50000001))
    return result


def driven(folder, route):
    summary = read_json(folder / "summary.json")
    if summary["status"] not in ("completed", "goal_reached"):
        raise ValueError(f"Incomplete run: {folder}")
    with (folder / "controls.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    rows.append(read_json(folder / "terminal.json"))
    initial = read_json(folder / "decision_01" / "scenario.json")
    profile = summary.get("profile", "safety_first")  # Earlier repeat runs were safety-first only.
    signed = [route_projection(route, float(r["x_m"]), float(r["y_m"]))[1] for r in rows]
    offsets = list(map(abs, signed))
    closest = min(range(len(rows)), key=lambda i: float(rows[i]["clearance_m"]))
    return dict(run=str(folder), encounter_name=summary.get("encounter_name","encounter"), profile=profile, initial_body_center=initial["measured_body_center_cr_xy_m"],
                initial_yaw_rad=initial["start_state"]["yaw"], initial_speed_mps=initial["start_state"]["v"],
                decisions=summary["decisions"], commands=summary["commands"], duration_s=summary["duration_s"],
                mean_abs_centerline_offset_m=sum(offsets)/len(offsets), max_abs_centerline_offset_m=max(offsets),
                signed_centerline_offset_at_min_clearance_m=signed[closest],
                abs_centerline_offset_at_min_clearance_m=offsets[closest],
                min_clearance_m=summary["min_sampled_clearance_m"], intersection=summary["sampled_intersection"],
                progress_m=summary["actual_route_progress_m"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("--solver", type=Path, default=Path("planner.exe"))
    parser.add_argument("--driven", type=Path, metavar="CORRIDOR_RUN")
    args = parser.parse_args()
    if args.driven:
        route, _, _ = project.assets()
        results = [driven(folder, route) for folder in (args.baseline, args.driven)]
        if [r["profile"] for r in results] != list(PROFILES):
            parser.error("Expected a safety-first baseline followed by a corridor-first run")
        if results[0]["encounter_name"] != results[1]["encounter_name"]:
            parser.error("Use safety-first and corridor-first runs from the same encounter")
        filename = "driven_comparison.csv"
    else:
        summary = read_json(args.baseline / "summary.json")
        if summary["status"] not in ("completed", "goal_reached") or summary["decisions"] < 1:
            parser.error("Expected a completed baseline")
        results = [compare_frame(args.baseline/f"decision_{i:02d}", args.solver) for i in range(1,summary["decisions"]+1)]
        filename = "same_graph_comparison.csv"
        print("Different paths:", sum(not r["same_path"] for r in results), "of", len(results))
        print("Different first half-second (>1 micrometre):",
              sum(r["first_half_second_max_separation_m"] > 1e-6 for r in results), "of", len(results))
    folder = project.next_run("priority_comparison")
    folder.mkdir(parents=True)
    project.save_csv(folder/filename, results)
    if args.driven:
        print(json.dumps(results, indent=2))
    print(folder/filename)


if __name__ == "__main__":
    main()
