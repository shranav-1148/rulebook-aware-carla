"""Replay archived curved-obstacle graphs and compare independent CARLA drives."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess

import numpy as np
from matplotlib.figure import Figure
from shapely.geometry import Polygon

from . import curve_motion as curve, planning, project, route_preview

PROFILES = ("safety_first", "corridor_first")
COLORS = ("#067966", "#c95815")
LABELS = ("Safety first", "Corridor first")
EPS = 1e-9


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def check(condition, message):
    if not condition:
        raise ValueError(message)


def load_run(path, profile, digest, route):
    summary = read(path / "summary.json")
    check(summary["status"] == "goal_reached" and summary["profile"] == profile
          and summary["encounter_name"] == "curved_obstacle",
          f"Expected a completed curved_obstacle {profile} run at {path}")
    check(summary["solver_sha256"] == digest, f"Solver differs from {path}")
    for key in ("map", "lanelet_ids", "map_sha256", "finish_station_m", "turn_entry_m", "turn_exit_m"):
        check(summary["route"][key] == route.report[key], f"{path}: route mismatch in {key}")
    for key in ("blueprint", "station_m", "offset_m", "hard_margin_m", "clearance_margin_m"):
        check(summary["route"]["obstacle"][key] == route.report["obstacle"][key],
              f"{path}: obstacle mismatch in {key}")
    rows = table(path / "tracking.csv")
    decisions = table(path / "decisions.csv")
    check(len(rows) == summary["commands"]+1 and len(decisions) == summary["decisions"] > 0
          and sum(int(d["commands"]) for d in decisions) == summary["commands"],
          f"{path}: incomplete logs")
    fields = "t_s station_m x_m y_m yaw_rad speed_mps offset_m edge_clearance_m obstacle_clearance_m buffered_clearance_m"
    data = {k:np.array([float(r[k]) for r in rows]) for k in fields.split()}
    check(all(np.isfinite(v).all() for v in data.values()), f"{path}: invalid measurement")
    check(all(int(r["frame"]) == summary["start_frame"]+i for i,r in enumerate(rows))
          and np.allclose(np.diff(data["t_s"]), .05, atol=1e-7)
          and np.all(np.diff(data["station_m"]) > 0), f"{path}: discontinuous frames or station")
    return path, summary, data, decisions


def graph_data(folder, decision):
    raw = (folder / "graph.txt").read_bytes()
    lines = raw.splitlines()
    vertices, edges = map(int, lines[0].split())
    sink = vertices-1
    feasible = [r for r in table(folder / "candidates.csv") if r["status"] == "feasible"]
    choices = {int(r["graph_vertex"]): r for r in feasible}
    check(len(feasible) == int(decision["feasible"]) == sink-1
          and set(choices) == set(range(1, sink)) and edges == len(lines)-1 == 2*len(choices),
          f"{folder}: candidate mapping mismatch")
    expected = {}
    for vertex, row in choices.items():
        pair = float(row["safety_cost"]), float(row["corridor_cost"])
        check(all(math.isfinite(v) and v >= 0 for v in pair), f"{folder}: invalid cost")
        expected[0,vertex] = pair
        expected[vertex,sink] = (0.,0.)
    for line in lines[1:]:
        a,b,x,y = line.split()
        check(expected.pop((int(a),int(b)), None) == (float(x),float(y)),
              f"{folder}: graph disagrees with candidates.csv")
    return raw, choices, sink


def select(raw, choices, sink, solver, profile):
    proc = subprocess.run([str(solver),profile], input=raw, capture_output=True, timeout=30)
    if proc.returncode:
        raise RuntimeError(proc.stderr.decode(errors="replace"))
    ids = list(map(int, proc.stdout.split()))
    check(len(ids)==3 and ids[0]==0 and ids[1] in choices and ids[2]==sink, "Invalid solver path")
    selected = choices[ids[1]]
    keys = ("safety_cost","corridor_cost")
    if profile == "corridor_first":
        keys = keys[::-1]
    pool = list(choices.values())
    for key in keys:
        best = min(float(c[key]) for c in pool)
        pool = [c for c in pool if float(c[key]) <= best+EPS]
    check(selected in pool, f"Nonoptimal replay under {profile}")
    return selected


def reconstruct(ref, q, choice):
    metrics, reason = ref.measure(q)
    check(not reason, f"Invalid archived start: {reason}")
    c = curve.rollout(ref, q, metrics, float(choice["target_offset_m"]), float(choice["preview_shift_m"]))
    if not c.reason:
        curve.assess_obstacle(ref,c)
    check(not c.reason and math.isclose(c.safety,float(choice["safety_cost"]),abs_tol=EPS)
          and math.isclose(c.cost,float(choice["corridor_cost"]),abs_tol=EPS),
          f"Could not reproduce trajectory {choice['candidate']}")
    return np.array([(t,*planning.body_center(state,ref.cfg)) for t,state,*_ in c.samples])


def replay(run, route, solver):
    path, summary, data, decisions = run
    results = []
    for i, dec in enumerate(decisions,1):
        folder = path / f"decision_{i:02d}"
        doc = read(folder / "scenario.json")
        frame = int(dec["frame"])
        check(doc["observed_frame"] == frame and doc["profile"] == summary["profile"]
              and int(dec["decision"]) == i, f"{folder}: frame or profile mismatch")
        raw, choices, sink = graph_data(folder, dec)
        cfg = planning.model_from_dict(doc["model"])
        q = planning.State(**doc["start_state"])
        obs = curve.Obstacle(Polygon(doc["obstacle_polygon_cr_xy_m"]),doc["hard_margin_m"],
                             doc["clearance_margin_m"], doc["edge_margin_m"])
        ref = curve.Reference(route, cfg, obs)
        item = dict(source_profile=summary["profile"], decision=i, frame=frame,
                    station_m=float(dec["station_m"]), feasible=len(choices),
                    graph_sha256=hashlib.sha256(raw).hexdigest())
        paths = []
        for profile in PROFILES:
            choice = select(raw, choices, sink, solver, profile)
            trace = reconstruct(ref,q,choice)
            paths.append(trace)
            item[profile+"_id"] = int(choice["candidate"])
            for key in ("safety_cost","corridor_cost","min_obstacle_clearance_m"):
                item[profile+"_"+key] = float(choice[key])
            if profile == summary["profile"]:
                saved = table(folder / "selected_trajectory.csv")
                original = np.array([[float(r[k]) for k in ("t_s","x_m","y_m")] for r in saved])
                check(choice["candidate"] == dec["candidate"] and trace.shape == original.shape
                      and np.allclose(trace,original,rtol=0,atol=1e-6)
                      and all(int(r["source_frame"]) == frame and r["profile"] == profile for r in saved),
                      f"{folder}: recorded winner did not reproduce")
        a,b = paths
        n = min(len(a),len(b))
        check(np.allclose(a[:n,0],b[:n,0]), "Plan time grids differ")
        distances = np.linalg.norm(a[:n,1:]-b[:n,1:],axis=1)
        window = min(.5, int(dec["commands"])*.05, a[n-1,0])
        times = np.unique(np.append(a[a[:,0]<window,0],window))
        gap = np.hypot(*(np.interp(times,a[:,0],a[:,k])-np.interp(times,b[:,0],b[:,k])
                         for k in (1,2)))
        item.update(different_candidate=item["safety_first_id"]!=item["corridor_first_id"],
                    max_plan_gap_common_horizon_m=float(max(distances)), prefix_s=float(window),
                    max_prefix_gap_m=float(max(gap)), different_prefix=bool(max(gap)>1e-6))
        results.append(item)
    return results


def metrics(run):
    path,s,d,_ = run
    t = d["t_s"]
    def integrate(v):
        return float(np.sum(np.diff(t)*(v[1:]+v[:-1])*.5))
    # Estimate threshold crossing times between consecutive physics ticks.
    deficit = s["preferred_clearance_m"]-d["buffered_clearance_m"]
    seconds = 0.
    for a,b,dt in zip(deficit, deficit[1:], np.diff(t)):
        if min(a,b)>0:
            seconds += dt
        elif max(a,b)>0:
            seconds += dt*max(a,b)/abs(a-b)
    safety = integrate(np.maximum(0.,deficit))
    corridor = integrate(d["offset_m"]**2)
    check(math.isclose(safety,s["realized_safety_cost"],abs_tol=EPS)
          and math.isclose(corridor,s["realized_corridor_cost"],abs_tol=EPS),
          f"{path}: realized costs disagree with summary")
    i = int(np.argmin(d["obstacle_clearance_m"]))
    return dict(profile=s["profile"],run=str(path),decisions=s["decisions"],commands=s["commands"],
                duration_s=float(t[-1]),initial_speed_mps=d["speed_mps"][0],
                min_obstacle_clearance_m=d["obstacle_clearance_m"][i],
                min_road_clearance_m=min(d["edge_clearance_m"]),closest_station_m=d["station_m"][i],
                signed_offset_at_closest_m=d["offset_m"][i],max_abs_offset_m=max(abs(d["offset_m"])),
                mean_abs_offset_m=integrate(abs(d["offset_m"]))/t[-1],
                estimated_preferred_violation_s=float(seconds),max_deficit_m=max(0.,max(deficit)),
                realized_safety_cost=safety,realized_corridor_cost=corridor,
                sampled_intersection=s["sampled_intersection"],hard_margin_violation=s["hard_margin_violation"],
                max_outside_m2=s["max_abs_outside_m2"],max_position_error_m=s["max_abs_position_error_m"])


def align(runs):
    a,b = [r[2] for r in runs]
    start = max(a["station_m"][0],b["station_m"][0])
    end = min(a["station_m"][-1],b["station_m"][-1])
    stations = np.linspace(start,end,math.ceil((end-start)/.05)+1)
    aligned = dict(station_m=stations)
    for profile,d in zip(PROFILES,(a,b)):
        for key in ("x_m","y_m","offset_m","obstacle_clearance_m","edge_clearance_m","t_s"):
            aligned[profile+"_"+key] = np.interp(stations,d["station_m"],d[key])
    aligned["separation_m"] = np.hypot(*(aligned["safety_first_"+k]-aligned["corridor_first_"+k]
                                         for k in ("x_m","y_m")))
    return aligned


def style(ax, title, xlabel="Route station (m)"):
    ax.set_title(title, loc="left", fontsize=11, weight="bold", color="#1b3344")
    ax.set_xlabel(xlabel,fontsize=9)
    ax.grid(alpha=.17)
    ax.spines[["top","right"]].set_visible(False)
    ax.tick_params(labelsize=9)


def figures(root, runs, route, aligned, replays):
    fig = Figure(figsize=(13,8),layout="constrained")
    grid = fig.add_gridspec(3,2)
    ax = fig.add_subplot(grid[:,0])
    panels = [fig.add_subplot(grid[i,1]) for i in range(3)]
    info = runs[0][1]["route"]["obstacle"]
    shape = Polygon(info["measured_polygon_cr_xy_m"])
    hard = shape.buffer(info["hard_margin_m"])
    for side in ("left","right"):
        ax.plot(*zip(*[(p[side+"_x_m"],p[side+"_y_m"]) for p in route.samples]),color="#253e4f")
    ax.plot(*zip(*[p[1:] for p in route.route]),":",color="#728493",label="Centerline")
    ax.fill(*hard.buffer(info["clearance_margin_m"]).exterior.xy,color="#9957cb",alpha=.22,
            label="Preferred region")
    ax.fill(*hard.exterior.xy,color="#af263b",label="Cone + hard margin")
    for run, label, color, ls in zip(runs,LABELS,COLORS,("-","--")):
        d = run[2]
        ax.plot(d["x_m"],d["y_m"],ls,color=color,lw=2.3,label=label)
        for panel,key in zip(panels,("offset_m","obstacle_clearance_m","edge_clearance_m")):
            panel.plot(d["station_m"],d[key],ls,lw=2,color=color)
    style(ax,"Measured vehicle centers through the bend","CommonRoad x (m)")
    ax.set(aspect="equal",ylabel="CommonRoad y (m)")
    ax.legend(loc="lower right",fontsize=9)
    for panel,title in zip(panels,("Signed centerline offset (m)","Physical cone clearance (m)",
                                   "Road-edge clearance (m)")):
        style(panel,title)
        panel.axvline(info["station_m"],color="#778899",alpha=.45,lw=1)
    panels[1].set(xlim=(info["station_m"]-7,info["station_m"]+7),ylim=(0,4))
    panels[1].axhline(info["hard_margin_m"]+info["clearance_margin_m"],ls=":",color="#9054bd",label="Preferred")
    panels[1].axhline(info["hard_margin_m"],ls=":",color="#af263b",label="Hard margin")
    panels[1].legend(fontsize=8,loc="upper center",ncol=2)
    panels[2].axhline(runs[0][1]["edge_margin_m"],ls=":",color="#af263b",label="Planning margin")
    panels[2].legend(fontsize=8,loc="lower left")
    fig.suptitle("Curved obstacle   /   Closed-loop driving",fontsize=16,weight="bold")
    fig.savefig(root/"driven_trajectories.png",dpi=150)

    fig = Figure(figsize=(12,8),layout="constrained")
    axes = fig.subplots(2,2)
    for i,(key,title) in enumerate((("buffered_clearance_m","Cumulative safety cost (m · s)"),
                                    ("offset_m","Cumulative corridor cost (m² · s)"))):
        panel = axes[0,i]
        for run,label,color,ls in zip(runs,LABELS,COLORS,("-","--")):
            d = run[2]
            v = np.maximum(0.,run[1]["preferred_clearance_m"]-d[key]) if i==0 else d[key]**2
            accumulated = np.r_[0., np.cumsum(np.diff(d["t_s"])*(v[1:]+v[:-1])*.5)]
            panel.plot(d["t_s"],accumulated,ls,lw=2.2,color=color,label=f"{label}  {accumulated[-1]:.4f}")
        style(panel,title,"Elapsed simulation time (s)")
        panel.legend(loc="upper left",fontsize=9)
    panel = axes[1,0]
    style(panel,"Driven separation at equal stations (m)")
    panel.fill_between(aligned["station_m"],0,aligned["separation_m"],color="#d8e7f1")
    panel.plot(aligned["station_m"],aligned["separation_m"],color="#235677")
    panel = axes[1,1]
    style(panel,"Same-graph replay   /   maximum prefix gap (cm)","Decision station (m)")
    for rows,label,color,marker in zip(replays,LABELS,COLORS,("o","x")):
        panel.scatter([r["station_m"] for r in rows],[100*r["max_prefix_gap_m"] for r in rows],
                      color=color,marker=marker,label=label+" source",s=25)
    panel.legend(fontsize=9)
    fig.suptitle("Rule violations and trajectory divergence",fontsize=16,weight="bold")
    fig.savefig(root/"rule_costs.png",dpi=150)


def compare(args):
    solver = args.solver.resolve()
    digest = project.sha256(solver)
    route = route_preview.build_route("curved_obstacle")
    baseline = load_run(args.baseline.resolve(),PROFILES[0],digest,route)
    runs = [baseline]
    other = args.driven
    if args.drive:
        from .capture import capture
        other = capture(moving=True,shadow_solver=solver,closed_loop=True,repeat=True,
                        profile=PROFILES[1],to_goal=True,scenario_name="curved_obstacle")
    if other:
        runs.append(load_run(Path(other).resolve(),PROFILES[1],digest,route))
        a,b = [r[1] for r in runs]
        for key in ("goal_station_m","edge_margin_m","wheel_curvature_gain","command_gain_deg",
                    "planned_steer_weight","hard_margin_m","preferred_clearance_m"):
            check(a[key]==b[key], f"Different driving configuration: {key}")
        models = [read(r[0]/"decision_01"/"scenario.json")["model"] for r in runs]
        for model in models:
            model.pop("speed_initial_mps",None)
        check(models[0]==models[1],"Different vehicle models")
    root = project.next_run("priority_comparison_curved_obstacle")
    root.mkdir(parents=True)
    print("Comparison output |",root,flush=True)
    report = dict(solver_sha256=digest,graph_replay={},drives=[metrics(r) for r in runs])
    replays = []
    for run in runs:
        profile = run[1]["profile"]
        rows = replay(run,route,solver)
        replays.append(rows)
        project.save_csv(root/(profile+"_graphs.csv"),rows)
        stats = dict(graphs=len(rows),recorded_winners_reproduced=len(rows),
                     different_candidates=sum(r["different_candidate"] for r in rows),
                     different_prefixes=sum(r["different_prefix"] for r in rows))
        report["graph_replay"][profile] = stats
        print(f"{profile} graphs | {len(rows)} reproduced | {stats['different_candidates']} different winners"
              f" | {stats['different_prefixes']} different control-window paths (>1 micrometre)")
    if len(runs)==2:
        project.save_csv(root/"driven_comparison.csv",report["drives"])
        aligned = align(runs)
        project.save_csv(root/"station_comparison.csv",[dict(zip(aligned,row)) for row in zip(*aligned.values())])
        a,b = [r[2] for r in runs]
        peak = int(np.argmax(aligned["separation_m"]))
        yaw = a["yaw_rad"][0]-b["yaw_rad"][0]
        shapes = [Polygon(r[1]["route"]["obstacle"]["measured_polygon_cr_xy_m"]) for r in runs]
        report.update(initial_center_difference_m=math.hypot(a["x_m"][0]-b["x_m"][0],a["y_m"][0]-b["y_m"][0]),
                      initial_yaw_difference_deg=abs(math.degrees(planning.wrap(yaw))),
                      initial_speed_difference_mps=abs(a["speed_mps"][0]-b["speed_mps"][0]),
                      cone_footprint_difference_m=shapes[0].hausdorff_distance(shapes[1]),
                      max_station_aligned_separation_m=aligned["separation_m"][peak],
                      station_at_max_separation_m=aligned["station_m"][peak])
        figures(root,runs,route,aligned,replays)
        for d in report["drives"]:
            print(f"{d['profile']} | cone {d['min_obstacle_clearance_m']:.3f} m | road {d['min_road_clearance_m']:.3f} m"
                  f" | below preferred {d['estimated_preferred_violation_s']:.3f} s"
                  f" | safety {d['realized_safety_cost']:.6f} | corridor {d['realized_corridor_cost']:.6f}")
        print(f"Peak driven separation {aligned['separation_m'][peak]:.3f} m at station {aligned['station_m'][peak]:.2f} m")
    (root/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("Comparison completed |",root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline",type=Path,help="Completed safety_first run folder")
    parser.add_argument("--solver",type=Path,default=Path("planner.exe"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--drive",action="store_true",help="Drive one new corridor_first encounter in CARLA, then compare")
    mode.add_argument("--driven",type=Path,help="Compare a saved corridor_first run without starting CARLA")
    args = parser.parse_args()
    if not args.solver.is_file():
        parser.error("Provide the same solver executable used for the recorded run")
    compare(args)


if __name__ == "__main__":
    main()
