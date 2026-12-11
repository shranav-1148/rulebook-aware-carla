"""Run the planning repo solver on a small Town01 bicycle-motion graph."""
import argparse
import math
import subprocess
from pathlib import Path

from shapely.prepared import prep

from . import planning as motion
from . import project


def build_graph(doc):
    route, (road, _), _ = project.assets()
    cfg = motion.model_from_dict(doc["model"])
    start = project.start_from_case(doc, cfg)
    hard = project._obstacle(doc)
    prepared = prep(road)
    initial, reason = motion.evaluate(start, cfg, route, road, prepared, hard)
    if reason:
        raise ValueError(f"Infeasible start: {reason}")
    station, offset, heading = initial[:3]
    required_progress = doc["min_progress_m"]
    finish = doc.get("goal_station_m")
    terminal = finish if finish is not None and finish - station <= required_progress else None
    required_station = terminal if terminal is not None else station + required_progress
    root = motion.Node(0, 0, start, None, None, station, offset, heading, (0, 0, 0), [])
    nodes = [root]
    edges = []
    goals = set()
    children = {}
    # A four-step steering pulse shifts the car sideways and restores steering.
    # Try different pulse starts, both directions, and straight driving.
    max_rate = max(abs(r) for r in cfg.steering_rates_deg_s)
    # A zero steering rate holds the measured wheel angle. If all original
    # candidates fail, also try unwinding that angle before the lateral pulse.
    recovery_steps = (min(cfg.horizon_steps, math.ceil(abs(math.degrees(start.steer)) /
                      (max_rate * cfg.dt_s))) if max_rate else 0)
    prefixes = (0, recovery_steps) if recovery_steps else (0,)
    for prefix_steps in prefixes:
        for rate in sorted({r * scale for r in cfg.steering_rates_deg_s for scale in (0.125, 0.25, 0.5, 1.0)}):
            for delay in range(max(1, cfg.horizon_steps - prefix_steps - 3)):
                parent = root
                for step in range(cfg.horizon_steps):
                    pulse = step - prefix_steps - delay
                    steer = (rate, -rate, -rate, rate)[pulse] if 0 <= pulse < 4 else 0
                    if step < prefix_steps:
                        steer = max(-max_rate, min(max_rate, -math.degrees(parent.state.steer) / cfg.dt_s))
                    key = (parent.node_id, steer)
                    if key not in children:
                        result, _ = motion.primitive(parent, 0, steer, cfg, route, road, prepared, hard, terminal)
                        children[key] = None
                        if result:
                            samples, costs, s, d, psi = result
                            node = motion.Node(len(nodes), step + 1, samples[-1][1], parent.node_id,
                                               (0, steer), s, d, psi, costs, samples)
                            nodes.append(node)
                            children[key] = node
                            edges.append((parent.node_id, node.node_id, *costs[:2]))
                    parent = children[key]
                    if parent is None or (terminal is not None and parent.station >= terminal):
                        break
                if parent and parent.station >= required_station:
                    goals.add(parent.node_id)
        if goals:
            break
    if not goals:
        raise ValueError("No constant-speed maneuver reaches the encounter goal")
    sink = len(nodes)
    edges.extend((i, sink, 0, 0) for i in sorted(goals))
    lines = [f"{sink + 1} {len(edges)}"]
    lines.extend(" ".join(map(str, edge)) for edge in edges)
    return nodes, goals, cfg, "\n".join(lines) + "\n"


def solve_scenario(scenario, solver, profile):
    built = build_graph(scenario)
    rows, path = select_graph(built, solver, profile)
    return rows, len(built[1]), path[-1].station - path[0].station


def select_graph(built, solver, profile):
    nodes, goals, cfg, graph = built
    result = subprocess.run([str(solver.resolve()), profile], input=graph,
                            capture_output=True, text=True, check=True)
    ids = list(map(int, result.stdout.split()))
    if (not 3 <= len(ids) <= cfg.horizon_steps + 2 or ids[0] != 0 or ids[-1] != len(nodes)
            or ids[-2] not in goals or any(i < 0 or i >= len(nodes) for i in ids[:-1])):
        raise RuntimeError("Solver returned an incomplete path")
    path = [nodes[i] for i in ids[:-1]]
    if any(child.parent != parent.node_id for parent, child in zip(path, path[1:])):
        raise RuntimeError("Solver returned a disconnected path")
    rows = motion.samples_of(path, cfg, profile)
    return rows, path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--solver", type=Path, required=True)
    parser.add_argument("--profile", choices=("safety_first", "corridor_first"), default="safety_first")
    parser.add_argument("--scenario", default="encounter", help="Scenario filename without .json")
    parser.add_argument("--show", action="store_true", help="Replay the selected trajectory in Town01")
    args = parser.parse_args()
    scenario = project.load(args.scenario)
    print("Planning from", args.scenario, "| frame", scenario.get("observed_frame", "unknown"))
    rows, count, progress = solve_scenario(scenario, args.solver, args.profile)
    folder = project.next_run("planning_" + args.scenario)
    folder.mkdir(parents=True)
    output = folder / (args.profile + ".csv")
    project.save_csv(output, rows)
    print(f"{count} feasible maneuvers, {len(rows)} samples, "
          f"{progress:.2f} m progress")
    print(output)
    if args.show:
        from .carla_view import run
        run(args.scenario, trajectory=output)


if __name__ == "__main__":
    main()
