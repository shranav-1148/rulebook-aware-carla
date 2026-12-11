"""Obstacle-free, constant-speed bicycle rollouts on a lanelet route."""
from dataclasses import dataclass
from itertools import product
import math

import numpy as np
from shapely.geometry import Polygon
from shapely.prepared import prep

from . import planning as motion
from .planning_planner_run import select_graph


class Reference:
    def __init__(self, geometry, cfg):
        self.geometry = geometry
        self.cfg = cfg
        self.prepared = prep(geometry.road)
        self.empty = Polygon()
        s, x, y = np.array(geometry.route).T
        self.finish = s[-1]
        self.s = np.linspace(0, self.finish, math.ceil(self.finish / .1) + 1)
        self.x = np.interp(self.s, s, x)
        self.y = np.interp(self.s, s, y)
        # Average segment headings over a short symmetric window before differentiating.
        def chord(values):
            return (np.interp(self.s + .9, self.s, values)
                    - np.interp(self.s - .9, self.s, values))
        self.yaw = np.unwrap(np.arctan2(chord(self.y), chord(self.x)))
        self.k = np.gradient(self.yaw, self.s)
        self.peak = float(np.max(np.abs(self.k)))
        self.rate = max(abs(r) for r in cfg.steering_rates_deg_s)

    def at(self, values, station):
        return float(np.interp(station, self.s, values))

    def steering(self, s, speed, lead=0.):
        # Average curvature across the distance needed to ramp the steering.
        # Preview from the body center to start turning ahead of the rear axle.
        wheelbase = self.cfg.wheelbase_m
        preview = s + lead
        span = max(1., speed * math.degrees(math.atan(wheelbase * self.peak)) / self.rate)
        k = (self.at(self.yaw, preview + span/2) - self.at(self.yaw, preview - span/2)) / span
        return math.atan(wheelbase * k)

    def start(self, station, speed=4., offset=0., yaw_error_deg=0.):
        tangent = self.at(self.yaw, station)
        steer = self.steering(station, speed)
        yaw = motion.wrap(tangent - math.atan(.5 * math.tan(steer)) + math.radians(yaw_error_deg))
        half = self.cfg.wheelbase_m / 2
        return motion.State(self.at(self.x, station) - offset * math.sin(tangent) - half * math.cos(yaw),
                            self.at(self.y, station) + offset * math.cos(tangent) - half * math.sin(yaw),
                            yaw, speed, steer)

    def measure(self, q):
        metrics, reason = motion.evaluate(q, self.cfg, self.geometry.route, self.geometry.road,
                                          self.prepared, self.empty)
        if reason:
            return None, reason
        if not self.prepared.covers(motion.footprint(q, self.cfg)):
            return None, "road_footprint"
        return metrics[:3], None


@dataclass
class Candidate:
    target: float
    lead: float
    samples: list
    rates: list
    cost: float = 0.
    reason: str = ""


def rollout(ref, start, metrics, target, lead):
    cfg = ref.cfg
    dt = cfg.integration_dt_s
    steps = round(cfg.dt_s * cfg.horizon_steps / dt)
    q = start
    s, d, psi = metrics
    c = Candidate(target, lead, [(0., q, s, d, psi)], [0.])
    for i in range(1, steps + 1):
        nominal = ref.steering(s + q.v * dt, q.v, lead)
        tangent = ref.at(ref.yaw, s)
        heading_error = motion.wrap(q.yaw - tangent + math.atan(.5 * math.tan(ref.steering(s, q.v))))
        desired = nominal - .08 * (d - target) - .65 * heading_error
        rate = min(ref.rate, max(-ref.rate, math.degrees(desired - q.steer) / dt))
        q = motion.rk4_step(q, 0., rate, dt, cfg.wheelbase_m)
        measurement, reason = ref.measure(q)
        if reason:
            c.reason = reason
            break
        prev_s, prev_d = s, d
        s, d, psi = measurement
        c.samples.append((i * dt, q, s, d, psi))
        c.rates.append(rate)
        c.cost += dt * (prev_d**2 + d**2) / 2
        if s <= prev_s:
            c.reason = "no_forward_progress"
            break
        if s >= ref.finish - 1e-7:
            break
    if not c.reason and s < min(metrics[0] + 24., ref.finish) - 1e-7:
        c.reason = "insufficient_progress"
    return c


def generate(ref, start):
    metrics, reason = ref.measure(start)
    if reason:
        raise ValueError(f"Infeasible initial state: {reason}")
    candidates = []
    seen = set()
    for target, lead in product((0., -.15, .15, -.3, .3, -.45, .45), (0., -.5, .5, -1., 1.)):
        c = rollout(ref, start, metrics, target, lead)
        if not c.reason:
            key = tuple(round(sample[1].steer, 7) for sample in c.samples)
            if key in seen:
                c.reason = "duplicate"
            seen.add(key)
        candidates.append(c)
    return candidates


def build_graph(ref, start, candidates):
    """One full maneuver per edge, followed by a common zero-cost sink."""
    s, d, psi = ref.measure(start)[0]
    nodes = [motion.Node(0, 0, start, None, None, s, d, psi, (0., 0., 0.), [])]
    edges = []
    by_id = {}
    for index, c in enumerate(candidates):
        if c.reason:
            continue
        vertex = len(nodes)
        by_id[vertex] = index
        _, q, s, d, psi = c.samples[-1]
        # samples_of expects a constant rate per edge. Restore individual rates after selection.
        nodes.append(motion.Node(vertex, 1, q, 0, (0., 0.), s, d, psi,
                                 (0., c.cost, 0.), c.samples[1:]))
        edges.append(f"0 {vertex} 0 {c.cost:.17g}")
    if not by_id:
        raise ValueError("No feasible curved maneuvers")
    sink = len(nodes)
    edges.extend(f"{vertex} {sink} 0 0" for vertex in by_id)
    graph = "\n".join([f"{sink+1} {len(edges)}", *edges, ""])
    return (nodes, set(by_id), ref.cfg, graph), by_id


def solve(built, by_id, candidates, solver, profile):
    rows, path = select_graph(built, solver, profile)
    index = by_id[path[-1].node_id]
    chosen = candidates[index]
    for row, rate in zip(rows, chosen.rates, strict=True):
        row["steering_rate_deg_s"] = rate
    # Independent integration from offsets. Safety cost is zero for every candidate.
    def integral(c):
        return math.fsum((b[0]-a[0]) * (a[3]**2 + b[3]**2) / 2
                         for a, b in zip(c.samples, c.samples[1:]))
    best = min(integral(candidates[i]) for i in by_id.values())
    if not math.isclose(integral(chosen), best, rel_tol=1e-8, abs_tol=1e-9):
        raise RuntimeError(f"{profile} selected cost {chosen.cost}, minimum {best}")
    return index, rows, best
