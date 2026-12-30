"""Constant-speed bicycle rollouts on a lanelet route."""
from dataclasses import dataclass
from itertools import product
import math

import numpy as np
from shapely.geometry import Polygon
from shapely.prepared import prep

from . import planning as motion
from .planning_planner_run import select_graph


class Obstacle:
    """The preferred separation is measured from the buffered footprint."""
    def __init__(self, polygon, hard_margin, preferred, edge_margin=.12):
        if polygon.is_empty or not polygon.is_valid or polygon.area <= 0:
            raise ValueError("Invalid obstacle polygon")
        if not all(math.isfinite(x) and x > 0 for x in (hard_margin, preferred, edge_margin)):
            raise ValueError("Invalid obstacle or road margins")
        self.shape = polygon
        self.hard = polygon.buffer(hard_margin)
        self.preferred = preferred
        self.edge_margin = edge_margin


class Reference:
    def __init__(self, geometry, cfg, obstacle=None):
        self.obstacle = obstacle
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
    safety: float = 0.
    min_obstacle: float | None = None
    min_edge: float | None = None


def assess_obstacle(ref, candidate):
    """Apply the live road clearance rule and integrate safety over all sampled poses."""
    obstacle = ref.obstacle
    boundary = ref.geometry.road.boundary
    previous = 0.
    previous_t = 0.
    for t, q, *_ in candidate.samples:
        body = motion.footprint(q, ref.cfg)
        edge = body.distance(boundary)
        gap = body.distance(obstacle.shape)
        if t == 0:
            initial = min(edge, obstacle.edge_margin)
            candidate.min_edge, candidate.min_obstacle = edge, gap
        candidate.min_edge = min(candidate.min_edge, edge)
        candidate.min_obstacle = min(candidate.min_obstacle, gap)
        if body.intersects(obstacle.hard):
            candidate.reason = "hard_obstacle_collision"
            return
        if edge < initial + (obstacle.edge_margin-initial)*min(1., t):
            candidate.reason = "road_clearance"
            return
        deficit = max(0., obstacle.preferred-body.distance(obstacle.hard))
        candidate.safety += (t-previous_t)*(previous+deficit)/2
        previous, previous_t = deficit, t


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
        if not c.reason and ref.obstacle is not None:
            assess_obstacle(ref, c)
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
                                 (c.safety, c.cost, 0.), c.samples[1:]))
        edges.append(f"0 {vertex} {c.safety:.17g} {c.cost:.17g}")
    if not by_id:
        raise ValueError("No feasible curved maneuvers")
    sink = len(nodes)
    edges.extend(f"{vertex} {sink} 0 0" for vertex in by_id)
    graph = "\n".join([f"{sink+1} {len(edges)}", *edges, ""])
    return (nodes, set(by_id), ref.cfg, graph), by_id


def verify_costs(ref, candidates, by_id):
    """Recompute both costs directly from poses, independent of graph edge weights."""
    from .geometry import route_projection
    from math import fsum
    checked = {}
    obs = ref.obstacle
    for index in by_id.values():
        c = candidates[index]
        values = []
        for t, q, *_ in c.samples:
            body = motion.footprint(q, ref.cfg)
            gap = body.distance(obs.hard)
            if gap <= 0 or not ref.prepared.covers(body):
                raise RuntimeError(f"Invalid footprint in graph candidate {index}")
            offset = route_projection(ref.geometry.route, *motion.body_center(q, ref.cfg))[1]
            values.append((t, max(0., obs.preferred-gap), offset**2))
        pair = tuple(fsum((b[0]-a[0]) * (a[k]+b[k])/2
                          for a,b in zip(values, values[1:])) for k in (1,2))
        if not all(math.isclose(x,y,abs_tol=1e-10) for x,y in zip(pair,(c.safety,c.cost))):
            raise RuntimeError(f"Cost mismatch for candidate {index}")
        checked[index] = pair
    return checked


def solve(built, by_id, candidates, solver, profile, checked=None):
    rows, path = select_graph(built, solver, profile)
    index = by_id[path[-1].node_id]
    chosen = candidates[index]
    for row, rate in zip(rows, chosen.rates, strict=True):
        row["steering_rate_deg_s"] = rate
    if checked is None:
        # Keep the original obstacle-free runner and live controller interface.
        if any(candidates[i].safety for i in by_id.values()):
            raise ValueError("Obstacle costs require independent verification")
        checked = {i: (0., math.fsum((b[0]-a[0])*(a[3]**2+b[3]**2)/2
                       for a,b in zip(candidates[i].samples, candidates[i].samples[1:])))
                   for i in by_id.values()}
    def rank(i):
        pair = checked[i]
        return pair if profile == "safety_first" else pair[::-1]
    best = min(by_id.values(), key=rank)
    if not all(math.isclose(x,y,rel_tol=1e-8,abs_tol=1e-9)
               for x,y in zip(rank(index),rank(best))):
        raise RuntimeError(f"{profile} selected {rank(index)}, minimum {rank(best)}")
    return index, rows, rank(best)[0]
