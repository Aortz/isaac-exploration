"""A mission's points as a timed route, flown the way TEVV's own follower does (mns_component_adaptor.trajectory).

Each leg takes length / speed at constant speed with the nose along it, after a 1 s turn on the spot when the heading
changes. Positions are ENU metres, yaw is ENU radians. Simulator and autopilot independent.
"""

from __future__ import annotations

import math

TURN_S, MIN_LEG_S, TURN_MIN_RAD = 1.0, 0.5, 0.05


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_route(start, start_yaw: float, points, speed_mps: float) -> list[tuple]:
    """[(time, position, yaw)] from the hover at `start` through every point."""
    t, here, yaw = 0.0, tuple(start), start_yaw
    route = [(t, here, yaw)]
    for point in map(tuple, points):
        dx, dy = point[0] - here[0], point[1] - here[1]
        leg_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.1 else yaw      # a climb, or already there: keep it
        if abs(wrap(leg_yaw - yaw)) > TURN_MIN_RAD:
            t, yaw = t + TURN_S, leg_yaw
            route.append((t, here, yaw))
        t, here = t + max(MIN_LEG_S, math.dist(here, point) / speed_mps), point
        route.append((t, here, yaw))
    return route


def sample_route(route: list[tuple], t: float) -> tuple[list, list, float]:
    """(position, velocity, yaw) at time t; at rest on the last point once the route is over."""
    for (t0, p0, yaw0), (t1, p1, yaw1) in zip(route, route[1:]):
        if t < t1:
            f = max(0.0, (t - t0) / (t1 - t0))
            return ([a + f * (b - a) for a, b in zip(p0, p1)], [(b - a) / (t1 - t0) for a, b in zip(p0, p1)],
                    wrap(yaw0 + f * wrap(yaw1 - yaw0)))
    return list(route[-1][1]), [0.0, 0.0, 0.0], route[-1][2]


class Goals:
    """Counts the points reached, in order: each once the drone comes within the mission's reach radius."""

    def __init__(self, mission: dict):
        self.points, self.radius = mission["points_enu_m"], mission["reach_radius_m"]
        self.reached_at: list[float] = []

    def update(self, t: float, position) -> bool:
        """True once every point is reached."""
        n = len(self.reached_at)
        if n < len(self.points) and math.dist(position, self.points[n]) <= self.radius:
            self.reached_at.append(round(t, 1))
        return len(self.reached_at) == len(self.points)
