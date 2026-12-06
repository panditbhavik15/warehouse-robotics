#!/usr/bin/env python3
"""Progress, stall and occupancy checks for robots under a coordinator (ROS-free).

Reservations are event based: they are released when a robot reports reaching
a node, never on a timer. What the coordinator cannot see is a robot that
simply stops making progress, or one whose measured position disagrees with
its reservations. This module watches for both and only *reports*; it never
releases anything (a stalled robot keeps its corridor, issue #114/#112).

* :class:`StallDetector` - progress = the route index advanced; a robot with
  an active order or charge task and no progress for ``timeout`` seconds is
  reported once per stall, and held robots are re-reported periodically.
* :func:`nearest_node` / :func:`nearest_edge` / :func:`occupancy_violations`
  - map a measured pose onto the facility graph and flag a robot that sits on
  a node/lane reserved by *another* robot. The pose must be in the facility
  frame; callers with only odometry in another frame must not use these.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .coordinator import FleetCoordinator
from .facility_model import FacilityMap

STALLED = "STALLED"
HOLD_ESCALATION = "HOLD_ESCALATION"


@dataclass(frozen=True)
class MonitorEvent:
    kind: str
    robot_id: str
    detail: str


def _distance_to_segment(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.hypot(px - ax, py - ay)
    u = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + u * dx), py - (ay + u * dy))


def nearest_node(facility: FacilityMap, x: float, y: float, tolerance: float) -> str | None:
    best: tuple[float, str] | None = None
    for node in facility.nodes.values():
        d = math.hypot(x - node.pose.x, y - node.pose.y)
        if d <= tolerance and (best is None or d < best[0]):
            best = (d, node.id)
    return None if best is None else best[1]


def nearest_edge(facility: FacilityMap, x: float, y: float, tolerance: float) -> str | None:
    best: tuple[float, str] | None = None
    for edge in facility.edges.values():
        a, b = facility.nodes[edge.start_node].pose, facility.nodes[edge.end_node].pose
        d = _distance_to_segment(x, y, a.x, a.y, b.x, b.y)
        if d <= tolerance and (best is None or d < best[0]):
            best = (d, edge.id)
    return None if best is None else best[1]


def occupancy_violations(
    facility: FacilityMap,
    coordinator: FleetCoordinator,
    robot_id: str,
    x: float,
    y: float,
    tolerance: float = 0.6,
) -> list[MonitorEvent]:
    """Report when the robot's pose is on a node/lane reserved by another robot."""
    events: list[MonitorEvent] = []
    node = nearest_node(facility, x, y, tolerance)
    edge = nearest_edge(facility, x, y, tolerance)
    for kind, element, owners in (
        ("node", node, coordinator.node_owner),
        ("lane", edge, coordinator.edge_owner),
    ):
        owner = owners.get(element) if element is not None else None
        if owner is not None and owner != robot_id:
            events.append(
                MonitorEvent(
                    "OCCUPANCY_VIOLATION",
                    robot_id,
                    f"at {kind} {element!r} reserved by {owner!r}",
                )
            )
    return events


class StallDetector:
    def __init__(self, stall_timeout: float = 120.0, escalation_interval: float = 60.0) -> None:
        self.stall_timeout = stall_timeout
        self.escalation_interval = escalation_interval
        self._last_index: dict[str, tuple[str, int]] = {}
        self._progress_at: dict[str, float] = {}
        self._reported: set[str] = set()
        self._escalated_at: dict[str, float] = {}

    def check(self, coordinator: FleetCoordinator, now: float) -> list[MonitorEvent]:
        events: list[MonitorEvent] = []
        for robot_id in coordinator.robots:
            if robot_id in coordinator.holds:
                hold = coordinator.holds[robot_id]
                last = self._escalated_at.get(robot_id)
                if last is None or now - last >= self.escalation_interval:
                    self._escalated_at[robot_id] = now
                    events.append(
                        MonitorEvent(
                            HOLD_ESCALATION,
                            robot_id,
                            f"held {now - hold.since:.0f} s ({hold.reason}); "
                            f"corridor {', '.join(hold.node_ids)} stays reserved "
                            "until its position is confirmed",
                        )
                    )
                continue
            self._escalated_at.pop(robot_id, None)
            order = coordinator.active_order(robot_id)
            working = order is not None or robot_id in coordinator.charge_tasks
            if not working or robot_id not in coordinator.route_index:
                self._last_index.pop(robot_id, None)
                self._progress_at.pop(robot_id, None)
                self._reported.discard(robot_id)
                continue
            key = (order.order_id if order else "charge", coordinator.route_index[robot_id])
            if self._last_index.get(robot_id) != key:
                self._last_index[robot_id] = key
                self._progress_at[robot_id] = now
                self._reported.discard(robot_id)
                continue
            idle = now - self._progress_at.get(robot_id, now)
            if idle > self.stall_timeout and robot_id not in self._reported:
                self._reported.add(robot_id)
                events.append(
                    MonitorEvent(
                        STALLED,
                        robot_id,
                        f"no route progress for {idle:.0f} s (route index {key[1]}); "
                        "its reservations are NOT released",
                    )
                )
        return events
