#!/usr/bin/env python3
"""Acceptance scenario single_lane_stall (QA audit #111, scenario #116).

Scenario: one single-lane corridor. Robot A is stopped mid-corridor beyond its
expected leg time (the mocked Nav2 goal never resolves, so the fleet bridge's
goal lifecycle expires the leg, retries, then gives up and reports the outcome
as failed). Robot B is dispatched on schedule into the same corridor.

Pass criteria (from #116):

* **C1** B holds outside the corridor until A is observed clear (occupancy
  based, P15.1).
* **C2** occupancy and reservation-release events are logged with timestamps.
* **C3** B resumes without manual intervention once A clears.
* **C4** if A never clears, the system escalates within a bounded time instead
  of releasing the lane.

Levels and honesty boundary
---------------------------
This runs at the **unit level with mocked Nav2 goal futures**: no rclpy, no
Gazebo, no ROS 2. The mocked action server accepts a goal and never produces a
result, which is exactly the "cancel goal / zero velocity beyond its expected
leg time" condition; `GoalTracker` then expires, retries and gives up, and the
coordinator holds A and keeps the corridor reserved. Results are labelled
``evidence: simulated`` and are never physical validation.

The same scenario has **not** been run in Gazebo. That run needs the Linux
ROS 2 Jazzy + Gazebo Harmonic host and a two-robot launch that stops one robot
mid-corridor; see docs/engineering/ACCEPTANCE_SCENARIOS.md.

Usage::

    python tools/single_lane_stall.py
    python tools/single_lane_stall.py --out generated/single_lane_stall_report.json
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import Capability, OrderRequest, RobotState  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.goal_tracker import GIVE_UP, GoalTracker  # noqa: E402
from valtoryn_facility.occupancy import (  # noqa: E402
    HOLD_ESCALATION,
    StallDetector,
    occupancy_violations,
)

FACILITY_PATH = ROOT / "facilities" / "single_lane_corridor.yaml"
CORRIDOR_NODES = ("lane_w", "lane_mid", "lane_e")
MOVE_CAPABILITIES = ("navigation.autonomous", "traffic.route_following")

# Mocked Nav2 goal lifecycle: a leg that produces no result within the timeout
# is expired, retried, and after this many failures the bridge gives up.
GOAL_TIMEOUT_S = 30.0
MAX_FAILURES = 3


class MockFuture:
    """A goal/result future that never resolves (the robot is not moving)."""

    def __init__(self, target: str) -> None:
        self.target = target
        self.resolved = False
        self.result = None

    def done(self) -> bool:
        return self.resolved


class MockNav2:
    """Stand-in for a Nav2 ``navigate_to_pose`` action server."""

    def __init__(self) -> None:
        self.goals: list[dict] = []
        self.futures: list[MockFuture] = []

    def send_goal(self, target: str, now: float) -> MockFuture:
        future = MockFuture(target)
        self.goals.append(
            {"target": target, "sent_at": round(now, 3), "result": "never_arrives"}
        )
        self.futures.append(future)
        return future


def _fleet() -> dict[str, RobotState]:
    navigation = Capability(
        "navigation.autonomous",
        "navigation",
        verified=True,
        verification_ref="sim:scenario single_lane_stall (unit level)",
    )
    traffic = Capability(
        "traffic.route_following",
        "traffic",
        verified=True,
        verification_ref="sim:scenario single_lane_stall (unit level)",
    )
    caps = {"navigation.autonomous": navigation, "traffic.route_following": traffic}
    return {
        "amr_a": RobotState(robot_id="amr_a", capabilities=dict(caps), at_node="bay_west"),
        "amr_b": RobotState(robot_id="amr_b", capabilities=dict(caps), at_node="bay_east"),
    }


class Scenario:
    """One run of single_lane_stall on the single-lane facility."""

    def __init__(self, escalation_interval: float = 60.0) -> None:
        self.facility = load_facility(FACILITY_PATH)
        self.coordinator = FleetCoordinator(self.facility, _fleet())
        self.nav = MockNav2()
        self.escalation_interval = escalation_interval
        self.events: list[dict] = []
        self._now = 0.0

    # ---- trace ---------------------------------------------------------
    def log(self, t: float, kind: str, detail: str) -> None:
        self.events.append({"t": round(t, 3), "kind": kind, "detail": detail})
        self._now = max(self._now, t)

    def _owners(self) -> tuple[set[str], set[str]]:
        return set(self.coordinator.node_owner), set(self.coordinator.edge_owner)

    # ---- phases --------------------------------------------------------
    def start_a(self) -> tuple[str, tuple[str, ...]]:
        order = self.coordinator.submit(
            OrderRequest("sls-a", "sls-a-1", "move", MOVE_CAPABILITIES, "bay_west", "bay_east"), 0.0
        )
        started = self.coordinator.assign_pending(1.0)
        if not started or order.state is not OrderState.IN_PROGRESS:
            raise RuntimeError(f"A did not start: {order.state.value} {order.queue_detail}")
        rid = order.robot_id or ""
        route = self.coordinator.routes[rid]
        if "lane_mid" not in route:
            raise RuntimeError(f"A's route does not cross the corridor: {route}")
        self.log(1.0, "A_DISPATCHED", f"{rid} reserved {len(self.coordinator.node_owner)} nodes")
        self.coordinator.advance_to(rid, "lane_mid", 8.0)
        self.log(8.0, "A_ENTERED_CORRIDOR", f"{rid} at lane_mid (entry lane_w, exit lane_e)")
        owners = self._owners()
        self.log(8.0, "RESERVATION_HELD", f"A owns {len(owners[0])} nodes / {len(owners[1])} lanes")
        return rid, route

    def stall_a(self, rid: str, route: tuple[str, ...]) -> float:
        """Run the mocked goal lifecycle until the bridge gives up on A."""
        next_node = route[route.index("lane_mid") + 1]
        tracker = GoalTracker(timeout=GOAL_TIMEOUT_S, max_failures=MAX_FAILURES)
        t = 8.0
        give_up_at: float | None = None
        for _ in range(MAX_FAILURES + 1):
            t = max(t, tracker.retry_after)
            tracker.begin(next_node, "sls-a", t)
            future = self.nav.send_goal(next_node, t)
            self.log(t, "GOAL_SENT", f"goal -> {next_node}; mocked future unresolved")
            t = round(t + GOAL_TIMEOUT_S + 1.0, 3)
            resolution = tracker.expire(t)
            if resolution is None:
                raise RuntimeError("goal did not expire: mocked future must stay unresolved")
            if resolution.kind == GIVE_UP:
                give_up_at = t
                break
            self.log(t, "GOAL_EXPIRED", f"leg {next_node} expired; retry after backoff")
        if give_up_at is None or future.done():
            raise RuntimeError("the mocked goal resolved; A would not be stalled")
        self.log(give_up_at, "A_STALLED", f"{len(self.nav.goals)} legs expired, bridge gives up")
        self.coordinator.report_outcome("sls-a", False, give_up_at)
        hold = self.coordinator.holds.get(rid)
        if hold is None:
            raise RuntimeError("A's failed outcome did not hold it")
        self.log(
            give_up_at,
            "A_HELD",
            f"{rid} held at {hold.node_ids[0]}; lane {', '.join(hold.edge_ids) or '-'} stays reserved",
        )
        return give_up_at

    def dispatch_b(self, t: float):
        order = self.coordinator.submit(
            OrderRequest("sls-b", "sls-b-1", "move", MOVE_CAPABILITIES, "bay_east", "bay_west"), t
        )
        self.coordinator.assign_pending(t + 1.0)
        self.log(t + 1.0, "B_DISPATCHED", "B submits the same corridor on schedule")
        return order

    def observe_b_waiting(self, order, t: float) -> list[dict]:
        samples = []
        for tick in (t, t + 60.0, t + 300.0):
            self.coordinator.assign_pending(tick)
            b = self.coordinator.robots["amr_b"]
            blocked = order.state is OrderState.PENDING and order.robot_id is None
            pose = self.facility.nodes[b.at_node].pose
            violations = occupancy_violations(self.facility, self.coordinator, "amr_b", pose.x, pose.y)
            outside = b.at_node not in CORRIDOR_NODES
            samples.append(
                {
                    "t": round(tick, 3),
                    "b_state": order.state.value,
                    "b_at_node": b.at_node,
                    "inside_corridor": not outside,
                    "held_outside": blocked and outside,
                    "occupancy_violations": len(violations),
                }
            )
            if blocked:
                self.log(
                    tick,
                    "B_QUEUED",
                    f"B at {b.at_node} (outside corridor), order PENDING: {order.queue_detail}",
                )
        return samples

    def clear_a(self, rid: str, t: float) -> dict:
        nodes_before, edges_before = self._owners()
        hold = self.coordinator.holds.get(rid)
        if hold is None:
            raise RuntimeError("A is not held; nothing to clear")
        node = hold.node_ids[0]
        owner = self.coordinator.node_owner.get(node)
        self.log(
            t,
            "A_OBSERVED_CLEAR",
            f"occupancy probe: {node} is still recorded as {owner}; clearance comes from a "
            "positive position report, never from a timeout",
        )
        self.coordinator.clear_hold(rid, node, t)
        nodes_after, edges_after = self._owners()
        released_nodes = sorted(nodes_before - nodes_after)
        released_edges = sorted(edges_before - edges_after)
        self.log(
            t,
            "RESERVATION_RELEASED",
            f"released after confirmation: nodes {released_nodes or '-'}, lanes {released_edges or '-'}",
        )
        return {
            "released_nodes": released_nodes,
            "released_edges": released_edges,
            "floor_lane_still_reserved": any(e in edges_after for e in hold.edge_ids),
        }

    # ---- criteria ------------------------------------------------------
    def criterion(self, cid: str, ok: bool, detail: str, **evidence) -> dict:
        return {"id": cid, "pass": bool(ok), "detail": detail, "evidence": evidence}

    def run(self) -> dict:
        rid_a, route = self.start_a()
        give_up_at = self.stall_a(rid_a, route)

        order_b = self.dispatch_b(give_up_at + 1.0)
        waiting = self.observe_b_waiting(order_b, give_up_at + 2.0)
        clear_at = give_up_at + 320.0
        clear = self.clear_a(rid_a, clear_at)

        self.coordinator.assign_pending(clear_at + 1.0)
        resumed_at = clear_at + 1.0
        b_started = order_b.state is OrderState.IN_PROGRESS and order_b.robot_id == "amr_b"
        if b_started:
            self.log(resumed_at, "B_RESUMED", f"B started on {order_b.robot_id} without operator input")

        # ---- the same run continued as "A never clears" (separate copy) ----
        never = self._never_clears()
        first_escalation = never["first_escalation_at"]
        bound = give_up_at + self.escalation_interval + 1.0

        c1 = self.criterion(
            "C1",
            all(s["held_outside"] for s in waiting) and all(s["occupancy_violations"] == 0 for s in waiting),
            "B stays PENDING outside the corridor at every tick while A is held",
            samples=waiting,
        )
        c2 = self.criterion(
            "C2",
            len(self.events) == len({(e["t"], e["kind"]) for e in self.events})
            and any(e["kind"] == "RESERVATION_RELEASED" for e in self.events)
            and any(e["kind"] == "A_HELD" for e in self.events)
            and all("t" in e for e in self.events),
            "every occupancy/hold/release event carries a simulation timestamp",
            events=self.events,
        )
        c3 = self.criterion(
            "C3",
            b_started and not clear["floor_lane_still_reserved"],
            "B is IN_PROGRESS on the first dispatch tick after A is confirmed clear",
            resumed_at=resumed_at,
            b_state=order_b.state.value,
        )
        c4 = self.criterion(
            "C4",
            never["escalated"]
            and first_escalation is not None
            and first_escalation <= bound
            and never["lane_reserved_at_horizon"]
            and never["b_state"] == OrderState.PENDING.value,
            "A's hold is escalated inside the bound and the lane is never released",
            first_escalation_at=first_escalation,
            bound_s=bound - give_up_at,
            horizon_s=never["horizon"],
            lane_reserved_at_horizon=never["lane_reserved_at_horizon"],
            b_state_at_horizon=never["b_state"],
            escalations=never["escalations"],
        )

        criteria = [c1, c2, c3, c4]
        return {
            "case": "a_stalls_then_clears",
            "criteria": criteria,
            "passed": all(c["pass"] for c in criteria),
            "gave_up_at": give_up_at,
        }

    def _never_clears(self) -> dict:
        """Second branch: A never clears; B must stay queued and the lane reserved."""
        scenario = Scenario(escalation_interval=self.escalation_interval)
        rid_a, route = scenario.start_a()
        give_up_at = scenario.stall_a(rid_a, route)
        order_b = scenario.dispatch_b(give_up_at + 1.0)
        detector = StallDetector(
            stall_timeout=120.0, escalation_interval=scenario.escalation_interval
        )
        horizon = give_up_at + 4.0 * scenario.escalation_interval
        first: float | None = None
        escalations: list[dict] = []
        t = give_up_at + 1.0
        while t <= horizon:
            scenario.coordinator.assign_pending(t)
            for event in detector.check(scenario.coordinator, t):
                if event.kind == HOLD_ESCALATION and event.robot_id == rid_a:
                    if first is None:
                        first = t
                    escalations.append(
                        {"t": round(t, 3), "kind": event.kind, "detail": event.detail}
                    )
                    scenario.log(t, event.kind, event.detail)
            t += 1.0
        hold = scenario.coordinator.holds.get(rid_a)
        lanes_reserved = bool(hold) and all(
            scenario.coordinator.edge_owner.get(e) == rid_a for e in hold.edge_ids
        )
        return {
            "escalated": first is not None,
            "first_escalation_at": first,
            "horizon": horizon,
            "lane_reserved_at_horizon": lanes_reserved,
            "b_state": order_b.state.value,
            "escalations": escalations,
        }


def build_report(escalation_interval: float = 60.0) -> dict:
    scenario = Scenario(escalation_interval=escalation_interval)
    result = scenario.run()
    return {
        "tool": "single_lane_stall",
        "scenario": "single_lane_stall",
        "parent": "#111",
        "issue": "#116",
        "evidence": "simulated",
        "level": "unit (mocked Nav2 goal futures; no ROS, no Gazebo)",
        "clock": "simulated seconds from scenario start",
        "facility": "facilities/single_lane_corridor.yaml (single lane, no detour)",
        "mocked_nav2": {
            "goal_timeout_s": GOAL_TIMEOUT_S,
            "max_failures": MAX_FAILURES,
            "goals_sent": len(scenario.nav.goals),
            "resolved": sum(1 for f in scenario.nav.futures if f.done()),
            "behaviour": "goal futures never resolve: legs expire, retry, then the bridge gives up",
        },
        "escalation_interval_s": escalation_interval,
        **result,
        "note": (
            "Simulated unit-level evidence only. Not a Gazebo run and not physical "
            "validation; the lane is held by software reservations, not by a safety "
            "function."
        ),
    }


def _print_summary(report: dict) -> None:
    print(f"scenario {report['scenario']} ({report['level']})")
    for criterion in report["criteria"]:
        print(f"  [{'PASS' if criterion['pass'] else 'FAIL'}] {criterion['id']}: {criterion['detail']}")
    print(f"evidence: {report['evidence']} - {report['note']}")
    print(f"passed: {report['passed']}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="write the scenario report JSON here")
    parser.add_argument("--escalation-interval", type=float, default=60.0)
    args = parser.parse_args(argv)

    report = build_report(args.escalation_interval)
    _print_summary(report)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
