#!/usr/bin/env python3
"""Tests for the robot progress/ETA report (ADR-015, issue #115).

Covers the coordinator report, the derived queue wait bound, and the order and
robot API fields. The report adds no time window to a reservation, does not
reorder the queue and does not cancel work; the tests check that those
properties stay true.

Run: python -m unittest tests.test_robot_progress -v
"""
from __future__ import annotations

import json
import math
import sys
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests"))

from valtoryn_facility.api import API_PREFIX, OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.state_io import (  # noqa: E402
    coordinator_from_dict,
    coordinator_to_dict,
)

from run_fleet_sim import build_fleet  # noqa: E402
from test_facility import move_order, robot  # noqa: E402

MOVE_CAPS = ["navigation.autonomous", "traffic.route_following"]


class ProgressCoordinatorTests(unittest.TestCase):
    def setUp(self) -> None:
        self.facility = load_facility()
        self.coordinator = FleetCoordinator(
            self.facility, {"amr_01": robot("amr_01", "pick_1")}
        )
        self.order = self.coordinator.submit(
            move_order("move-1", "pick_1", "drop_1"), t=1.0
        )
        started = self.coordinator.assign_pending(t=1.5)
        self.assertEqual([o.order_id for o in started], ["move-1"])

    def report(self, **kwargs):
        return self.coordinator.report_progress("amr_01", **kwargs)

    # ---- the report itself --------------------------------------------
    def test_report_records_route_position_and_eta(self) -> None:
        report = self.report(eta_seconds=42.5, delay_reason=" blocked aisle ", t=2.0)
        route = self.coordinator.routes["amr_01"]
        self.assertEqual(report.robot_id, "amr_01")
        self.assertEqual(report.order_id, "move-1")
        self.assertEqual(report.node_id, route[0])
        self.assertEqual(report.route_index, 0)
        self.assertEqual(report.route_length, len(route))
        self.assertEqual(report.eta_seconds, 42.5)
        self.assertEqual(report.delay_reason, "blocked aisle")
        self.assertEqual(report.reported_at, 2.0)
        self.assertEqual(report.fraction, 0.0)
        view = self.coordinator.progress_view("amr_01", now=2.0)
        assert view is not None
        self.assertEqual(view["eta_seconds"], 42.5)
        self.assertEqual(view["age_seconds"], 0.0)
        self.assertFalse(view["stale"])

    def test_report_without_eta_and_without_reason_is_allowed(self) -> None:
        report = self.report(t=2.0)
        self.assertIsNone(report.eta_seconds)
        self.assertEqual(report.delay_reason, "")
        view = self.coordinator.progress_view("amr_01", now=2.0)
        assert view is not None
        self.assertIsNone(view["eta_seconds"])

    def test_report_requires_a_reserved_route(self) -> None:
        other = FleetCoordinator(self.facility, {"amr_01": robot("amr_01", "pick_1")})
        with self.assertRaises(KeyError):
            other.report_progress("amr_01", eta_seconds=5.0)

    def test_invalid_eta_is_rejected(self) -> None:
        for value in (-1.0, math.nan, math.inf, True, "5", [1]):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    self.report(eta_seconds=value, t=2.0)

    def test_delay_reason_is_bounded_and_must_be_text(self) -> None:
        with self.assertRaises(ValueError):
            self.report(delay_reason="x" * 201, t=2.0)
        with self.assertRaises(ValueError):
            self.report(delay_reason=17, t=2.0)

    # ---- properties the report must not change ------------------------
    def test_report_does_not_change_reservations_or_order_state(self) -> None:
        before_nodes = dict(self.coordinator.node_owner)
        before_edges = dict(self.coordinator.edge_owner)
        self.report(eta_seconds=90.0, delay_reason="waiting for a person", t=2.0)
        self.assertEqual(self.coordinator.node_owner, before_nodes)
        self.assertEqual(self.coordinator.edge_owner, before_edges)
        self.assertIs(self.coordinator.order("move-1").state, OrderState.IN_PROGRESS)
        self.assertEqual(self.coordinator.pending_orders(), [])

    def test_queue_estimate_uses_fresh_reports_only(self) -> None:
        empty = self.coordinator.queue_wait_estimate(now=2.0)
        self.assertIsNone(empty["estimate_seconds"])
        self.assertEqual(empty["unreported_robots"], ["amr_01"])
        self.assertEqual(empty["kind"], "lower_bound")

        self.report(eta_seconds=30.0, t=2.0)
        fresh = self.coordinator.queue_wait_estimate(now=2.0)
        self.assertEqual(fresh["estimate_seconds"], 30.0)
        self.assertEqual(fresh["reporting_robots"], ["amr_01"])
        self.assertEqual(fresh["stale_robots"], [])

        stale = self.coordinator.queue_wait_estimate(now=90.0)
        self.assertIsNone(stale["estimate_seconds"])
        self.assertEqual(stale["stale_robots"], ["amr_01"])
        self.assertEqual(stale["reporting_robots"], [])

    def test_queue_estimate_uses_the_longest_reported_time(self) -> None:
        self.coordinator.robots["amr_01"] = robot("amr_01", "pick_1")
        self.report(eta_seconds=12.0, t=2.0)
        self.assertEqual(
            self.coordinator.queue_wait_estimate(now=2.0)["estimate_seconds"], 12.0
        )
        self.report(eta_seconds=44.0, t=3.0)
        self.assertEqual(
            self.coordinator.queue_wait_estimate(now=3.0)["estimate_seconds"], 44.0
        )

    # ---- lifetime -----------------------------------------------------
    def test_report_is_dropped_when_the_route_ends(self) -> None:
        route = self.coordinator.routes["amr_01"]
        self.report(eta_seconds=3.0, delay_reason="slow", t=2.0)
        for node_id in route[1:]:
            self.coordinator.advance_to("amr_01", node_id, t=3.0)
        completed = self.coordinator.complete_route("amr_01", t=4.0)
        assert completed is not None
        self.assertIsNone(self.coordinator.robot_progress("amr_01"))
        self.assertIsNone(self.coordinator.order_snapshot(completed)["progress"])

    def test_progress_is_runtime_only_and_not_persisted(self) -> None:
        self.report(eta_seconds=8.0, delay_reason="slow", t=2.0)
        document = coordinator_to_dict(self.coordinator)
        self.assertNotIn("progress", document)
        self.assertNotIn("progress", document["robots"]["amr_01"])
        restored = coordinator_from_dict(self.facility, document)
        self.assertIsNone(restored.robot_progress("amr_01"))

    # ---- order and robot views ---------------------------------------
    def test_order_snapshot_of_an_in_progress_order_shows_progress(self) -> None:
        self.report(eta_seconds=21.0, delay_reason="aisle blocked", t=2.0)
        view = self.coordinator.order_snapshot(self.coordinator.order("move-1"), now=2.0)
        assert view["progress"] is not None
        self.assertEqual(view["progress"]["eta_seconds"], 21.0)
        self.assertEqual(view["progress"]["delay_reason"], "aisle blocked")
        self.assertEqual(view["progress"]["order_id"], "move-1")
        self.assertIsNone(view["wait_estimate"])
        # The stored order document is unchanged: live fields are not saved.
        self.assertNotIn("progress", self.coordinator.order("move-1").snapshot())

    def test_order_snapshot_of_a_pending_order_shows_a_wait_bound(self) -> None:
        second = self.coordinator.submit(move_order("move-2", "pick_1", "drop_1"), t=2.0)
        self.assertIs(second.state, OrderState.PENDING)
        self.report(eta_seconds=15.0, t=2.0)
        view = self.coordinator.order_snapshot(second, now=2.0)
        self.assertIsNone(view["progress"])
        assert view["wait_estimate"] is not None
        self.assertEqual(view["wait_estimate"]["estimate_seconds"], 15.0)

    def test_snapshot_exposes_progress_per_robot(self) -> None:
        self.report(eta_seconds=6.0, t=2.0)
        snapshot = self.coordinator.snapshot()
        progress = snapshot["robots"]["amr_01"]["progress"]
        assert progress is not None
        self.assertEqual(progress["eta_seconds"], 6.0)
        self.assertEqual(progress["route_length"], len(self.coordinator.routes["amr_01"]))


class ProgressApiTests(unittest.TestCase):
    """HTTP tests against a real loopback server, like ``test_fleet_api``."""

    def setUp(self) -> None:
        self.facility = load_facility()
        self.coordinator = FleetCoordinator(self.facility, build_fleet())
        self.service = OrderService(
            self.facility, self.coordinator, clock=lambda: 0.0
        )
        self.server = make_server(self.service, host="127.0.0.1", port=0, log=None)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def request(
        self, method: str, path: str, body: dict | None = None, headers: dict | None = None
    ) -> tuple[int, dict]:
        data = None if body is None else json.dumps(body).encode("utf-8")
        request = urllib.request.Request(
            self.base + path,
            data=data,
            method=method,
            headers={"Content-Type": "application/json", **(headers or {})},
        )
        try:
            with urllib.request.urlopen(request, timeout=15) as response:
                return response.status, json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as exc:
            payload = exc.read()
            return exc.code, json.loads(payload) if payload.strip() else {}

    def start_order(self) -> None:
        status, _ = self.request(
            "POST",
            "/orders",
            {
                "order_id": "move-4001",
                "task_type": "move_pallet",
                "required_capabilities": MOVE_CAPS,
                "pickup_node": "pick_1",
                "dropoff_node": "drop_1",
            },
            {"Idempotency-Key": "wms:4001:v1"},
        )
        self.assertEqual(status, 201)
        status, payload = self.request("POST", "/dispatch", {})
        self.assertEqual(status, 200)
        self.assertEqual([o["order_id"] for o in payload["started"]], ["move-4001"])

    def test_progress_endpoint_returns_the_report(self) -> None:
        self.start_order()
        status, payload = self.request(
            "POST",
            "/robots/amr_01/progress",
            {"eta_seconds": 30.0, "delay_reason": "blocked aisle"},
        )
        self.assertEqual(status, 200)
        progress = payload["progress"]
        assert progress is not None
        self.assertEqual(progress["eta_seconds"], 30.0)
        self.assertEqual(progress["delay_reason"], "blocked aisle")
        self.assertEqual(progress["order_id"], "move-4001")
        self.assertFalse(progress["stale"])

    def test_progress_without_a_route_is_a_conflict(self) -> None:
        status, payload = self.request(
            "POST", "/robots/amr_01/progress", {"eta_seconds": 5.0}
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["error"]["code"], "NO_ACTIVE_ROUTE")

    def test_progress_for_an_unknown_robot_is_404(self) -> None:
        status, payload = self.request(
            "POST", "/robots/amr_99/progress", {"eta_seconds": 5.0}
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["error"]["code"], "ROBOT_NOT_FOUND")

    def test_progress_rejects_a_bad_eta(self) -> None:
        self.start_order()
        for value in (-1.0, "soon", True):
            with self.subTest(value=value):
                status, payload = self.request(
                    "POST", "/robots/amr_01/progress", {"eta_seconds": value}
                )
                self.assertEqual(status, 400)

    def test_order_endpoint_shows_progress_and_wait_bound(self) -> None:
        self.start_order()
        self.request("POST", "/robots/amr_01/progress", {"eta_seconds": 18.0})
        status, payload = self.request("GET", "/orders/move-4001")
        self.assertEqual(status, 200)
        assert payload["progress"] is not None
        self.assertEqual(payload["progress"]["eta_seconds"], 18.0)
        self.assertIsNone(payload["wait_estimate"])

        status, _ = self.request(
            "POST",
            "/orders",
            {
                "order_id": "move-4002",
                "task_type": "move_pallet",
                "required_capabilities": MOVE_CAPS,
                "pickup_node": "pick_1",
                "dropoff_node": "drop_1",
            },
            {"Idempotency-Key": "wms:4002:v1"},
        )
        self.assertEqual(status, 201)
        status, payload = self.request("GET", "/orders/move-4002")
        self.assertEqual(status, 200)
        self.assertIsNone(payload["progress"])
        assert payload["wait_estimate"] is not None
        self.assertEqual(payload["wait_estimate"]["kind"], "lower_bound")

    def test_progress_appears_in_the_robot_roster_and_snapshot(self) -> None:
        self.start_order()
        self.request("POST", "/robots/amr_01/progress", {"eta_seconds": 7.0})
        status, payload = self.request("GET", "/robots/amr_01")
        self.assertEqual(status, 200)
        self.assertEqual(payload["progress"]["eta_seconds"], 7.0)
        status, payload = self.request("GET", "/snapshot")
        self.assertEqual(status, 200)
        self.assertEqual(
            payload["robots"]["amr_01"]["progress"]["eta_seconds"], 7.0
        )


if __name__ == "__main__":
    unittest.main()
