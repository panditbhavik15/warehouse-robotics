#!/usr/bin/env python3
"""Reported battery drives charging over the live API (issue #42)."""
from __future__ import annotations

import json
import sys
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import build_fleet  # noqa: E402
from valtoryn_facility.api import API_PREFIX, OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


class CoordinatorBatteryTests(unittest.TestCase):
    def setUp(self):
        self.c = FleetCoordinator(load_facility(ROOT / "facilities" / "warehouse_ref.yaml"), build_fleet())

    def test_low_report_sends_an_idle_robot_to_charge(self):
        self.c.set_battery("amr_01", 0.2, 1.0)
        self.assertIn("amr_01", self.c.charge_tasks)
        self.assertFalse(self.c.robots["amr_01"].available)

    def test_healthy_report_does_nothing(self):
        self.c.set_battery("amr_01", 0.6, 1.0)
        self.assertNotIn("amr_01", self.c.charge_tasks)

    def test_docked_robot_returns_to_service_when_it_reports_charged(self):
        self.c.set_battery("amr_01", 0.2, 1.0)
        for node in self.c.routes["amr_01"][1:]:
            self.c.advance_to("amr_01", node, 2.0)
        self.assertTrue(self.c.charge_tasks["amr_01"].docked)
        self.c.set_battery("amr_01", 0.5, 3.0)
        self.assertIn("amr_01", self.c.charge_tasks)  # not yet resumed
        self.c.set_battery("amr_01", 0.85, 4.0)
        self.assertNotIn("amr_01", self.c.charge_tasks)
        self.assertTrue(self.c.robots["amr_01"].available)
        self.assertEqual(self.c.node_owner, {})

    def test_invalid_levels_are_rejected(self):
        for bad in (-0.1, 1.5, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.c.set_battery("amr_01", bad)
        with self.assertRaises(KeyError):
            self.c.set_battery("nope", 0.5)


class TelemetryApiTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility()
        self.coord = FleetCoordinator(facility, build_fleet())
        service = OrderService(facility, self.coord, clock=lambda: 0.0)
        self.server = make_server(service, host="127.0.0.1", port=0, log=None)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def post(self, path, body):
        raw = json.dumps(body).replace("0.1x", "NaN").encode()
        req = urllib.request.Request(self.base + path, data=raw, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read())

    def test_report_updates_robot_and_triggers_charging(self):
        status, robot = self.post("/robots/amr_01/telemetry", {"battery": 0.18})
        self.assertEqual(status, 200)
        self.assertAlmostEqual(robot["battery"], 0.18)
        self.assertTrue(robot["charging"])
        self.assertFalse(robot["available"])

    def test_bad_requests(self):
        self.assertEqual(self.post("/robots/amr_01/telemetry", {})[0], 400)
        self.assertEqual(self.post("/robots/amr_01/telemetry", {"battery": 7})[0], 400)
        self.assertEqual(self.post("/robots/amr_01/telemetry", {"battery": "full"})[0], 400)
        self.assertEqual(self.post("/robots/amr_01/telemetry", {"battery": True})[0], 400)
        self.assertEqual(self.post("/robots/nope/telemetry", {"battery": 0.5})[0], 404)


if __name__ == "__main__":
    unittest.main()
