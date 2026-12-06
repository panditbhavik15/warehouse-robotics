#!/usr/bin/env python3
"""Order-id validation and percent-decoding of path ids (issue #50)."""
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


class IdTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility()
        service = OrderService(
            facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
        )
        self.server = make_server(service, host="127.0.0.1", port=0, log=None)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def call(self, method, path, body=None, key=None):
        headers = {"Content-Type": "application/json"}
        if key:
            headers["Idempotency-Key"] = key
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(
            self.base + path, data=data, method=method, headers=headers
        )
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read() or b"{}")
        except urllib.error.HTTPError as exc:
            raw = exc.read()
            return exc.code, json.loads(raw) if raw.strip() else {}

    def order(self, order_id):
        return {
            "order_id": order_id,
            "task_type": "move",
            "pickup_node": "pick_1",
            "dropoff_node": "drop_1",
            "required_capabilities": ["navigation.autonomous"],
        }

    def test_valid_custom_ids_are_created_and_fetchable(self):
        for i, oid in enumerate(["wms-123", "A.b_c:d-9", "9lives"]):
            with self.subTest(order_id=oid):
                status, _ = self.call("POST", "/orders", self.order(oid), key=f"k{i}")
                self.assertEqual(status, 201)
                status, got = self.call("GET", f"/orders/{oid}")
                self.assertEqual(status, 200)
                self.assertEqual(got["order_id"], oid)

    def test_invalid_custom_ids_are_rejected_and_create_nothing(self):
        bad = ["a b", "a/b", "-lead", "x" * 65, "q?x", "a%20b", "ü"]
        for i, oid in enumerate(bad):
            with self.subTest(order_id=oid):
                status, payload = self.call(
                    "POST", "/orders", self.order(oid), key=f"bad{i}"
                )
                self.assertEqual(status, 400)
                self.assertEqual(payload["error"]["code"], "INVALID_REQUEST")
        _, listing = self.call("GET", "/orders")
        self.assertEqual(listing["count"], 0)

    def test_percent_encoded_path_ids_are_decoded(self):
        self.call("POST", "/orders", self.order("ord:7"), key="p1")
        status, got = self.call("GET", "/orders/ord%3A7")
        self.assertEqual(status, 200)
        self.assertEqual(got["order_id"], "ord:7")


if __name__ == "__main__":
    unittest.main()
