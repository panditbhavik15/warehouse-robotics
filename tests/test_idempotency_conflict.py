#!/usr/bin/env python3
"""Idempotency key reuse with a different request is a conflict (issue #39)."""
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

from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility.api import API_PREFIX, OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import (  # noqa: E402
    FleetCoordinator,
    IdempotencyConflict,
)
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


def req(**kw):
    base = dict(
        order_id="o1", idempotency_key="k1", task_type="move",
        required_capabilities=MOVE_CAPABILITIES, pickup_node="pick_1",
        dropoff_node="drop_1", require_verified=True, priority=0,
    )
    base.update(kw)
    return OrderRequest(**base)


class CoordinatorTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")
        self.c = FleetCoordinator(facility, build_fleet())

    def test_identical_replay_returns_the_same_order(self):
        first = self.c.submit(req(), 0.0)
        again = self.c.submit(req(order_id="generated-2"), 1.0)  # id differs: fine
        self.assertIs(first, again)
        self.assertEqual(len(self.c.orders), 1)

    def test_changed_payload_raises_and_creates_nothing(self):
        self.c.submit(req(), 0.0)
        for change in (
            dict(pickup_node="pick_2"),
            dict(dropoff_node="drop_2"),
            dict(priority=5),
            dict(task_type="other"),
            dict(require_verified=False),
            dict(required_capabilities=("navigation.autonomous",)),
        ):
            with self.subTest(change=change):
                with self.assertRaises(IdempotencyConflict) as ctx:
                    self.c.submit(req(**change), 1.0)
                self.assertIn(next(iter(change)), str(ctx.exception))
        self.assertEqual(len(self.c.orders), 1)
        self.assertEqual(self.c.orders[0].request.pickup_node, "pick_1")


class ApiTests(unittest.TestCase):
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

    def post(self, body, key):
        r = urllib.request.Request(
            self.base + "/orders", data=json.dumps(body).encode(), method="POST",
            headers={"Content-Type": "application/json", "Idempotency-Key": key},
        )
        try:
            with urllib.request.urlopen(r, timeout=10) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read())

    def body(self, **kw):
        b = {
            "task_type": "move", "pickup_node": "pick_1", "dropoff_node": "drop_1",
            "required_capabilities": list(MOVE_CAPABILITIES),
        }
        b.update(kw)
        return b

    def test_replay_is_200_and_changed_payload_is_409(self):
        status, first = self.post(self.body(), "key-1")
        self.assertEqual(status, 201)
        status, replay = self.post(self.body(), "key-1")
        self.assertEqual(status, 200)
        self.assertTrue(replay["idempotent_replay"])
        self.assertEqual(replay["order"]["order_id"], first["order"]["order_id"])
        status, conflict = self.post(self.body(pickup_node="pick_2"), "key-1")
        self.assertEqual(status, 409)
        self.assertEqual(conflict["error"]["code"], "IDEMPOTENCY_KEY_REUSED")
        status, listing = 200, json.loads(
            urllib.request.urlopen(self.base + "/orders", timeout=10).read()
        )
        self.assertEqual(listing["count"], 1)

    def test_replay_with_a_different_explicit_order_id_is_409(self):
        self.post(self.body(order_id="wms-1"), "key-2")
        status, payload = self.post(self.body(order_id="wms-2"), "key-2")
        self.assertEqual(status, 409)
        self.assertEqual(payload["error"]["code"], "IDEMPOTENCY_KEY_REUSED")
        status, _ = self.post(self.body(order_id="wms-1"), "key-2")
        self.assertEqual(status, 200)


if __name__ == "__main__":
    unittest.main()
