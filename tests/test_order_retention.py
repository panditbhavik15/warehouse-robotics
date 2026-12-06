#!/usr/bin/env python3
"""Bounded event log, order retention and paging (issue #41)."""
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
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

F = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")


def finish_orders(c, n):
    for i in range(n):
        o = c.submit(OrderRequest(f"o{i}", f"k{i}", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), float(i))
        c.assign_pending(float(i))
        rid = o.robot_id
        for node in c.routes[rid][1:]:
            c.advance_to(rid, node, float(i))
        c.complete_route(rid, float(i))


class CoordinatorRetentionTests(unittest.TestCase):
    def test_event_log_is_a_bounded_ring(self):
        c = FleetCoordinator(F, build_fleet())
        c.MAX_EVENTS = 50
        for i in range(500):
            c._log(float(i), f"event {i}")
        self.assertEqual(len(c.events), 50)
        self.assertTrue(c.events[-1].endswith("event 499"))
        self.assertTrue(c.events[0].endswith("event 450"))

    def test_prune_keeps_newest_finished_and_all_unfinished(self):
        c = FleetCoordinator(F, build_fleet())
        finish_orders(c, 6)
        pending = c.submit(OrderRequest("p", "kp", "move", ("nothing.has.this",), "pick_1", "drop_1"), 9.0)
        self.assertEqual(c.prune_terminal(2), 4)
        ids = [o.order_id for o in c.orders]
        self.assertEqual(ids[:2], ["o4", "o5"])
        self.assertIn("p", ids)
        self.assertFalse(c.has_order("o0"))
        self.assertTrue(c.has_order("o5"))
        self.assertEqual(c.prune_terminal(2), 0)
        self.assertEqual(pending.state in (OrderState.PENDING, OrderState.REJECTED), True)

    def test_pruned_keys_are_forgotten_recent_ones_still_idempotent(self):
        c = FleetCoordinator(F, build_fleet())
        finish_orders(c, 4)
        c.prune_terminal(1)
        replay = c.submit(OrderRequest("x", "k3", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), 20.0)
        self.assertEqual(replay.order_id, "o3")  # kept: idempotent replay
        fresh = c.submit(OrderRequest("y", "k0", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), 21.0)
        self.assertEqual(fresh.order_id, "y")  # forgotten: new order

    def test_negative_keep_is_rejected(self):
        with self.assertRaises(ValueError):
            FleetCoordinator(F, build_fleet()).prune_terminal(-1)


class ApiPagingTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility()
        self.coord = FleetCoordinator(facility, build_fleet())
        self.service = OrderService(facility, self.coord, clock=lambda: 0.0, max_terminal_orders=3)
        self.server = make_server(self.service, host="127.0.0.1", port=0, log=None)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def get(self, path):
        try:
            with urllib.request.urlopen(self.base + path, timeout=10) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read())

    def test_paging_and_validation(self):
        for i in range(5):
            self.coord.submit(OrderRequest(f"q{i}", f"kq{i}", "move", ("nothing.has.this",), "pick_1", "drop_1"), 0.0)
        status, page = self.get("/orders?limit=2&offset=1")
        self.assertEqual((status, page["count"], page["total"], page["offset"]), (200, 2, 5, 1))
        self.assertEqual([o["order_id"] for o in page["orders"]], ["q1", "q2"])
        self.assertEqual(self.get("/orders")[1]["count"], 5)  # default: unchanged
        for bad in ("limit=0", "limit=1001", "limit=x", "offset=-1"):
            self.assertEqual(self.get("/orders?" + bad)[0], 400, bad)

    def test_service_prunes_on_persist(self):
        finish_orders(self.coord, 6)
        self.service._persist()
        self.assertEqual(len([o for o in self.coord.orders if o.state is OrderState.COMPLETED]), 3)


if __name__ == "__main__":
    unittest.main()
