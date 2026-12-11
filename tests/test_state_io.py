#!/usr/bin/env python3
"""Tests for coordinator state persistence (state_io) and its API wiring.

Covers the restart-safety contract: orders (including in-flight routes and
reservations), idempotency keys, charge tasks, robot state and coordinator
tuning survive a save/load round-trip, and a corrupted or foreign document
is rejected rather than silently loaded.

Run: python -m unittest tests.test_state_io -v
"""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests"))

from valtoryn_facility.api import OrderService  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.state_io import (  # noqa: E402
    StateFormatError,
    coordinator_from_dict,
    coordinator_to_dict,
    load_state,
    save_state,
)

from test_facility import move_order, robot  # noqa: E402


class StateIoTests(unittest.TestCase):
    def setUp(self):
        self.facility = load_facility()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.state_path = Path(self.tmp.name) / "state.json"

    def _coordinator(self, battery: float = 1.0):
        return FleetCoordinator(
            self.facility,
            {"amr_01": robot("amr_01", "pick_1", battery=battery)},
        )

    def test_round_trip_preserves_snapshot(self):
        coordinator = self._coordinator()
        coordinator.submit(move_order("o1", "pick_1", "drop_1"), t=1.0)
        coordinator.assign_pending(t=2.0)
        coordinator.advance_to("amr_01", coordinator.routes["amr_01"][1], t=3.0)

        restored = coordinator_from_dict(
            self.facility, coordinator_to_dict(coordinator)
        )

        self.assertEqual(
            restored.snapshot()["orders"], coordinator.snapshot()["orders"]
        )
        self.assertEqual(
            restored.snapshot()["robots"], coordinator.snapshot()["robots"]
        )
        self.assertEqual(restored.node_owner, coordinator.node_owner)
        self.assertEqual(restored.edge_owner, coordinator.edge_owner)
        self.assertEqual(restored.routes, coordinator.routes)
        self.assertEqual(restored.route_index, coordinator.route_index)

    def test_in_flight_order_resumes_after_restore(self):
        coordinator = self._coordinator()
        coordinator.submit(move_order("o1", "pick_1", "drop_1"), t=1.0)
        coordinator.assign_pending(t=2.0)
        save_state(coordinator, self.state_path)

        restored = load_state(self.facility, self.state_path)
        order = restored.order("o1")
        self.assertEqual(order.state, OrderState.IN_PROGRESS)
        self.assertEqual(order.robot_id, "amr_01")

        # The restored route still advances and completes normally.
        route = restored.routes["amr_01"]
        for node_id in route[1:]:
            restored.advance_to("amr_01", node_id, t=10.0)
        completed = restored.complete_route("amr_01", t=11.0)
        self.assertIsNotNone(completed)
        self.assertEqual(completed.state, OrderState.COMPLETED)
        self.assertEqual(restored.node_owner, {})

    def test_idempotent_replay_survives_restart(self):
        coordinator = self._coordinator()
        request = move_order("o1", "pick_1", "drop_1")
        coordinator.submit(request, t=1.0)
        save_state(coordinator, self.state_path)

        restored = load_state(self.facility, self.state_path)
        replayed = restored.submit(request, t=2.0)
        self.assertIs(replayed, restored.order("o1"))
        self.assertEqual(len(restored.orders), 1)

    def test_charge_task_survives_restore(self):
        coordinator = self._coordinator(battery=0.20)
        self.assertTrue(coordinator.maybe_send_to_charge("amr_01", t=1.0))
        save_state(coordinator, self.state_path)

        restored = load_state(self.facility, self.state_path)
        self.assertIn("amr_01", restored.charge_tasks)
        self.assertFalse(restored.robots["amr_01"].available)
        # Charging still progresses on the restored coordinator.
        restored.advance_to(
            "amr_01", restored.charge_tasks["amr_01"].charge_node, t=5.0
        )
        self.assertTrue(restored.charge_tasks["amr_01"].docked)
        for _ in range(200):
            restored.tick(0.5, t=5.0)
        self.assertNotIn("amr_01", restored.charge_tasks)
        self.assertTrue(restored.robots["amr_01"].available)

    def test_tuning_is_preserved(self):
        coordinator = FleetCoordinator(
            self.facility,
            {"amr_01": robot("amr_01", "pick_1")},
            charge_rate=0.05,
        )
        restored = coordinator_from_dict(
            self.facility, coordinator_to_dict(coordinator)
        )
        self.assertEqual(restored.charge_rate, 0.05)

    def test_foreign_document_rejected(self):
        bad = Path(self.tmp.name) / "bad.json"
        bad.write_text(json.dumps({"format": "other", "version": 1}), "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(self.facility, bad)

    def test_checksum_mismatch_rejected(self):
        coordinator = self._coordinator()
        save_state(coordinator, self.state_path)
        data = json.loads(self.state_path.read_text("utf-8"))
        data["tuning"]["min_battery"] = 0.99  # tamper, keep stale checksum
        self.state_path.write_text(json.dumps(data), "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(self.facility, self.state_path)

    def test_missing_checksum_is_refused_by_default(self):
        coordinator = self._coordinator()
        save_state(coordinator, self.state_path)
        data = json.loads(self.state_path.read_text("utf-8"))
        data.pop("checksum", None)  # deleting the field must not defeat the check
        self.state_path.write_text(json.dumps(data), "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(self.facility, self.state_path)

    def test_legacy_file_without_checksum_loads_only_with_explicit_migration(self):
        coordinator = self._coordinator()
        save_state(coordinator, self.state_path)
        data = json.loads(self.state_path.read_text("utf-8"))
        data.pop("checksum", None)
        data.pop("checksum_alg", None)
        self.state_path.write_text(json.dumps(data), "utf-8")
        restored = load_state(
            self.facility, self.state_path, allow_unchecksummed=True
        )
        self.assertTrue(restored.orders or restored.robots)

    def test_hmac_round_trip(self):
        coordinator = self._coordinator()
        save_state(coordinator, self.state_path, key=b"k" * 32)
        data = json.loads(self.state_path.read_text("utf-8"))
        self.assertEqual(data["checksum_alg"], "hmac-sha256")
        restored = load_state(self.facility, self.state_path, key=b"k" * 32)
        self.assertEqual(len(restored.orders), len(coordinator.orders))

    def test_hmac_wrong_or_missing_key_is_refused(self):
        save_state(self._coordinator(), self.state_path, key=b"k" * 32)
        with self.assertRaises(StateFormatError):
            load_state(self.facility, self.state_path, key=b"x" * 32)
        with self.assertRaises(StateFormatError):
            load_state(self.facility, self.state_path)

    def test_hmac_edit_with_recomputed_sha256_is_refused(self):
        """Without the key an attacker can edit the file and recompute SHA-256."""
        import hashlib

        save_state(self._coordinator(), self.state_path, key=b"k" * 32)
        data = json.loads(self.state_path.read_text("utf-8"))
        data["tuning"]["min_battery"] = 0.99
        data["checksum_alg"] = "sha256"  # downgrade attempt
        payload = {k: v for k, v in data.items() if k != "checksum"}
        data["checksum"] = hashlib.sha256(
            json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest()
        self.state_path.write_text(json.dumps(data), "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(self.facility, self.state_path, key=b"k" * 32)

    def test_hmac_key_forbids_unchecksummed_migration(self):
        save_state(self._coordinator(), self.state_path, key=b"k" * 32)
        data = json.loads(self.state_path.read_text("utf-8"))
        data.pop("checksum")
        self.state_path.write_text(json.dumps(data), "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(
                self.facility, self.state_path, key=b"k" * 32,
                allow_unchecksummed=True,
            )

    def test_save_fsyncs_file_and_leaves_no_temp_files(self):
        from unittest import mock

        with mock.patch("os.fsync", wraps=__import__("os").fsync) as fsync:
            save_state(self._coordinator(), self.state_path)
        self.assertGreaterEqual(fsync.call_count, 1)
        leftovers = [
            p.name for p in self.state_path.parent.iterdir()
            if p.name.endswith(".tmp")
        ]
        self.assertEqual(leftovers, [])

    def test_failed_write_keeps_previous_file_and_cleans_up(self):
        from unittest import mock

        save_state(self._coordinator(), self.state_path)
        before = self.state_path.read_text("utf-8")
        with mock.patch("os.replace", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                save_state(self._coordinator(), self.state_path)
        self.assertEqual(self.state_path.read_text("utf-8"), before)
        self.assertEqual(
            [p for p in self.state_path.parent.iterdir() if p.name.endswith(".tmp")],
            [],
        )

    def test_concurrent_writers_never_corrupt_the_file(self):
        import threading

        coordinator = self._coordinator()
        errors = []

        def writer():
            try:
                for _ in range(15):
                    save_state(coordinator, self.state_path)
            except Exception as exc:  # noqa: BLE001
                errors.append(exc)

        threads = [threading.Thread(target=writer) for _ in range(4)]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        self.assertEqual(errors, [])
        load_state(self.facility, self.state_path)  # still valid

    def test_newer_version_rejected(self):
        coordinator = self._coordinator()
        data = coordinator_to_dict(coordinator)
        data["version"] = 999
        with self.assertRaises(StateFormatError):
            coordinator_from_dict(self.facility, data)

    def test_malformed_json_rejected(self):
        bad = Path(self.tmp.name) / "broken.json"
        bad.write_text("{not json", "utf-8")
        with self.assertRaises(StateFormatError):
            load_state(self.facility, bad)


class ServicePersistenceTests(unittest.TestCase):
    """OrderService writes state on mutation and rebuilds replay keys."""

    def setUp(self):
        self.facility = load_facility()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.state_path = str(Path(self.tmp.name) / "svc_state.json")

    def _service(self, coordinator=None):
        coordinator = coordinator or FleetCoordinator(
            self.facility,
            {"amr_01": robot("amr_01", "pick_1")},
        )
        return OrderService(
            self.facility, coordinator, clock=lambda: 0.0,
            state_path=self.state_path,
        )

    def _body(self, **overrides):
        body = {
            "task_type": "move_pallet",
            "required_capabilities": ["navigation.autonomous"],
            "pickup_node": "pick_1",
            "dropoff_node": "drop_1",
        }
        body.update(overrides)
        return body

    def test_submit_writes_state_file(self):
        service = self._service()
        service.submit_order(self._body(), idempotency_key="k1")
        self.assertTrue(Path(self.state_path).exists())
        data = json.loads(Path(self.state_path).read_text("utf-8"))
        self.assertEqual(data["format"], "valtoryn-fleet-state")
        self.assertEqual(len(data["orders"]), 1)

    def test_restart_preserves_order_and_replay(self):
        service = self._service()
        snapshot, created = service.submit_order(
            self._body(), idempotency_key="k1"
        )
        self.assertTrue(created)

        # "Restart": new service over a coordinator loaded from the file.
        restored = load_state(self.facility, self.state_path)
        service2 = self._service(coordinator=restored)
        replay, created2 = service2.submit_order(
            self._body(), idempotency_key="k1"
        )
        self.assertFalse(created2)  # recognised as a replay, not a new order
        self.assertEqual(replay["order_id"], snapshot["order_id"])
        self.assertEqual(len(service2.coordinator.orders), 1)

    def test_no_state_file_means_no_writes(self):
        coordinator = FleetCoordinator(
            self.facility, {"amr_01": robot("amr_01", "pick_1")}
        )
        service = OrderService(
            self.facility, coordinator, clock=lambda: 0.0
        )
        service.submit_order(self._body(), idempotency_key="k1")
        self.assertFalse(Path(self.state_path).exists())


if __name__ == "__main__":
    unittest.main()
