#!/usr/bin/env python3
"""Audit log completeness and error hygiene of the order API (issue #48)."""
from __future__ import annotations

import json
import sys
import tempfile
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

TOKEN = "audit-token"


class AuditTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.audit = Path(self.tmp.name) / "audit.jsonl"
        facility = load_facility()
        self.service = OrderService(
            facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
        )
        self.logged = []
        self.server = make_server(
            self.service, host="127.0.0.1", port=0, log=self.logged.append,
            auth_token=TOKEN, audit_log_path=self.audit,
        )
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)
        self.tmp.cleanup()

    def call(self, method, path, body=None, token=TOKEN):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["Authorization"] = f"Bearer {token}"
        data = body if isinstance(body, bytes) else (
            json.dumps(body).encode() if body is not None else None
        )
        req = urllib.request.Request(
            self.base + path, data=data, method=method, headers=headers
        )
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, r.headers, json.loads(r.read() or b"{}")
        except urllib.error.HTTPError as exc:
            return exc.code, exc.headers, json.loads(exc.read() or b"{}")

    def entries(self):
        return [json.loads(l) for l in self.audit.read_text("utf-8").splitlines()]

    def test_failed_authentication_is_audited(self):
        status, headers, _ = self.call("GET", "/orders", token="wrong")
        self.assertEqual(status, 401)
        entry = self.entries()[-1]
        self.assertEqual(entry["status"], 401)
        self.assertEqual(entry["auth"], "denied")
        self.assertEqual(entry["request_id"], headers["X-Request-Id"])
        self.assertNotIn("wrong", json.dumps(entry))

    def test_client_errors_and_not_found_are_audited(self):
        self.assertEqual(self.call("GET", "/nope")[0], 404)
        self.assertEqual(self.call("GET", "/orders/missing")[0], 404)
        self.assertEqual(self.call("POST", "/orders", b"{not json")[0], 400)
        statuses = [e["status"] for e in self.entries()]
        self.assertEqual(statuses, [404, 404, 400])
        self.assertTrue(all(e["auth"] == "ok" for e in self.entries()))

    def test_success_records_auth_and_request_id(self):
        status, headers, _ = self.call("GET", "/robots")
        entry = self.entries()[-1]
        self.assertEqual((status, entry["status"], entry["auth"]), (200, 200, "ok"))
        self.assertEqual(entry["request_id"], headers["X-Request-Id"])
        health = self.call("GET", "/health", token=None)
        self.assertEqual(self.entries()[-1]["auth"], "exempt")
        self.assertEqual(health[0], 200)

    def test_query_string_is_not_logged(self):
        self.call("GET", "/orders?state=PENDING&secret=abc")
        entry = self.entries()[-1]
        self.assertEqual(entry["path"], f"{API_PREFIX}/orders")
        self.assertNotIn("secret", json.dumps(entry))

    def test_internal_error_is_generic_audited_and_logged_server_side(self):
        def boom():
            raise RuntimeError("/srv/private/state.json: Permission denied")

        self.service.health = boom
        status, headers, payload = self.call("GET", "/health", token=None)
        self.assertEqual(status, 500)
        detail = payload["error"]["detail"]
        self.assertNotIn("/srv/private", detail)
        self.assertNotIn("RuntimeError", detail)
        self.assertIn(headers["X-Request-Id"], detail)
        self.assertEqual(self.entries()[-1]["status"], 500)
        self.assertTrue(
            any("/srv/private/state.json" in line for line in self.logged), self.logged
        )


class RateLimitAuditTests(unittest.TestCase):
    def test_rate_limited_requests_are_audited(self):
        with tempfile.TemporaryDirectory() as tmp:
            audit = Path(tmp) / "audit.jsonl"
            facility = load_facility()
            service = OrderService(
                facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
            )
            server = make_server(
                service, host="127.0.0.1", port=0, log=None,
                rate_limit=1.0, audit_log_path=audit,
            )
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            host, port = server.server_address[:2]
            url = f"http://{host}:{port}{API_PREFIX}/health"
            codes = []
            for _ in range(4):
                try:
                    codes.append(urllib.request.urlopen(url, timeout=5).status)
                except urllib.error.HTTPError as exc:
                    codes.append(exc.code)
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)
            self.assertIn(429, codes)
            logged = [json.loads(l)["status"] for l in audit.read_text().splitlines()]
            self.assertIn(429, logged)
            self.assertEqual(len(logged), len(codes))


if __name__ == "__main__":
    unittest.main()
