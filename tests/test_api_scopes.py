#!/usr/bin/env python3
"""Authorization scopes and per-credential audit identity (issue #52).

One token used to reach every route. Named credentials now carry scopes:
``wms`` (order intake and dispatch), ``operator`` (human interventions),
``gateway:<robot_id>`` (one robot's callbacks) and ``admin`` (all of them).
A valid credential without the route's scope gets 403, not 401.
"""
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
from valtoryn_facility.api import (  # noqa: E402
    API_PREFIX,
    Credential,
    OrderService,
    load_credentials_file,
    make_server,
    required_scopes,
)
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

WMS = Credential("wms", "wms-token", frozenset({"wms"}))
GATEWAY = Credential("amr-01-gateway", "amr1-token", frozenset({"gateway:amr_01"}))
OPERATOR = Credential("night-operator", "op-token", frozenset({"operator"}))
CREDENTIALS = (WMS, GATEWAY, OPERATOR)


def make_service() -> OrderService:
    facility = load_facility()
    return OrderService(
        facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
    )


def bearer(token: str) -> dict:
    return {"Authorization": f"Bearer {token}"}


class ScopeTestBase(unittest.TestCase):
    def serve(self, **kwargs):
        self.server = make_server(make_service(), host="127.0.0.1", port=0, **kwargs)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://{self.server.server_address[0]}:{self.server.server_address[1]}{API_PREFIX}"
        self.addCleanup(self.stop)

    def stop(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def request(self, method: str, path: str, body: dict | None = None, headers=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        request = urllib.request.Request(
            self.base + path,
            data=data,
            method=method,
            headers={"Content-Type": "application/json", **(headers or {})},
        )
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as exc:
            payload = exc.read()
            return exc.code, json.loads(payload) if payload.strip() else {}


class ScopeTests(ScopeTestBase):
    def setUp(self):
        self.serve(credentials=CREDENTIALS)

    def test_reads_are_open_to_every_credential(self):
        for credential in CREDENTIALS:
            with self.subTest(credential=credential.name):
                status, _ = self.request("GET", "/orders", headers=bearer(credential.token))
                self.assertEqual(status, 200)

    def test_wms_may_dispatch(self):
        status, _ = self.request("POST", "/dispatch", {}, headers=bearer(WMS.token))
        self.assertEqual(status, 200)

    def test_wms_may_not_report_a_robot_callback(self):
        status, payload = self.request(
            "POST", "/robots/amr_01/position", {"node": "pick_1"}, headers=bearer(WMS.token)
        )
        self.assertEqual(status, 403)
        self.assertEqual(payload["error"]["code"], "FORBIDDEN")

    def test_a_gateway_credential_is_limited_to_its_robot(self):
        own, _ = self.request(
            "POST",
            "/robots/amr_01/position",
            {"node": "pick_1"},
            headers=bearer(GATEWAY.token),
        )
        other, payload = self.request(
            "POST",
            "/robots/amr_02/position",
            {"node": "pick_2"},
            headers=bearer(GATEWAY.token),
        )
        self.assertNotEqual(own, 403)
        self.assertEqual(other, 403)
        self.assertIn("gateway:amr_02", payload["error"]["detail"])

    def test_operator_may_clear_a_hold_but_not_dispatch(self):
        cleared, _ = self.request(
            "POST", "/robots/amr_01/hold/clear", {"node": "pick_1"}, headers=bearer(OPERATOR.token)
        )
        dispatched, payload = self.request(
            "POST", "/dispatch", {}, headers=bearer(OPERATOR.token)
        )
        self.assertNotEqual(cleared, 403)
        self.assertEqual(dispatched, 403)
        self.assertEqual(payload["error"]["code"], "FORBIDDEN")

    def test_an_unknown_token_is_still_rejected(self):
        status, payload = self.request("GET", "/orders", headers=bearer("nope"))
        self.assertEqual(status, 401)
        self.assertEqual(payload["error"]["code"], "UNAUTHORIZED")


class LegacyAndOpenTests(ScopeTestBase):
    def test_a_single_token_keeps_full_access(self):
        self.serve(auth_token="legacy-token")
        headers = bearer("legacy-token")
        dispatched, _ = self.request("POST", "/dispatch", {}, headers=headers)
        callback, _ = self.request(
            "POST", "/robots/amr_01/position", {"node": "pick_1"}, headers=headers
        )
        self.assertEqual(dispatched, 200)
        self.assertNotEqual(callback, 403)

    def test_without_credentials_every_route_stays_open(self):
        self.serve()
        status, _ = self.request("POST", "/dispatch", {})
        self.assertEqual(status, 200)


class AuditIdentityTests(ScopeTestBase):
    def test_each_audit_line_names_the_credential(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "audit.jsonl"
            self.serve(credentials=CREDENTIALS, audit_log_path=path)
            self.request("GET", "/orders", headers=bearer(WMS.token))
            self.request("POST", "/robots/amr_02/position", {}, headers=bearer(GATEWAY.token))
            self.request("GET", "/orders")
            lines = [json.loads(line) for line in path.read_text().splitlines()]
        by_status = {line["status"]: line for line in lines}
        self.assertEqual(by_status[200]["credential"], "wms")
        self.assertEqual(by_status[403]["credential"], "amr-01-gateway")
        self.assertEqual(by_status[401]["credential"], "")
        for line in lines:
            self.assertNotIn("wms-token", json.dumps(line))
            self.assertNotIn("amr1-token", json.dumps(line))


class CredentialFileTests(unittest.TestCase):
    def write(self, document) -> Path:
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "credentials.json"
        path.write_text(json.dumps(document), encoding="utf-8")
        return path

    def test_valid_file_loads_named_scopes(self):
        path = self.write(
            {
                "credentials": [
                    {"name": "wms", "token": "a", "scopes": ["wms"]},
                    {"name": "amr-01", "token": "b", "scopes": ["gateway:amr_01"]},
                ]
            }
        )
        credentials = load_credentials_file(path)
        self.assertEqual([c.name for c in credentials], ["wms", "amr-01"])
        self.assertEqual(credentials[1].scopes, frozenset({"gateway:amr_01"}))

    def test_invalid_documents_are_refused(self):
        cases = {
            "duplicate name": {
                "credentials": [
                    {"name": "a", "token": "1", "scopes": ["wms"]},
                    {"name": "a", "token": "2", "scopes": ["wms"]},
                ]
            },
            "duplicate token": {
                "credentials": [
                    {"name": "a", "token": "1", "scopes": ["wms"]},
                    {"name": "b", "token": "1", "scopes": ["wms"]},
                ]
            },
            "unknown scope": {"credentials": [{"name": "a", "token": "1", "scopes": ["root"]}]},
            "empty scope list": {"credentials": [{"name": "a", "token": "1", "scopes": []}]},
            "empty token": {"credentials": [{"name": "a", "token": "", "scopes": ["wms"]}]},
            "no scopes key": {"credentials": [{"name": "a", "token": "1"}]},
            "empty list": {"credentials": []},
        }
        for label, document in cases.items():
            with self.subTest(case=label):
                with self.assertRaises(ValueError):
                    load_credentials_file(self.write(document))

    def test_missing_or_broken_file_is_refused(self):
        with self.assertRaises(ValueError):
            load_credentials_file(ROOT / "no-such-credentials.json")

    def test_a_server_refuses_invalid_credentials(self):
        with self.assertRaises(ValueError):
            make_server(make_service(), port=0, credentials=[Credential("a", "1", frozenset({"root"}))])
        with self.assertRaises(ValueError):
            make_server(make_service(), port=0, credentials=[Credential("", "1", frozenset({"wms"}))])


class ScopeMappingTests(unittest.TestCase):
    def test_robot_routes_need_the_path_robot_scope(self):
        self.assertEqual(required_scopes("post_position", "amr_01"), ("gateway:amr_01",))
        self.assertEqual(
            required_scopes("post_clear_hold", "amr_01"),
            ("operator", "gateway:amr_01"),
        )

    def test_admin_covers_every_route(self):
        admin = Credential("root", "t", frozenset({"admin"}))
        self.assertTrue(admin.allows("wms"))
        self.assertTrue(admin.allows("gateway:amr_01"))
        self.assertFalse(WMS.allows("gateway:amr_01"))


if __name__ == "__main__":
    unittest.main()
