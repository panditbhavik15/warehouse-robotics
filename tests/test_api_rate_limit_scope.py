#!/usr/bin/env python3
"""Rate-limit identity and per-token budgets (issue #51).

The pre-auth limiter keys on the client address. Behind a proxy every caller
shares one address, so an optional trusted-proxy header and a second per-token
budget keep one caller from exhausting another caller's allowance.
"""
from __future__ import annotations

import http.client
import sys
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import build_fleet  # noqa: E402
from valtoryn_facility.api import (  # noqa: E402
    API_PREFIX,
    OrderService,
    make_server,
    parse_trusted_proxies,
)
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

TOKEN = "s3cret-token"


def make_service() -> OrderService:
    facility = load_facility()
    return OrderService(
        facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
    )


class ServerTest(unittest.TestCase):
    """Serve a real HTTP server on loopback for each test."""

    def serve(self, **kwargs):
        self.server = make_server(make_service(), host="127.0.0.1", port=0, **kwargs)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addr = self.server.server_address[:2]
        self.addCleanup(self.stop)

    def stop(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def get(self, path: str, headers: dict | None = None) -> int:
        conn = http.client.HTTPConnection(*self.addr, timeout=5)
        try:
            conn.request("GET", f"{API_PREFIX}{path}", headers=headers or {})
            response = conn.getresponse()
            response.read()
            return response.status
        finally:
            conn.close()


class ProxyParsingTests(unittest.TestCase):
    def test_addresses_and_cidr_blocks_are_accepted(self):
        networks = parse_trusted_proxies(["10.0.0.5", "192.168.0.0/16", " "])
        self.assertEqual(len(networks), 2)
        self.assertIn("10.0.0.5/32", [str(n) for n in networks])

    def test_an_invalid_value_refuses_to_start(self):
        with self.assertRaises(ValueError):
            parse_trusted_proxies(["not-an-address"])
        with self.assertRaises(ValueError):
            make_server(make_service(), port=0, trusted_proxies=["10.0.0.0/99"])


class TrustedProxyHeaderTests(ServerTest):
    def test_header_from_an_untrusted_peer_is_ignored(self):
        self.serve(rate_limit=1.0)
        self.assertEqual(self.get("/health", {"X-Forwarded-For": "203.0.113.1"}), 200)
        # A different claimed address must not buy a second bucket.
        self.assertEqual(self.get("/health", {"X-Forwarded-For": "203.0.113.2"}), 429)

    def test_header_from_a_trusted_proxy_splits_the_buckets(self):
        self.serve(rate_limit=1.0, trusted_proxies=["127.0.0.1"])
        self.assertEqual(self.get("/health", {"X-Forwarded-For": "203.0.113.1"}), 200)
        self.assertEqual(self.get("/health", {"X-Forwarded-For": "203.0.113.2"}), 200)

    def test_only_the_rightmost_forwarded_hop_is_used(self):
        self.serve(rate_limit=1.0, trusted_proxies=["127.0.0.1"])
        # A caller may write the left entries; the proxy appends the real one.
        self.assertEqual(
            self.get("/health", {"X-Forwarded-For": "6.6.6.6, 203.0.113.9"}), 200
        )
        self.assertEqual(
            self.get("/health", {"X-Forwarded-For": "7.7.7.7, 203.0.113.9"}), 429
        )


class PerTokenLimitTests(ServerTest):
    def test_token_limit_is_separate_from_the_address_limit(self):
        self.serve(
            auth_token=TOKEN, rate_limit=100.0, rate_limit_per_token=1.0
        )
        headers = {"Authorization": f"Bearer {TOKEN}"}
        self.assertEqual(self.get("/robots", headers), 200)
        # The credential's own budget is now empty ...
        self.assertEqual(self.get("/robots", headers), 429)
        # ... but the address budget was not drained by it.
        self.assertEqual(self.get("/health"), 200)

    def test_token_limit_is_off_by_default(self):
        self.serve(auth_token=TOKEN)
        headers = {"Authorization": f"Bearer {TOKEN}"}
        self.assertEqual(self.get("/robots", headers), 200)
        self.assertEqual(self.get("/robots", headers), 200)
        self.assertFalse(self.server._token_buckets)

    def test_token_buckets_never_store_the_token_itself(self):
        self.serve(auth_token=TOKEN, rate_limit_per_token=5.0)
        self.assertEqual(
            self.get("/robots", {"Authorization": f"Bearer {TOKEN}"}), 200
        )
        self.assertTrue(self.server._token_buckets)
        for key in self.server._token_buckets:
            self.assertTrue(key.startswith("token:"))
            self.assertNotIn(TOKEN, key)
            self.assertNotIn(TOKEN, str(self.server._token_buckets[key]))

    def test_requests_without_a_token_use_only_the_address_bucket(self):
        self.serve(rate_limit=100.0, rate_limit_per_token=1.0)
        self.assertEqual(self.get("/health"), 200)
        self.assertEqual(self.get("/health"), 200)
        self.assertFalse(self.server._token_buckets)


if __name__ == "__main__":
    unittest.main()
