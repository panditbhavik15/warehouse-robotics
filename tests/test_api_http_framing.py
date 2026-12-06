#!/usr/bin/env python3
"""HTTP framing safety of the order API (QA audit #43, issue #46)."""
from __future__ import annotations

import socket
import sys
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import build_fleet  # noqa: E402
from valtoryn_facility.api import API_PREFIX, OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

TOKEN = "framing-token"


class FramingTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility()
        service = OrderService(
            facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
        )
        self.server = make_server(
            service, host="127.0.0.1", port=0, log=None, auth_token=TOKEN
        )
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addr = self.server.server_address[:2]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def exchange(self, raw: bytes) -> bytes:
        with socket.create_connection(self.addr, timeout=5) as sock:
            sock.sendall(raw)
            sock.shutdown(socket.SHUT_WR)
            data = b""
            while chunk := sock.recv(65536):
                data += chunk
        return data

    def test_oversized_body_closes_connection_and_does_not_desync(self):
        pipelined = (
            f"GET {API_PREFIX}/health HTTP/1.1\r\nHost: x\r\n\r\n".encode()
        )
        raw = (
            f"POST {API_PREFIX}/orders HTTP/1.1\r\nHost: x\r\n"
            f"Authorization: Bearer {TOKEN}\r\nContent-Length: 2097152\r\n\r\n"
        ).encode() + pipelined
        reply = self.exchange(raw)
        self.assertEqual(reply.count(b"HTTP/1.1 "), 1, reply[:300])
        self.assertTrue(reply.startswith(b"HTTP/1.1 413"))
        self.assertIn(b"Connection: close", reply)

    def test_unauthorised_post_with_body_closes_connection(self):
        body = b'{"x": 1}'
        smuggled = f"GET {API_PREFIX}/robots HTTP/1.1\r\nHost: x\r\n\r\n".encode()
        raw = (
            f"POST {API_PREFIX}/orders HTTP/1.1\r\nHost: x\r\n"
            f"Content-Length: {len(body) + len(smuggled)}\r\n\r\n"
        ).encode() + body + smuggled
        reply = self.exchange(raw)
        self.assertEqual(reply.count(b"HTTP/1.1 "), 1, reply[:300])
        self.assertTrue(reply.startswith(b"HTTP/1.1 401"))

    def test_chunked_body_is_rejected(self):
        raw = (
            f"POST {API_PREFIX}/orders HTTP/1.1\r\nHost: x\r\n"
            f"Authorization: Bearer {TOKEN}\r\nTransfer-Encoding: chunked\r\n\r\n"
            "5\r\nhello\r\n0\r\n\r\n"
        ).encode()
        reply = self.exchange(raw)
        self.assertTrue(reply.startswith(b"HTTP/1.1 411"), reply[:200])
        self.assertEqual(reply.count(b"HTTP/1.1 "), 1)

    def test_normal_keepalive_requests_still_work(self):
        raw = (
            f"GET {API_PREFIX}/health HTTP/1.1\r\nHost: x\r\n\r\n"
            f"GET {API_PREFIX}/health HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n"
        ).encode()
        reply = self.exchange(raw)
        self.assertEqual(reply.count(b"HTTP/1.1 200"), 2)


if __name__ == "__main__":
    unittest.main()
