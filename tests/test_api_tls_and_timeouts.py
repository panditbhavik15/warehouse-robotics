#!/usr/bin/env python3
"""TLS handshake isolation and client timeouts of the order API (issue #47)."""
from __future__ import annotations

import http.client
import shutil
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import build_fleet  # noqa: E402
from valtoryn_facility.api import (  # noqa: E402
    API_PREFIX,
    FleetApiHandler,
    OrderService,
    make_server,
)
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


def make_service() -> OrderService:
    facility = load_facility()
    return OrderService(
        facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
    )


@unittest.skipUnless(shutil.which("openssl"), "openssl CLI not available")
class TlsHandshakeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.cert = str(Path(cls.tmp.name) / "cert.pem")
        cls.key = str(Path(cls.tmp.name) / "key.pem")
        subprocess.run(
            [
                "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                "-keyout", cls.key, "-out", cls.cert, "-days", "1",
                "-subj", "/CN=localhost",
            ],
            check=True,
            capture_output=True,
        )

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def setUp(self):
        self.server = make_server(
            make_service(), host="127.0.0.1", port=0, log=None,
            certfile=self.cert, keyfile=self.key,
        )
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addr = self.server.server_address[:2]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def https_health(self) -> int:
        ctx = ssl.create_default_context(cafile=self.cert)
        ctx.check_hostname = False
        conn = http.client.HTTPSConnection(*self.addr, timeout=5, context=ctx)
        conn.request("GET", f"{API_PREFIX}/health")
        status = conn.getresponse().status
        conn.close()
        return status

    def test_https_request_succeeds(self):
        self.assertEqual(self.https_health(), 200)

    def test_silent_client_does_not_block_other_clients(self):
        stalled = socket.create_connection(self.addr, timeout=5)  # never handshakes
        try:
            started = time.monotonic()
            self.assertEqual(self.https_health(), 200)
            self.assertLess(time.monotonic() - started, 3.0)
        finally:
            stalled.close()

    def test_tls_below_1_2_is_not_offered(self):
        self.assertGreaterEqual(
            self.server.ssl_context.minimum_version, ssl.TLSVersion.TLSv1_2
        )


class TimeoutTests(unittest.TestCase):
    def test_handler_has_a_socket_timeout(self):
        self.assertIsNotNone(FleetApiHandler.timeout)
        self.assertGreater(FleetApiHandler.timeout, 0)

    def test_stalled_plain_http_client_is_dropped(self):
        original = FleetApiHandler.timeout
        FleetApiHandler.timeout = 0.5
        server = make_server(make_service(), host="127.0.0.1", port=0, log=None)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            sock = socket.create_connection(server.server_address[:2], timeout=5)
            sock.sendall(b"GET /api/v1/health HTTP/1.1\r\nHost: x\r\n")  # unfinished
            started = time.monotonic()
            data = sock.recv(1024)  # server gives up and closes
            self.assertLess(time.monotonic() - started, 4.0)
            self.assertEqual(data, b"")
            sock.close()
        finally:
            FleetApiHandler.timeout = original
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)


if __name__ == "__main__":
    unittest.main()
