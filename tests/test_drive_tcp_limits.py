#!/usr/bin/env python3
"""Drive-daemon TCP endpoint limits (issue #65)."""
from __future__ import annotations

import json
import socket
import sys
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402


def start(name, **limits):
    daemon = DriveDaemon(
        bus_spec=f"virtual:{name}",
        joints=[JointSpec(name="wheel_left", node_id=2)],
        control_period=0.01,
    )
    for key, value in limits.items():
        setattr(daemon, key, value)
    thread = threading.Thread(
        target=daemon.serve_forever, args=("127.0.0.1", 0), daemon=True
    )
    thread.start()
    deadline = time.monotonic() + 3
    while daemon._listener is None and time.monotonic() < deadline:
        time.sleep(0.01)
    return daemon, daemon._listener.getsockname()[1]


def read_until_close(sock, timeout=3.0):
    sock.settimeout(timeout)
    data = b""
    try:
        while chunk := sock.recv(65536):
            data += chunk
    except (socket.timeout, ConnectionResetError):
        pass
    return data


class TcpLimitTests(unittest.TestCase):
    def test_overlong_line_without_newline_is_cut_off(self):
        daemon, port = start("tcp-long", max_line_bytes=1024)
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
                sock.sendall(b"x" * 5000)  # no newline: used to buffer forever
                data = read_until_close(sock)
            self.assertIn(b"line too long", data)
            deadline = time.monotonic() + 2
            while daemon._clients and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(daemon._clients, [])
        finally:
            daemon.stop()

    def test_overlong_complete_line_is_rejected(self):
        daemon, port = start("tcp-long2", max_line_bytes=64)
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
                sock.sendall(b'{"type": "state", "pad": "' + b"y" * 200 + b'"}\n')
                self.assertIn(b"line too long", read_until_close(sock))
        finally:
            daemon.stop()

    def test_normal_requests_still_work(self):
        daemon, port = start("tcp-ok")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
                sock.sendall(b'{"type": "state"}\n')
                sock.settimeout(3)
                reply = json.loads(sock.recv(65536).split(b"\n")[0])
            self.assertEqual(reply["type"], "state")
        finally:
            daemon.stop()

    def test_client_limit_refuses_the_extra_connection(self):
        daemon, port = start("tcp-cap", max_clients=2)
        held = []
        try:
            for _ in range(2):
                held.append(socket.create_connection(("127.0.0.1", port), timeout=3))
            deadline = time.monotonic() + 2
            while len(daemon._clients) < 2 and time.monotonic() < deadline:
                time.sleep(0.02)
            extra = socket.create_connection(("127.0.0.1", port), timeout=3)
            self.assertIn(b"too many clients", read_until_close(extra))
            extra.close()
            # existing clients are unaffected
            held[0].sendall(b'{"type": "state"}\n')
            held[0].settimeout(3)
            self.assertIn(b'"state"', held[0].recv(65536))
        finally:
            for sock in held:
                sock.close()
            daemon.stop()

    def test_idle_client_is_disconnected(self):
        daemon, port = start("tcp-idle", client_idle_timeout=0.4)
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
                started = time.monotonic()
                self.assertEqual(read_until_close(sock, timeout=3.0), b"")
                self.assertLess(time.monotonic() - started, 2.5)
        finally:
            daemon.stop()

    def test_non_loopback_listen_is_refused_without_opt_in(self):
        daemon = DriveDaemon(
            bus_spec="virtual:tcp-remote",
            joints=[JointSpec(name="wheel_left", node_id=2)],
        )
        try:
            for host in ("0.0.0.0", "192.168.1.10", "example.org"):
                with self.subTest(host=host):
                    with self.assertRaisesRegex(ValueError, "non-loopback"):
                        daemon.serve_forever(host, 0)
        finally:
            daemon.stop()

    def test_loopback_forms_are_accepted(self):
        for host in ("127.0.0.1", "localhost", "::1"):
            from valtoryn_drive.daemon import _is_loopback

            self.assertTrue(_is_loopback(host), host)


if __name__ == "__main__":
    unittest.main()
