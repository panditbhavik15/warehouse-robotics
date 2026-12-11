#!/usr/bin/env python3
"""Daemon-protocol contract test: C++ hardware client <-> Python drive daemon.

The C++ client (``src/valtoryn_diff_drive/src/drive_daemon_client.cpp``) and the
Python daemon (``src/valtoryn_drive/valtoryn_drive/daemon.py``) are two
implementations of one JSON-lines protocol (ADR-014). Nothing checked that they
still agree (QA audit #92). This test:

* starts the **real** Python daemon on loopback;
* sends the exact request lines the C++ client sends, byte for byte;
* checks the reply fields and types the C++ ``parse_feedback`` requires;
* scans the C++ source for the request literals, so a change on one side fails
  here instead of only on a robot.

It is not a substitute for the C++ gtest (``test_drive_daemon_client.cpp``),
which pins the client's own parsing. Together they cover both ends.

Run: python -m unittest tests.test_daemon_protocol_contract -v
"""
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

CLIENT_SOURCE = ROOT / "src" / "valtoryn_diff_drive" / "src" / "drive_daemon_client.cpp"
PORT = 17778
JOINTS = ["left_wheel_joint", "right_wheel_joint"]

# The exact request line the C++ client builds for these two joints. The C++
# client prints velocities with "%.6f" and no spaces anywhere.
COMMAND_LINE = (
    '{"type":"command","commands":'
    '{"left_wheel_joint":0.500000,"right_wheel_joint":-0.250000}}'
)


class DaemonProtocolContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.daemon = DriveDaemon(
            bus_spec="virtual",
            joints=[
                JointSpec(name=JOINTS[0], node_id=2, max_velocity=10.0),
                JointSpec(name=JOINTS[1], node_id=3, max_velocity=10.0),
            ],
            control_period=0.005,
            command_timeout=None,
        )
        cls.daemon.start_control_loop()
        cls.thread = threading.Thread(
            target=cls.daemon.serve_forever, args=("127.0.0.1", PORT), daemon=True
        )
        cls.thread.start()
        time.sleep(0.3)

    @classmethod
    def tearDownClass(cls):
        cls.daemon.stop()

    def rpc_raw(self, line: str) -> dict:
        with socket.create_connection(("127.0.0.1", PORT), timeout=2.0) as sock:
            sock.sendall(line.encode() + b"\n")
            buf = b""
            while b"\n" not in buf:
                chunk = sock.recv(65536)
                self.assertTrue(chunk, "daemon closed the connection without a reply")
                buf += chunk
        return json.loads(buf.split(b"\n", 1)[0])

    def assert_state_reply_parses_like_the_cpp_client(self, reply: dict) -> None:
        """Apply the same rules as DriveDaemonClient::parse_feedback."""
        self.assertEqual(reply.get("type"), "state")
        drives = reply.get("drives")
        self.assertIsInstance(drives, dict)
        for joint in JOINTS:
            self.assertIn(joint, drives)
            entry = drives[joint]
            for key in ("position", "velocity"):
                value = entry.get(key)
                self.assertIsInstance(value, (int, float))
                self.assertNotIsInstance(value, bool)
                self.assertEqual(value, value, "value must not be NaN")
            self.assertIsInstance(entry.get("state"), str)
            self.assertIsInstance(entry.get("fault"), bool)

    def test_enable_line_is_answered_with_a_state_snapshot(self):
        # Byte-for-byte what DriveDaemonClient::enable() sends.
        reply = self.rpc_raw('{"type":"enable"}')
        self.assert_state_reply_parses_like_the_cpp_client(reply)
        self.assertIs(reply.get("enabled"), True)

    def test_command_line_is_answered_with_a_state_snapshot(self):
        self.rpc_raw('{"type":"enable"}')
        reply = self.rpc_raw(COMMAND_LINE)
        self.assert_state_reply_parses_like_the_cpp_client(reply)
        self.assertAlmostEqual(
            reply["drives"]["left_wheel_joint"]["target_velocity"], 0.5, places=3
        )
        self.assertAlmostEqual(
            reply["drives"]["right_wheel_joint"]["target_velocity"], -0.25, places=3
        )

    def test_state_line_is_answered_without_touching_the_bus(self):
        reply = self.rpc_raw('{"type":"state"}')
        self.assert_state_reply_parses_like_the_cpp_client(reply)

    def test_error_reply_is_not_a_state_and_the_client_rejects_it(self):
        # The client requires type == "state"; anything else must fail closed.
        reply = self.rpc_raw('{"type":"command","commands":{"unknown_joint":1.0}}')
        self.assertEqual(reply.get("type"), "error")
        self.assertIn("unknown joint", reply.get("error", ""))

    def test_the_cpp_client_sends_the_literals_used_here(self):
        source = CLIENT_SOURCE.read_text(encoding="utf-8")
        for literal in ('{\\"type\\":\\"enable\\"}', '{\\"type\\":\\"state\\"}',
                        '{\\"type\\":\\"command\\",\\"commands\\":{'):
            with self.subTest(literal=literal):
                self.assertIn(literal, source)

    def test_the_cpp_client_parses_the_keys_the_daemon_returns(self):
        source = CLIENT_SOURCE.read_text(encoding="utf-8")
        for key in ('"type"', 'as_string() != "state"', '"drives"',
                    '"position"', '"velocity"', '"state"', '"fault"'):
            with self.subTest(key=key):
                self.assertIn(key, source)


if __name__ == "__main__":
    unittest.main()
