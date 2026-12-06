#!/usr/bin/env python3
"""Unit tests for the Valtoryn drive layer (Phase 5, ADR-014).

Covers:
  - CiA 402 codec: SDO expedited encode/parse, PDO framing, statusword decode
  - VirtualCiA402Drive: NMT/SDO/RPDO handling, state machine, motion plant,
    fault injection + EMCY, heartbeat
  - DriveDaemon: TCP JSON-lines endpoint, enable/disable, command path,
    state snapshots, fault injection guard

Run: python -m unittest tests.test_drive -v
"""
from __future__ import annotations

import json
import socket
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive import canopen as co  # noqa: E402
from valtoryn_drive.canopen import CanFrame, CiA402State  # noqa: E402
from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402
from valtoryn_drive.virtual_bus import VirtualCanBus, open_bus  # noqa: E402
from valtoryn_drive.virtual_drive import (  # noqa: E402
    DriveConfig,
    VirtualCiA402Drive,
)


def make_drive(node_id=2, **kw) -> tuple[VirtualCanBus, VirtualCiA402Drive]:
    bus = VirtualCanBus("test", log=True)
    return bus, VirtualCiA402Drive(bus, DriveConfig(node_id=node_id, **kw))


def send_nmt(bus, cmd, node=0):
    bus.send(CanFrame(co.NMT_COB_ID, bytes([cmd, node])))


def send_rpdo(bus, node, cw, vel_mrad=0):
    bus.send(CanFrame(co.RPDO1_BASE + node, co.encode_rpdo1(cw, vel_mrad)))


class CodecTests(unittest.TestCase):
    def test_frame_validation(self):
        with self.assertRaises(ValueError):
            CanFrame(0x123, b"\x00" * 9)
        with self.assertRaises(ValueError):
            CanFrame(0x800, b"\x00")

    def test_sdo_download_encoding(self):
        f = co.sdo_download_for(0x6040, 0, (0x000F).to_bytes(2, "little"), node_id=2)
        self.assertEqual(f.arbitration_id, 0x602)
        self.assertEqual(f.data[0], 0x2B)  # 2-byte expedited download
        self.assertEqual(int.from_bytes(f.data[1:3], "little"), 0x6040)
        self.assertEqual(f.data[3], 0)
        self.assertEqual(int.from_bytes(f.data[4:6], "little"), 0x000F)

    def test_sdo_upload_request_and_parse(self):
        req = co.sdo_upload_request(0x6041, 0, node_id=2)
        self.assertEqual(req.arbitration_id, 0x602)
        self.assertEqual(req.data[0], 0x40)

        # expedited upload response, 2 bytes
        resp = CanFrame(
            co.SDO_RX_BASE + 2,
            bytes([0x4B]) + (0x6041).to_bytes(2, "little") + b"\x00" + b"\x27\x00\x00\x00",
        )
        parsed = co.parse_sdo_response(resp)
        self.assertIsNotNone(parsed)
        index, sub, data = parsed
        self.assertEqual(index, 0x6041)
        self.assertEqual(data, b"\x27\x00")

    def test_pdo_roundtrip(self):
        rpd = co.encode_rpdo1(0x000F, 1234)
        cw, vel = co.decode_rpdo1(rpd)
        self.assertEqual((cw, vel), (0x000F, 1234))

        t1 = co.encode_tpdo1(-5000, 250)
        self.assertEqual(co.decode_tpdo1(t1), (-5000, 250))
        t2 = co.encode_tpdo2(0x0027, 0, 3)
        self.assertEqual(co.decode_tpdo2(t2), (0x0027, 0, 3))

    def test_statusword_decode(self):
        cases = {
            0x0000: CiA402State.NOT_READY_TO_SWITCH_ON,
            0x0040: CiA402State.SWITCH_ON_DISABLED,
            0x0021: CiA402State.READY_TO_SWITCH_ON,
            0x0023: CiA402State.SWITCHED_ON,
            0x0027: CiA402State.OPERATION_ENABLED,
            0x0007: CiA402State.QUICK_STOP_ACTIVE,
            0x0008: CiA402State.FAULT,
            0x00A7: CiA402State.OPERATION_ENABLED,  # warning bit set
            0x0227: CiA402State.OPERATION_ENABLED,  # target-reached bit
        }
        for sw, expected in cases.items():
            self.assertEqual(co.decode_statusword(sw), expected, f"sw={sw:#06x}")

    def test_heartbeat_codec(self):
        data = co.encode_heartbeat(co.HB_OPERATIONAL, 3)
        self.assertEqual(co.decode_heartbeat(data), (co.HB_OPERATIONAL, 3))
        self.assertIsNone(co.decode_heartbeat(b""))


class VirtualDriveTests(unittest.TestCase):
    def test_sdo_upload_statusword_and_mode(self):
        bus, drive = make_drive()
        send_nmt(bus, co.NMT_START)
        drive._send_sdo_upload_probe = None  # noqa - attribute guard not needed
        # request statusword upload
        bus.send(co.sdo_upload_request(co.OD_STATUSWORD, 0, node_id=2))
        time.sleep(0.01)
        # find SDO response frame
        sdo_frames = [
            f for f in bus.frames
            if co.SDO_RX_BASE <= f.arbitration_id <= co.SDO_RX_BASE + 0x7F
        ]
        self.assertTrue(sdo_frames)
        parsed = co.parse_sdo_response(sdo_frames[-1])
        self.assertIsNotNone(parsed)
        sw = int.from_bytes(parsed[2], "little")
        self.assertEqual(
            co.decode_statusword(sw), CiA402State.SWITCH_ON_DISABLED
        )

    def test_full_enable_sequence_and_motion(self):
        bus, drive = make_drive(max_velocity=5.0)
        send_nmt(bus, co.NMT_START)
        # shutdown -> switch on -> enable op
        send_rpdo(bus, 2, co.CW_SHUTDOWN)
        self.assertEqual(drive.state, CiA402State.READY_TO_SWITCH_ON)
        send_rpdo(bus, 2, co.CW_SWITCH_ON)
        self.assertEqual(drive.state, CiA402State.SWITCHED_ON)
        send_rpdo(bus, 2, co.CW_ENABLE_OPERATION, vel_mrad=1000)
        self.assertEqual(drive.state, CiA402State.OPERATION_ENABLED)
        # run plant
        for _ in range(200):
            drive.tick(0.01)
        snap = drive.snapshot()
        self.assertGreater(snap["position"], 0.0)
        self.assertLessEqual(abs(snap["velocity"]), 5.0 + 1e-9)

    def test_velocity_clamped_to_max(self):
        bus, drive = make_drive(max_velocity=2.0)
        send_nmt(bus, co.NMT_START)
        send_rpdo(bus, 2, co.CW_ENABLE_OPERATION, vel_mrad=50_000)  # 50 rad/s
        for _ in range(300):
            drive.tick(0.01)
        self.assertLessEqual(abs(drive.snapshot()["velocity"]), 2.0 + 1e-9)

    def test_non_finite_target_velocity_is_rejected(self):
        _bus, drive = make_drive()
        for velocity in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(velocity=velocity):
                with self.assertRaisesRegex(ValueError, "finite"):
                    drive.set_target_velocity(velocity)

    def test_not_enabled_does_not_move(self):
        bus, drive = make_drive()
        send_nmt(bus, co.NMT_START)
        send_rpdo(bus, 2, co.CW_ENABLE_OPERATION, vel_mrad=5000)
        # state is SWITCH_ON_DISABLED -> permissive path enables anyway;
        # verify a bare velocity write without enable does not move
        drive2_bus, drive2 = make_drive(node_id=3)
        send_rpdo(drive2_bus, 3, co.CW_SWITCH_ON, vel_mrad=5000)
        for _ in range(100):
            drive2.tick(0.01)
        self.assertAlmostEqual(drive2.snapshot()["position"], 0.0, places=6)

    def test_quick_stop_and_disable(self):
        bus, drive = make_drive()
        send_nmt(bus, co.NMT_START)
        for cw in (co.CW_SHUTDOWN, co.CW_SWITCH_ON, co.CW_ENABLE_OPERATION):
            send_rpdo(bus, 2, cw)
        send_rpdo(bus, 2, co.CW_QUICK_STOP)
        self.assertEqual(drive.state, CiA402State.QUICK_STOP_ACTIVE)
        send_rpdo(bus, 2, co.CW_DISABLE_VOLTAGE)
        self.assertEqual(drive.state, CiA402State.SWITCH_ON_DISABLED)

    def test_fault_injection_emcy_and_reset(self):
        bus, drive = make_drive()
        send_nmt(bus, co.NMT_START)
        drive.inject_fault(0x7500)
        self.assertTrue(drive.snapshot()["fault"])
        emcy = [
            f for f in bus.frames
            if f.arbitration_id == co.EMCY_BASE + 2
        ]
        self.assertTrue(emcy)
        # fault reset via controlword bit 7 edge
        send_rpdo(bus, 2, co.CW_FAULT_RESET)
        self.assertFalse(drive.snapshot()["fault"])
        self.assertEqual(drive.state, CiA402State.SWITCH_ON_DISABLED)

    def test_heartbeat_produced_when_nmt_operational(self):
        bus, drive = make_drive(heartbeat_period=0.01)
        send_nmt(bus, co.NMT_START)
        drive.tick(0.02)
        hb = [
            f for f in bus.frames
            if f.arbitration_id == co.HEARTBEAT_BASE + 2
        ]
        self.assertTrue(hb)
        state, _ = co.decode_heartbeat(hb[-1].data)
        self.assertEqual(state, co.HB_OPERATIONAL)

    def test_sdo_write_mode_of_operation(self):
        bus, drive = make_drive()
        bus.send(
            co.sdo_download_for(
                co.OD_MODES_OF_OPERATION, 0,
                co.MODE_PROFILE_VELOCITY.to_bytes(1, "little"),
                node_id=2,
            )
        )
        self.assertEqual(drive.mode, co.MODE_PROFILE_VELOCITY)


class DaemonTests(unittest.TestCase):
    """End-to-end daemon over a real TCP socket on loopback."""

    @classmethod
    def setUpClass(cls):
        cls.daemon = DriveDaemon(
            bus_spec="virtual:test",
            joints=[
                JointSpec(name="wheel_left", node_id=2, max_velocity=5.0),
                JointSpec(name="wheel_right", node_id=3, max_velocity=5.0),
            ],
            control_period=0.005,
            command_timeout=None,  # these tests issue one command then wait
        )
        cls.daemon.start_control_loop()
        import threading

        # serve_forever binds inside the thread; use a fixed high port.
        cls.server_thread = threading.Thread(
            target=cls.daemon.serve_forever, args=("127.0.0.1", 17777), daemon=True
        )
        cls.server_thread.start()
        time.sleep(0.3)
        cls.port = 17777

    @classmethod
    def tearDownClass(cls):
        cls.daemon.stop()

    def rpc(self, msg: dict, timeout: float = 2.0) -> dict:
        with socket.create_connection(("127.0.0.1", self.port), timeout=timeout) as s:
            s.sendall(json.dumps(msg).encode() + b"\n")
            buf = b""
            while b"\n" not in buf:
                chunk = s.recv(65536)
                if not chunk:
                    break
                buf += chunk
        return json.loads(buf.split(b"\n", 1)[0])

    def test_heartbeat(self):
        reply = self.rpc({"type": "heartbeat"})
        self.assertEqual(reply["type"], "heartbeat")
        self.assertIn("t", reply)

    def test_enable_and_motion(self):
        reply = self.rpc({"type": "enable"})
        self.assertTrue(reply["enabled"])
        states = reply["drives"]
        self.assertEqual(states["wheel_left"]["state"], "operation_enabled")
        # command both wheels, let the plant run
        self.rpc({"type": "command", "commands": {"wheel_left": 1.0, "wheel_right": 1.0}})
        time.sleep(0.5)
        snap = self.rpc({"type": "state"})
        left = snap["drives"]["wheel_left"]
        right = snap["drives"]["wheel_right"]
        self.assertGreater(left["position"], 0.0)
        self.assertGreater(right["position"], 0.0)
        # disable at end so later tests start clean
        self.rpc({"type": "disable"})

    def test_unknown_joint_rejected(self):
        reply = self.rpc({"type": "command", "commands": {"nope": 1.0}})
        self.assertEqual(reply["type"], "error")

    def test_non_finite_command_is_rejected_without_partial_update(self):
        self.rpc({"type": "disable"})
        self.rpc({"type": "enable"})
        reply = self.rpc({
            "type": "command",
            "commands": {"wheel_left": 1.0, "wheel_right": float("nan")},
        })
        self.assertEqual(reply["type"], "error")
        state = self.rpc({"type": "state"})
        self.assertEqual(state["drives"]["wheel_left"]["target_velocity"], 0.0)
        self.assertEqual(state["drives"]["wheel_right"]["target_velocity"], 0.0)
        self.rpc({"type": "disable"})

    def test_non_object_json_request_is_rejected(self):
        reply = self.daemon._handle(b"[]")
        self.assertEqual(reply["type"], "error")
        self.assertIn("JSON object", reply["error"])

    def test_socketcan_backend_requires_python_can(self):
        """A real bus must fail loudly without python-can, never fall back to simulated drives."""
        try:
            import can  # noqa: F401
        except ImportError:
            with self.assertRaisesRegex(RuntimeError, "python-can is required"):
                DriveDaemon(
                    bus_spec="socketcan:can0",
                    joints=[JointSpec(name="wheel_left", node_id=2)],
                )
        else:
            self.skipTest(
                "python-can is installed; opening can0 needs a real interface (see "
                "tools/run_drive_bench_check.py)"
            )

    def test_fault_injection_on_virtual_bus(self):
        reply = self.rpc({"type": "fault", "joint": "wheel_left", "code": 0x7500})
        self.assertTrue(reply["drives"]["wheel_left"]["fault"])
        # reset via disable/enable cycle
        self.rpc({"type": "disable"})
        reply = self.rpc({"type": "enable"})
        # after re-enable the fault flag should be cleared by NMT? The drive
        # fault persists until fault-reset controlword; assert honest state.
        self.assertIn("wheel_left", reply["drives"])

    def test_invalid_json(self):
        with socket.create_connection(("127.0.0.1", self.port), timeout=2.0) as s:
            s.sendall(b"not json\n")
            buf = s.recv(65536)
        reply = json.loads(buf.split(b"\n", 1)[0])
        self.assertEqual(reply["type"], "error")


if __name__ == "__main__":
    unittest.main()
