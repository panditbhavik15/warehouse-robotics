#!/usr/bin/env python3
"""Tests for the CiA 402 bench-validation work (issue #18).

Covers the parts of the bench checklist that are verifiable without
hardware: the standard-conformant SDO encoding, segmented SDO transfers in
both directions, the physical (master-side) drive path against a simulated
slave on the virtual bus, EDS-driven PDO layout/scaling, the heartbeat and
node-guard watchdog, the daemon in master mode, and the bench tool's
conformance record + parameter-registry output.

Run: python -m unittest tests.test_drive_bench -v
"""
from __future__ import annotations

import json
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_drive import canopen as co  # noqa: E402
from valtoryn_drive.canopen import CanFrame  # noqa: E402
from valtoryn_drive.daemon import DriveDaemon  # noqa: E402
from valtoryn_drive.eds import (  # noqa: E402
    DriveEds,
    PdoEntry,
    decode_pdo,
    encode_pdo,
    load_eds_file,
)
from valtoryn_drive.master import (  # noqa: E402
    PhysicalCiA402Drive,
    SdoAbort,
)
from valtoryn_drive.virtual_bus import VirtualCanBus  # noqa: E402
from valtoryn_drive.virtual_drive import (  # noqa: E402
    DriveConfig,
    VirtualCiA402Drive,
)

from valtoryn_tooling import run_drive_bench_check as bench  # noqa: E402

EDS_PATH = ROOT / "config" / "drives" / "ref-amr-diff-v1.yaml"


def make_pair(node_id: int = 2, max_velocity: float = 16.0, **eds_kw):
    bus = VirtualCanBus("test", log=True)
    slave = VirtualCiA402Drive(
        bus,
        DriveConfig(node_id=node_id, name="wheel", max_velocity=max_velocity),
    )
    eds = DriveEds(node_id=node_id, name="wheel", max_velocity=max_velocity, **eds_kw)
    master = PhysicalCiA402Drive(bus, eds)
    return bus, slave, master


def spin(slave: VirtualCiA402Drive, seconds: float, dt: float = 0.01) -> None:
    steps = max(1, int(seconds / dt))
    for _ in range(steps):
        slave.tick(dt)
        time.sleep(dt / 4)


class ExpeditedSdoTests(unittest.TestCase):
    """CiA 301 expedited size codes: n = unused bytes (4 - length)."""

    def test_download_size_codes(self):
        for length, expected in ((1, 0x2F), (2, 0x2B), (4, 0x23)):
            frame = co.sdo_download_for(0x60FF, 0, b"\x01" * length, node_id=2)
            self.assertEqual(frame.data[0], expected, f"length={length}")

    def test_upload_response_size_codes(self):
        for length, expected in ((1, 0x4F), (2, 0x4B), (4, 0x43)):
            frame = co.sdo_upload_response(0x6041, 0, b"\x00" * length, node_id=2)
            self.assertEqual(frame.data[0], expected, f"length={length}")
            parsed = co.parse_sdo_frame(frame)
            self.assertIsNotNone(parsed)
            self.assertEqual(len(parsed.data), length)

    def test_abort_is_parsed_with_code(self):
        frame = CanFrame(
            co.SDO_RX_BASE + 2,
            bytes([0x80]) + (0x6064).to_bytes(2, "little") + b"\x00"
            + (0x06020000).to_bytes(4, "little"),
        )
        parsed = co.parse_sdo_frame(frame)
        self.assertTrue(parsed.aborted)
        self.assertEqual(parsed.abort_code, 0x06020000)

    def test_unknown_object_aborts_end_to_end(self):
        _bus, _slave, master = make_pair()
        with self.assertRaises(SdoAbort):
            master.read_sdo(0x2FFF, 0, timeout=0.2)


class SegmentedSdoTests(unittest.TestCase):
    def test_device_name_upload_is_segmented(self):
        _bus, _slave, master = make_pair()
        data = master.read_sdo(co.OD_MANUFACTURER_DEVICE_NAME, 0, timeout=0.3)
        self.assertEqual(data, b"VALTORYN-VDR402")
        self.assertGreater(len(data), 4)

    def test_segmented_download_round_trip(self):
        _bus, slave, master = make_pair()
        payload = b"bench-config-01"
        master.write_sdo(co.OD_VENDOR_CONFIG, 0, payload, timeout=0.3)
        self.assertEqual(
            self.slave_object(slave, co.OD_VENDOR_CONFIG), payload
        )
        self.assertEqual(
            master.read_sdo(co.OD_VENDOR_CONFIG, 0, timeout=0.3), payload
        )

    def test_toggle_mismatch_aborts_transfer(self):
        _bus, _slave, master = make_pair()
        master._request(
            co.sdo_upload_request(co.OD_MANUFACTURER_DEVICE_NAME, 0, 2),
            co.OD_MANUFACTURER_DEVICE_NAME,
            0,
            0.3,
        )
        # The first segment uses toggle 0; asking for toggle 1 must abort.
        with self.assertRaises(SdoAbort):
            master._request(
                co.sdo_upload_segment_request(1, 2),
                co.OD_MANUFACTURER_DEVICE_NAME,
                0,
                0.3,
            )

    @staticmethod
    def slave_object(slave: VirtualCiA402Drive, index: int) -> bytes:
        return slave._objects[(index, 0)]


class PhysicalPathTests(unittest.TestCase):
    def test_enable_sequence_is_confirmed_by_statusword(self):
        _bus, _slave, master = make_pair()
        self.assertTrue(master.enable(step_timeout=1.0))
        self.assertEqual(master.state, co.CiA402State.OPERATION_ENABLED)
        self.assertTrue(master.heartbeat_ok)

    def test_velocity_command_moves_the_drive(self):
        _bus, slave, master = make_pair()
        self.assertTrue(master.enable(step_timeout=1.0))
        master.command_velocity(1.0)
        spin(slave, 0.4)
        snapshot = master.snapshot()
        self.assertGreater(snapshot["velocity"], 0.5)
        self.assertGreater(snapshot["position"], 0.0)
        master.command_velocity(0.0)
        spin(slave, 0.5)
        self.assertLess(abs(master.snapshot()["velocity"]), 0.1)

    def test_node_guard_marks_lost_drive(self):
        bus = VirtualCanBus("test")
        slave = VirtualCiA402Drive(
            bus, DriveConfig(node_id=2, name="wheel", heartbeat_period=0.02)
        )
        eds = DriveEds(node_id=2, name="wheel", heartbeat_timeout=0.15)
        master = PhysicalCiA402Drive(bus, eds)
        spin(slave, 0.2)
        self.assertTrue(master.heartbeat_ok)
        self.assertFalse(master.lost)
        # Stop the drive's heartbeat: the node-guard deadline must expire.
        time.sleep(0.25)
        self.assertTrue(master.lost)
        self.assertFalse(master.heartbeat_ok)

    def test_fault_is_reported_from_tpdo2(self):
        _bus, slave, master = make_pair()
        slave.inject_fault(0x7500)
        spin(slave, 0.1)
        snapshot = master.snapshot()
        self.assertTrue(snapshot["fault"])
        self.assertEqual(snapshot["state"], "fault")


class EdsTests(unittest.TestCase):
    def test_defaults_match_the_codec_layout(self):
        eds = DriveEds(node_id=2)
        self.assertEqual(eds.rpdo1_cob_id, co.RPDO1_BASE + 2)
        self.assertEqual(eds.tpdo1_cob_id, co.TPDO1_BASE + 2)
        self.assertEqual(eds.tpdo2_cob_id, co.TPDO2_BASE + 2)
        self.assertEqual(eds.heartbeat_cob_id, co.HEARTBEAT_BASE + 2)
        self.assertEqual(
            eds.encode_rpdo1(co.CW_ENABLE_OPERATION, 1.5),
            co.encode_rpdo1(co.CW_ENABLE_OPERATION, 1500),
        )

    def test_custom_mapping_round_trips(self):
        mapping = (
            PdoEntry("statusword", co.OD_STATUSWORD, 0, 2),
            PdoEntry("velocity", co.OD_VELOCITY_ACTUAL, 0, 4, signed=True, scale=0.01),
        )
        payload = encode_pdo(mapping, {"statusword": 0x0027, "velocity": -12.5})
        values = decode_pdo(mapping, payload)
        self.assertEqual(values["statusword"], 0x0027)
        self.assertAlmostEqual(values["velocity"], -12.5)

    def test_eds_file_loads_both_wheel_nodes(self):
        drives = load_eds_file(EDS_PATH)
        self.assertEqual([d.name for d in drives], ["wheel_left", "wheel_right"])
        self.assertEqual([d.node_id for d in drives], [2, 3])
        self.assertEqual(drives[0].heartbeat_timeout, 0.3)
        self.assertTrue(drives[0].to_dict()["rpdo1"])

    def test_rejects_oversized_mapping(self):
        with self.assertRaises(ValueError):
            DriveEds(
                node_id=2,
                rpdo1=(
                    PdoEntry("a", 0x6040, 0, 4),
                    PdoEntry("b", 0x60FF, 0, 4),
                    PdoEntry("c", 0x6060, 0, 4),
                ),
            )


class DaemonMasterModeTests(unittest.TestCase):
    def test_master_daemon_drives_a_physical_node(self):
        bus = VirtualCanBus("master-test")
        slave = VirtualCiA402Drive(
            bus, DriveConfig(node_id=2, name="wheel_left", max_velocity=16.0)
        )
        daemon = DriveDaemon(
            bus=bus,
            master=True,
            eds=[DriveEds(node_id=2, name="wheel_left", max_velocity=16.0)],
        )
        try:
            reply = daemon._handle(json.dumps({"type": "enable"}).encode())
            self.assertTrue(reply["enabled"])
            self.assertTrue(reply["master"])
            self.assertEqual(
                reply["drives"]["wheel_left"]["state"], "operation_enabled"
            )
            self.assertTrue(reply["drives"]["wheel_left"]["heartbeat_ok"])
            daemon._handle(
                json.dumps(
                    {"type": "command", "commands": {"wheel_left": 1.0}}
                ).encode()
            )
            spin(slave, 0.3)
            snapshot = daemon.snapshot()
            self.assertGreater(snapshot["drives"]["wheel_left"]["velocity"], 0.5)
            daemon._handle(json.dumps({"type": "disable"}).encode())
            self.assertFalse(daemon.snapshot()["enabled"])
        finally:
            daemon.stop()

    def test_virtual_daemon_keeps_slaves(self):
        daemon = DriveDaemon(
            bus_spec="virtual:t", joints=[bench_dummy_joint()]
        )
        try:
            self.assertFalse(daemon.snapshot()["master"])
            self.assertTrue(daemon.snapshot()["drives"]["left"]["heartbeat_ok"])
        finally:
            daemon.stop()


def bench_dummy_joint():
    from valtoryn_drive.daemon import JointSpec

    return JointSpec(name="left", node_id=2, max_velocity=5.0)


class BenchToolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.eds_path = Path(cls.tmp.name) / "bench-eds.yaml"
        # JSON is valid YAML flow style, so this also exercises the loader.
        cls.eds_path.write_text(
            json.dumps(
                {
                    "drives": [
                        {
                            "name": "wheel_left",
                            "node_id": 2,
                            "model": "test-drive",
                            "max_velocity": 16.0,
                            "heartbeat_period": 0.05,
                            "heartbeat_timeout": 0.2,
                        }
                    ]
                }
            ),
            encoding="utf-8",
        )

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_bench(self, eds_path: Path) -> tuple[int, dict]:
        out = Path(self.tmp.name) / "record.json"
        code, record = bench.run(
            load_eds_file(eds_path),
            simulate=True,
            bus_spec="virtual:bench",
            bitrate=500_000,
            out_path=out,
            verbose=False,
        )
        self.assertEqual(json.loads(out.read_text())["schema"], "drive-conformance/1")
        return code, record

    def test_simulated_run_passes_and_is_labelled_e1(self):
        code, record = self.run_bench(self.eds_path)
        self.assertEqual(code, bench.EXIT_PASS, record)
        self.assertEqual(record["result"], "pass")
        self.assertEqual(record["evidence"], "E1")
        self.assertEqual(record["mode"], "simulate")
        checks = {c["name"]: c["status"] for c in record["drives"][0]["checks"]}
        for name in (
            "bus",
            "nmt_enable",
            "rpdo_motion",
            "tpdo_feedback",
            "statusword",
            "heartbeat",
            "pdo_layout",
            "segmented_sdo",
        ):
            self.assertIn(name, checks)
            self.assertEqual(checks[name], "pass", f"{name}: {checks}")

    def test_record_matches_its_schema(self):
        try:
            import jsonschema
        except ImportError:  # pragma: no cover - CI installs it
            self.skipTest("jsonschema not installed")
        _code, record = self.run_bench(self.eds_path)
        schema = json.loads(
            (ROOT / "schemas" / "drive-conformance.schema.json").read_text()
        )
        jsonschema.validate(record, schema)

    def test_guard_timeout_shorter_than_period_fails(self):
        eds_path = Path(self.tmp.name) / "bad-guard.yaml"
        eds_path.write_text(
            "\n".join(
                [
                    "drives:",
                    "  - name: wheel_left",
                    "    node_id: 2",
                    "    model: test-drive",
                    "    max_velocity: 16.0",
                    "    heartbeat_period: 0.2",
                    "    heartbeat_timeout: 0.01",
                ]
            )
            + "\n",
            encoding="utf-8",
        )
        code, record = self.run_bench(eds_path)
        self.assertEqual(code, bench.EXIT_FAILED)
        self.assertEqual(record["result"], "fail")
        checks = {c["name"]: c for c in record["drives"][0]["checks"]}
        self.assertEqual(checks["heartbeat"]["status"], "fail")

    def test_registry_output_is_not_measured_for_simulated_runs(self):
        _code, record = self.run_bench(self.eds_path)
        emitted = bench.emit_parameters(record)
        self.assertNotIn("source: MEASURED", emitted)
        self.assertIn("drive.wheel_left.heartbeat_period", emitted)
        self.assertIn("drive.wheel_left.node_guard_timeout", emitted)

    def test_registry_output_is_measured_for_hardware_runs(self):
        record = {
            "evidence": "E2",
            "drives": [
                {
                    "name": "wheel_left",
                    "node_id": 2,
                    "model": "real-drive",
                    "eds": {"heartbeat_timeout": 0.3},
                    "capabilities": {
                        "segmented_sdo": True,
                        "device_name": "REAL-DRIVE-1",
                    },
                    "measured": {"heartbeat_period_s": 0.1},
                    "result": "pass",
                }
            ],
        }
        emitted = bench.emit_parameters(record)
        self.assertIn("source: MEASURED", emitted)
        self.assertIn("drive.wheel_left.pdo_layout_verified", emitted)
        self.assertIn("value: true", emitted)


if __name__ == "__main__":
    unittest.main()
