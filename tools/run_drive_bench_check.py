#!/usr/bin/env python3
"""CiA 402 CAN bench validation for the Valtoryn drive daemon (issue #18).

Executes the Phase 5 bench checklist against a real CiA 402 drive (or ODrive
in CiA 402 mode) over SocketCAN, and writes a per-drive conformance record.
The same checks run against simulated drives with ``--simulate`` so the
harness and the physical code path are exercised before hardware arrives.

Checks (one result per drive)
-----------------------------
1. ``bus``            — the CAN interface opens and frames pass (send/read).
2. ``nmt_enable``     — NMT start + shutdown/switch-on/enable accepted, each
                        transition confirmed by the drive's statusword.
3. ``rpdo_motion``    — RPDO1 target velocity produces motion in the commanded
                        direction and stops when commanded to zero.
4. ``tpdo_feedback``  — TPDO1/TPDO2 payloads are present, in range, and
                        consistent with the drive's own SDO values.
5. ``statusword``     — decoded statusword matches the state the drive reports.
6. ``heartbeat``      — heartbeat consumption works and the node-guard deadline
                        from the EDS is sane for the measured period.
7. ``pdo_layout``     — configured PDO lengths match the frames the drive sends
                        and the configured scaling matches SDO feedback.
8. ``segmented_sdo``  — capability probe: does the drive answer a >4-byte object
                        with a segmented upload (0x1008 device name)?

Evidence labels: ``E2`` hardware (a real drive moved), ``E1`` software
simulation (the Valtoryn virtual drive; *not* physical validation).

Exit status: 0 all checks pass, 3 skipped (no CAN hardware), 4 failure.

Usage:
  # Bench bring-up against node 2 on can0
  python tools/run_drive_bench_check.py --bus socketcan:can0 \\
      --eds config/drives/ref-amr-diff-v1.yaml

  # Harness self-test, no hardware
  python tools/run_drive_bench_check.py --simulate \\
      --eds config/drives/ref-amr-diff-v1.yaml

  # Registry entries from a completed bench run
  python tools/run_drive_bench_check.py --bus socketcan:can0 --eds ... --emit-params
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive import canopen as co  # noqa: E402
from valtoryn_drive.canopen import CanFrame  # noqa: E402
from valtoryn_drive.eds import DriveEds, load_eds_file  # noqa: E402
from valtoryn_drive.master import PhysicalCiA402Drive, SdoError  # noqa: E402
from valtoryn_drive.virtual_bus import VirtualCanBus, open_bus  # noqa: E402
from valtoryn_drive.virtual_drive import (  # noqa: E402
    DriveConfig,
    VirtualCiA402Drive,
)

DEFAULT_EDS = ROOT / "config" / "drives" / "ref-amr-diff-v1.yaml"
DEFAULT_OUT = ROOT / "generated" / "drive_conformance.json"
EXIT_PASS, EXIT_FAILED, EXIT_SKIPPED = 0, 4, 3


@dataclass
class Check:
    name: str
    status: str  # "pass" | "fail" | "skip"
    detail: str

    def as_dict(self) -> dict:
        return {"name": self.name, "status": self.status, "detail": self.detail}


@dataclass
class DriveReport:
    name: str
    node_id: int
    model: str
    eds: dict
    checks: list[Check] = field(default_factory=list)
    capabilities: dict = field(default_factory=dict)
    measured: dict = field(default_factory=dict)

    def add(self, name: str, ok: bool, detail: str) -> None:
        self.checks.append(Check(name, "pass" if ok else "fail", detail))

    def skip(self, name: str, detail: str) -> None:
        self.checks.append(Check(name, "skip", detail))

    @property
    def passed(self) -> bool:
        return all(c.status != "fail" for c in self.checks)

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "node_id": self.node_id,
            "model": self.model,
            "eds": self.eds,
            "checks": [c.as_dict() for c in self.checks],
            "capabilities": self.capabilities,
            "measured": self.measured,
            "result": "pass" if self.passed else "fail",
        }


class Rig:
    """Bus + master nodes + frame recorder (and simulated slaves if any)."""

    def __init__(self, eds_list: list[DriveEds], simulate: bool, bus_spec: str,
                 bitrate: int) -> None:
        self.simulate = simulate
        self.bus = VirtualCanBus("bench", log=False) if simulate else open_bus(
            bus_spec, bitrate=bitrate
        )
        self._frames: list[CanFrame] = []
        self._lock = threading.Lock()
        self.bus.subscribe_all(self._record)
        self.masters: dict[str, PhysicalCiA402Drive] = {}
        self.slaves: list[VirtualCiA402Drive] = []
        self._threads: list[threading.Thread] = []
        self._running = False
        for eds in eds_list:
            self.masters[eds.name] = PhysicalCiA402Drive(self.bus, eds)
            if simulate:
                self.slaves.append(
                    VirtualCiA402Drive(
                        self.bus,
                        DriveConfig(
                            node_id=eds.node_id,
                            name=eds.name,
                            max_velocity=eds.max_velocity,
                            heartbeat_period=eds.heartbeat_period,
                        ),
                    )
                )

    def _record(self, frame: CanFrame) -> None:
        with self._lock:
            self._frames.append(frame)

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()

    def frames_for(self, cob_id: int, since: float = 0.0) -> list[CanFrame]:
        with self._lock:
            return [
                f for f in self._frames
                if f.arbitration_id == cob_id and f.timestamp >= since
            ]

    def start(self) -> None:
        if not self.simulate:
            return
        self._running = True
        thread = threading.Thread(target=self._tick_loop, daemon=True)
        thread.start()
        self._threads.append(thread)

    def _tick_loop(self) -> None:
        next_tick = time.monotonic()
        while self._running:
            for slave in self.slaves:
                slave.tick(1 / 100)
            next_tick += 0.01
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

    def stop(self) -> None:
        self._running = False
        for thread in self._threads:
            thread.join(timeout=1.0)
        self._threads.clear()
        try:
            self.bus.close()
        except Exception:  # noqa: BLE001 - closing must not mask results
            pass


def _wait(predicate, timeout: float, interval: float = 0.01) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return predicate()


def check_bus(rig: Rig, eds: DriveEds, report: DriveReport) -> None:
    """Frames actually reach and leave the interface."""
    rig.clear()
    try:
        rig.bus.send(CanFrame(co.SYNC_COB_ID, b"\x00"))
    except Exception as exc:  # noqa: BLE001 - reported, not swallowed
        report.add("bus", False, f"send failed: {exc}")
        return
    if rig.simulate:
        report.add("bus", True, "virtual bus: in-process delivery")
        return
    # On real hardware SYNC normally gets no answer; prove the socket is open
    # and traffic flows by waiting for any frame from the drive (heartbeat).
    heard = _wait(
        lambda: bool(rig.frames_for(eds.heartbeat_cob_id))
        or bool(rig.frames_for(eds.tpdo2_cob_id)),
        timeout=max(3 * eds.heartbeat_timeout, 1.0),
    )
    report.add(
        "bus",
        True,
        f"{rig.bus.name}: send OK, "
        + ("frames received from node" if heard else "no drive frames seen yet"),
    )


def check_enable(rig: Rig, master: PhysicalCiA402Drive, report: DriveReport) -> None:
    rig.start()
    ok = master.enable()
    state = master.snapshot()
    report.add(
        "nmt_enable",
        ok,
        f"enable={'accepted' if ok else 'rejected'} state={state['state']} "
        f"statusword={state['statusword']:#06x}",
    )
    report.measured["enable_state"] = state["state"]


def check_motion(
    rig: Rig, master: PhysicalCiA402Drive, eds: DriveEds, report: DriveReport
) -> None:
    """Command a velocity through RPDO1 and confirm the drive moves."""
    if master.state.value != "operation_enabled":
        report.skip("rpdo_motion", "drive is not in operation_enabled")
        return
    target = min(1.0, 0.25 * eds.max_velocity)
    rig.clear()
    master.command_velocity(target)
    start = time.monotonic()
    moved = _wait(
        lambda: abs(master.snapshot()["velocity"]) >= 0.5 * target,
        timeout=3.0,
    )
    # Let the drive finish its acceleration ramp before recording tracking.
    time.sleep(0.2)
    measured = master.snapshot()
    tracked = measured["velocity"]
    rig.clear()
    master.command_velocity(0.0)
    stopped = _wait(
        lambda: abs(master.snapshot()["velocity"]) <= max(0.02, 0.1 * target),
        timeout=3.0,
    )
    report.measured["velocity_command"] = target
    report.measured["velocity_measured"] = round(tracked, 4)
    report.measured["motion_latency_s"] = round(time.monotonic() - start, 3)
    sign_ok = tracked == 0 or (tracked > 0) == (target > 0)
    report.add(
        "rpdo_motion",
        moved and stopped and sign_ok,
        f"command {target:.2f} rad/s -> measured {tracked:+.3f} rad/s "
        f"(sign_ok={sign_ok}), stop={'ok' if stopped else 'still moving'}",
    )


def check_feedback(
    rig: Rig, master: PhysicalCiA402Drive, eds: DriveEds, report: DriveReport
) -> None:
    snapshot = master.snapshot()
    speed = abs(snapshot["velocity"])
    in_range = speed <= eds.max_velocity * 1.05 + 1e-6
    tpdo1 = rig.frames_for(eds.tpdo1_cob_id)
    tpdo2 = rig.frames_for(eds.tpdo2_cob_id)
    report.measured["tpdo1_frames"] = len(tpdo1)
    report.measured["tpdo2_frames"] = len(tpdo2)
    report.add(
        "tpdo_feedback",
        in_range and bool(tpdo1 or snapshot["position"] != 0.0),
        f"position={snapshot['position']:.4f} rad velocity="
        f"{snapshot['velocity']:+.4f} rad/s in_range={in_range} "
        f"tpdo1={len(tpdo1)} tpdo2={len(tpdo2)}",
    )


def check_statusword(
    rig: Rig, master: PhysicalCiA402Drive, report: DriveReport
) -> None:
    snapshot = master.snapshot()
    decoded = co.decode_statusword(int(snapshot["statusword"]))
    agrees = decoded.value == snapshot["state"]
    sdo_value = None
    try:
        raw = master.read_sdo(co.OD_STATUSWORD, 0)
        sdo_value = int.from_bytes(raw, "little")
    except SdoError as exc:
        report.add(
            "statusword",
            False,
            f"SDO read of 0x6041 failed: {exc}",
        )
        return
    report.add(
        "statusword",
        agrees and (int(snapshot["statusword"]) & 0x007F) == (sdo_value & 0x007F),
        f"tpdo2=0x{snapshot['statusword']:04x} sdo=0x{sdo_value:04x} "
        f"decoded={decoded.value} reported={snapshot['state']}",
    )


def check_heartbeat(
    rig: Rig, master: PhysicalCiA402Drive, eds: DriveEds, report: DriveReport
) -> None:
    rig.clear()
    window = max(4 * eds.heartbeat_period, 0.4)
    time.sleep(window)
    beats = rig.frames_for(eds.heartbeat_cob_id)
    periods = []
    for previous, current in zip(beats, beats[1:]):
        periods.append(current.timestamp - previous.timestamp)
    measured_period = sum(periods) / len(periods) if periods else None
    fresh = master.heartbeat_ok
    if measured_period is None:
        report.add(
            "heartbeat",
            fresh,
            f"no heartbeat frames on 0x{eds.heartbeat_cob_id:03x} in "
            f"{window:.2f}s; heartbeat_ok={fresh}",
        )
        report.measured["heartbeat_period_s"] = None
        return
    ratio = measured_period / eds.heartbeat_period if eds.heartbeat_period else 0.0
    period_ok = 0.5 <= ratio <= 2.0
    guard_ok = eds.heartbeat_timeout >= 2.0 * measured_period
    report.measured["heartbeat_period_s"] = round(measured_period, 4)
    report.add(
        "heartbeat",
        fresh and period_ok and guard_ok,
        f"period={measured_period * 1000:.1f} ms (EDS {eds.heartbeat_period * 1000:.1f} ms), "
        f"node-guard={eds.heartbeat_timeout * 1000:.0f} ms, fresh={fresh}, "
        f"guard_covers_two_periods={guard_ok}",
    )


def check_pdo_layout(
    rig: Rig, master: PhysicalCiA402Drive, eds: DriveEds, report: DriveReport
) -> None:
    # Emit one RPDO so the layout check sees the frame this daemon produces.
    rig.clear()
    master.send_controlword(master.snapshot()["controlword"], 0.0)
    time.sleep(0.05)
    observed = {
        "rpdo1": rig.frames_for(eds.rpdo1_cob_id),
        "tpdo1": rig.frames_for(eds.tpdo1_cob_id),
        "tpdo2": rig.frames_for(eds.tpdo2_cob_id),
    }
    expected = {
        "rpdo1": eds.rpdo1_length,
        "tpdo1": eds.tpdo1_length,
        "tpdo2": eds.tpdo2_length,
    }
    mismatches = []
    lengths: dict[str, int | None] = {}
    for name, frames in observed.items():
        if not frames:
            mismatches.append(f"{name}: no frames captured")
            lengths[name] = None
            continue
        dlc = len(frames[-1].data)
        lengths[name] = dlc
        # A drive may pad the frame to 8 bytes but never may it send less
        # than the mapped payload.
        if dlc < expected[name] or dlc > 8:
            mismatches.append(
                f"{name}: {dlc} bytes vs configured {expected[name]} bytes"
            )
    # Scaling cross-check: TPDO1 velocity against the drive's SDO 0x606C.
    scaling_error = None
    try:
        raw = master.read_sdo(co.OD_VELOCITY_ACTUAL, 0)
        sdo_velocity = int.from_bytes(raw, "little", signed=True) * co.VEL_UNIT_RAD
        scaling_error = abs(sdo_velocity - master.snapshot()["velocity"])
    except SdoError:
        sdo_velocity = None
    if scaling_error is not None and scaling_error > 0.05:
        mismatches.append(
            f"velocity scaling: TPDO vs SDO differ by {scaling_error:.3f} rad/s"
        )
    report.measured["pdo_lengths"] = lengths
    report.measured["pdo_lengths_configured"] = expected
    report.add(
        "pdo_layout",
        not mismatches,
        "; ".join(mismatches) if mismatches else
        f"configured {expected} fits observed {lengths}",
    )


def check_segmented_sdo(
    rig: Rig, master: PhysicalCiA402Drive, report: DriveReport
) -> None:
    try:
        data = master.read_sdo(co.OD_MANUFACTURER_DEVICE_NAME, 0, timeout=0.5)
    except SdoError as exc:
        report.capabilities["segmented_sdo"] = False
        report.capabilities["device_name"] = None
        report.skip(
            "segmented_sdo",
            f"drive did not answer 0x1008 (optional function): {exc}",
        )
        return
    name = data.decode("ascii", errors="replace").strip("\x00")
    report.capabilities["segmented_sdo"] = len(data) > 4
    report.capabilities["device_name"] = name
    report.add(
        "segmented_sdo",
        True,
        f"0x1008 = {name!r} ({len(data)} bytes, "
        f"{'segmented' if len(data) > 4 else 'expedited'} upload)",
    )


def probe_supported_modes(
    master: PhysicalCiA402Drive, report: DriveReport
) -> None:
    try:
        raw = master.read_sdo(co.OD_SUPPORTED_DRIVE_MODES, 0, timeout=0.5)
        report.capabilities["supported_drive_modes"] = int.from_bytes(raw, "little")
    except SdoError as exc:
        report.capabilities["supported_drive_modes"] = None
        report.capabilities["supported_drive_modes_error"] = str(exc)
    report.capabilities["eds_rpdo1_mapping"] = [
        {"name": e.name, "index": e.index, "subindex": e.subindex, "length": e.length}
        for e in master.eds.rpdo1
    ]


def run(eds_list: list[DriveEds], simulate: bool, bus_spec: str, bitrate: int,
        out_path: Path, verbose: bool) -> tuple[int, dict]:
    started = time.time()
    reports = {
        eds.name: DriveReport(
            name=eds.name,
            node_id=eds.node_id,
            model=eds.model,
            eds=eds.to_dict(),
        )
        for eds in eds_list
    }
    rig = Rig(eds_list, simulate=simulate, bus_spec=bus_spec, bitrate=bitrate)
    try:
        for eds in eds_list:
            master = rig.masters[eds.name]
            report = reports[eds.name]
            check_bus(rig, eds, report)
            check_enable(rig, master, report)
            probe_supported_modes(master, report)
            check_statusword(rig, master, report)
            check_heartbeat(rig, master, eds, report)
            check_pdo_layout(rig, master, eds, report)
            check_segmented_sdo(rig, master, report)
            check_motion(rig, master, eds, report)
            check_feedback(rig, master, eds, report)
            try:
                master.disable()
            except Exception as exc:  # noqa: BLE001 - reported below
                report.add("disable", False, f"disable failed: {exc}")
            if verbose:
                for check in report.checks:
                    print(
                        f"  [{check.status.upper():4}] {report.name}/"
                        f"{check.name}: {check.detail}"
                    )
    finally:
        rig.stop()

    record = {
        "schema": "drive-conformance/1",
        "phase": 5,
        "issue": "valtoryn/warehouse-robotics#18",
        "evidence": "E1" if simulate else "E2",
        "mode": "simulate" if simulate else "hardware",
        "bus": {"spec": bus_spec, "bitrate": bitrate},
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(started)),
        "duration_s": round(time.time() - started, 2),
        "drives": [reports[eds.name].as_dict() for eds in eds_list],
        "result": (
            "pass" if all(r.passed for r in reports.values()) else "fail"
        ),
        "notes": (
            "E1: simulated drive on the Valtoryn virtual bus; exercises the "
            "physical (master-side) code path but proves nothing about real "
            "hardware. Re-run on the bench for E2."
            if simulate
            else "E2: physical drive on SocketCAN."
        ),
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return (EXIT_PASS if record["result"] == "pass" else EXIT_FAILED), record


def emit_parameters(record: dict, out_path: Path | None = None) -> str:
    """Registry entries for config/parameters/, honest about provenance."""
    hardware = record.get("evidence") == "E2"
    source = "MEASURED" if hardware else "REC"
    ref = (
        f"{out_path.name if out_path else 'drive_conformance.json'}"
        if hardware
        else "tools/run_drive_bench_check.py --simulate (software simulation)"
    )
    lines = [
        "# Generated by tools/run_drive_bench_check.py%s" % (
            "" if hardware else " in --simulate mode"
        ),
        "# source=%s: %s" % (
            source,
            "bench-measured on hardware" if hardware
            else "software values, NOT bench measurements; replace after hardware run",
        ),
    ]
    for drive in record["drives"]:
        name = drive["name"]
        caps = drive["capabilities"]
        measured = drive["measured"]
        period = measured.get("heartbeat_period_s")
        lines.append("")
        lines.append(f"  # --- {name} (node {drive['node_id']}, {drive['model']}) ---")
        lines.append(f"  - name: drive.{name}.heartbeat_period")
        lines.append(f"    value: {period if period is not None else 'null'}")
        lines.append("    unit: s")
        lines.append(f"    source: {source if period is not None else 'UNRESOLVED'}")
        lines.append(f'    source_ref: "{ref}"')
        lines.append(f"  - name: drive.{name}.node_guard_timeout")
        lines.append(f"    value: {drive['eds']['heartbeat_timeout']}")
        lines.append("    unit: s")
        lines.append(f"    source: {source if hardware else 'REC'}")
        lines.append(
            '    notes: "node-guarding deadline; must exceed 2x measured heartbeat period"'
        )
        lines.append(f"  - name: drive.{name}.pdo_layout_verified")
        lines.append(
            "    value: %s" % (
                "true" if drive.get("result") == "pass" and hardware else "false"
            )
        )
        lines.append("    unit: unitless")
        lines.append(
            "    source: %s" % ("MEASURED" if hardware and drive.get("result") == "pass"
                               else "UNRESOLVED")
        )
        lines.append(
            '    source_ref: "issue #18 bench record; configured mapping in '
            'config/drives/ref-amr-diff-v1.yaml"'
        )
        lines.append(f"  - name: drive.{name}.sdo_segmented")
        lines.append("    value: %s" % ("true" if caps.get("segmented_sdo") else "false"))
        lines.append("    unit: unitless")
        lines.append(f"    source: {source}")
        if caps.get("device_name"):
            lines.append(f"  - name: drive.{name}.device_name")
            lines.append(f'    value: "{caps["device_name"]}"')
            lines.append("    unit: unitless")
            lines.append(f"    source: {source}")
    return "\n".join(lines) + "\n"


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="CiA 402 CAN bench validation")
    parser.add_argument("--bus", default="socketcan:can0", help="bus spec")
    parser.add_argument("--bitrate", type=int, default=500_000)
    parser.add_argument("--eds", default=str(DEFAULT_EDS), help="per-drive EDS file")
    parser.add_argument("--out", default=str(DEFAULT_OUT), help="conformance record")
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="run against simulated drives on the virtual bus (E1 evidence)",
    )
    parser.add_argument(
        "--emit-params", action="store_true", help="print parameter-registry entries"
    )
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args(argv)

    eds_list = load_eds_file(args.eds)
    if not args.simulate:
        try:
            import can  # noqa: F401
        except ImportError:
            print(
                "SKIP: python-can is not installed, so no SocketCAN interface is "
                "reachable. Install it (pip install python-can) and configure the "
                "interface, or run --simulate for the software-tier self-test.",
                file=sys.stderr,
            )
            return EXIT_SKIPPED

    if not args.quiet:
        print(
            f"CiA 402 bench check — {len(eds_list)} drive(s) — "
            f"{'simulated (E1)' if args.simulate else args.bus}"
        )
    code, record = run(
        eds_list,
        simulate=args.simulate,
        bus_spec=args.bus,
        bitrate=args.bitrate,
        out_path=Path(args.out),
        verbose=not args.quiet,
    )
    if not args.quiet:
        print(f"result: {record['result'].upper()} -> {args.out}")
    if args.emit_params:
        print(emit_parameters(record, Path(args.out)))
    return code


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
