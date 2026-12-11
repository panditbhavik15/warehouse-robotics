"""Valtoryn drive daemon: owns the CAN bus and serves joint I/O.

The daemon is the single owner of the CAN bus on a robot (ADR-014). It
serves one node per actuated joint: on the virtual bus (HIL/sim) it hosts
the simulated slave :class:`VirtualCiA402Drive`; on a real bus it is the
master of the physical drive through :class:`PhysicalCiA402Drive` (SDO
client, PDO producer/consumer, heartbeat + node guard). Both expose the
same snapshot, so the ros2_control hardware component cannot tell them
apart. Per-drive PDO layout, scaling and liveness deadlines come from
:class:`~valtoryn_drive.eds.DriveEds`.

The master path is implemented and exercised on the virtual bus (E1). It
has not been run against a physical drive yet; see
docs/engineering/CAN_BENCH_VALIDATION.md for the bench procedure and the
checks that only a real drive can produce.

Endpoint protocol (one JSON object per line, TCP):

- ``{"type": "command", "commands": {"<joint>": <rad/s>, ...}}``
  Sends each joint's target velocity (RPDO1 controlword is managed by
  the daemon's enable sequence) and replies with a state snapshot.
- ``{"type": "enable"}`` / ``{"type": "disable"}``
  Runs the CiA 402 shutdown -> switch-on -> enable-operation sequence
  (or quick-stop/disable) on every drive; replies with a snapshot.
- ``{"type": "state"}``
  Replies with a snapshot and no bus traffic.
- ``{"type": "heartbeat"}``
  Liveness probe; replies ``{"type": "heartbeat", "t": <monotonic>}``.
- ``{"type": "fault", "joint": "<joint>", "code": <int>}``
  Injects a fault on a virtual drive (HIL fault scenarios only; rejected
  on socketcan buses).

Every reply except heartbeat is::

    {"type": "state", "t": <monotonic>,
     "drives": {"<joint>": {position, velocity, target_velocity, state,
                            statusword, error_code, mode, fault}}}
"""
from __future__ import annotations

import ipaddress
import json
import math
import socket
import threading
import time
from dataclasses import dataclass

from . import canopen as co
from .canopen import CanFrame, CiA402State
from .eds import DriveEds
from .master import PhysicalCiA402Drive
from .virtual_bus import VirtualCanBus, open_bus
from .virtual_drive import DriveConfig, VirtualCiA402Drive


@dataclass
class JointSpec:
    """One actuated joint = one CAN node on the bus."""

    name: str
    node_id: int
    max_velocity: float = 10.0
    velocity_tau: float = 0.05
    encoder_resolution: float = 0.0
    velocity_noise: float = 0.0


def _is_loopback(host: str) -> bool:
    if host in ("localhost", ""):
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


class DriveDaemon:
    """Owns the bus, drives the joint nodes, serves the TCP endpoint.

    The endpoint is **unauthenticated**: anyone who can connect can enable the
    drives and command velocities. It therefore binds to loopback unless
    ``allow_remote`` is passed explicitly, and bounds what a client can cost
    (line length, concurrent clients, idle time)."""

    # Limits on a single client; override on the instance before serving.
    max_line_bytes = 64 * 1024
    max_clients = 8
    client_idle_timeout = 30.0

    def __init__(
        self,
        bus_spec: str = "virtual",
        joints: list[JointSpec] | None = None,
        control_period: float = 0.01,
        bitrate: int = 500_000,
        eds: list[DriveEds] | None = None,
        bus=None,
        master: bool | None = None,
        command_timeout: float | None = 0.5,
        allow_physical_bus: bool = False,
        allow_placeholder_eds: bool = False,
    ) -> None:
        self.bus = bus if bus is not None else open_bus(bus_spec, bitrate=bitrate)
        self.control_period = control_period
        if not isinstance(self.bus, VirtualCanBus) and not allow_physical_bus:
            # The physical master path has never run against real hardware.
            self.bus.close()
            raise ValueError(
                "refusing a non-virtual CAN bus: the physical CiA 402 master is "
                "unvalidated on hardware; pass allow_physical_bus=True "
                "(--allow-unvalidated-physical-bus) for supervised bench use"
            )
        # Command watchdog: if non-zero velocity targets are active and no
        # ``command`` arrives within this many seconds (the ROS client died,
        # hung, or the link stalled), targets are forced to zero. None/0
        # disables it (bench use only).
        self.command_timeout = command_timeout if command_timeout else None
        self._last_command_at: float | None = None
        self._motion_commanded = False
        self._watchdog_trips = 0
        self._eds = {e.name: e for e in (eds or [])}
        # A virtual bus hosts simulated slaves; any real transport means the
        # daemon is the CiA 402 master of drives it does not simulate.
        self._master = (
            not isinstance(self.bus, VirtualCanBus) if master is None else master
        )
        self._joints: dict[str, VirtualCiA402Drive | PhysicalCiA402Drive] = {}
        self._by_node: dict[int, VirtualCiA402Drive | PhysicalCiA402Drive] = {}
        specs = list(joints or [])
        if not specs and eds:
            specs = [
                JointSpec(name=e.name, node_id=e.node_id, max_velocity=e.max_velocity)
                for e in eds
            ]
        if self._master and not isinstance(self.bus, VirtualCanBus) and not allow_placeholder_eds:
            # PDO layout, scaling and node-guard deadlines come from the real
            # drive's EDS; a placeholder mapping on a physical bus can mis-scale
            # velocity or never detect a lost drive.
            placeholders = [
                spec.name
                for spec in specs
                if (self._eds.get(spec.name) is None)
                or self._eds[spec.name].model == "unconfigured"
            ]
            if placeholders:
                self.bus.close()
                raise ValueError(
                    "refusing a physical bus with placeholder drive EDS mapping for "
                    f"{', '.join(placeholders)}: fill config/drives/*.yaml from the "
                    "delivered drive's EDS (set its model), or pass "
                    "allow_placeholder_eds=True (--allow-placeholder-eds) for a "
                    "supervised bring-up that only reads the bus"
                )
        for spec in specs:
            if self._master:
                drive = PhysicalCiA402Drive(
                    self.bus,
                    self._eds.get(spec.name)
                    or DriveEds(
                        node_id=spec.node_id,
                        name=spec.name,
                        max_velocity=spec.max_velocity,
                    ),
                    control_period=self.control_period,
                )
            else:
                drive = VirtualCiA402Drive(
                    self.bus,
                    DriveConfig(
                        node_id=spec.node_id,
                        name=spec.name,
                        max_velocity=spec.max_velocity,
                        velocity_tau=spec.velocity_tau,
                        encoder_resolution=spec.encoder_resolution,
                        velocity_noise=spec.velocity_noise,
                    ),
                )
            self._joints[spec.name] = drive
            self._by_node[spec.node_id] = drive
        self._enabled = False
        self._control_fault: str | None = None
        self._running = False
        self._control_thread: threading.Thread | None = None
        self._listener: socket.socket | None = None
        self._clients: list[socket.socket] = []
        self._lock = threading.Lock()
        # Serialises enable/disable sequences; ``_sequencing`` makes commands
        # that arrive mid-sequence fail instead of racing the drive state.
        self._sequence_lock = threading.Lock()
        self._sequencing = False
        self._start_monotonic = time.monotonic()
        self._clients_lock = threading.Lock()

    # -- lifecycle ------------------------------------------------------------
    def start_control_loop(self) -> None:
        """Start the cyclic drive update (PDO/heartbeat emission)."""
        if self._control_thread is not None:
            return
        self._running = True
        self._control_thread = threading.Thread(
            target=self._control_loop, name="drive-control", daemon=True
        )
        self._control_thread.start()

    def stop(self) -> None:
        self._running = False
        if self._control_thread is not None:
            self._control_thread.join(timeout=2.0)
        with self._clients_lock:
            sockets = list(self._clients)
        for sock in sockets:
            self._close_client(sock)
        if self._listener is not None:
            self._listener.close()
            self._listener = None
        self.bus.close()

    def _control_loop(self) -> None:
        next_tick = time.monotonic()
        while self._running:
            try:
                for drive in self._joints.values():
                    drive.tick(self.control_period)
            except Exception as exc:  # noqa: BLE001 - latch any failure
                self._latch_control_fault(exc)
            self._check_command_watchdog()
            next_tick += self.control_period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

    def _zero_targets(self) -> None:
        """Force every joint's velocity target to zero (controlled stop)."""
        with self._lock:
            self._motion_commanded = False
            for drive in self._joints.values():
                try:
                    if not isinstance(drive, PhysicalCiA402Drive):
                        drive.set_target_velocity(0.0)
                    if self._enabled and drive.state == CiA402State.OPERATION_ENABLED:
                        self._send_rpdo(drive, co.CW_ENABLE_OPERATION, 0.0)
                except Exception:  # noqa: BLE001 - keep zeroing the others
                    pass

    def _check_command_watchdog(self) -> None:
        if (
            self.command_timeout is None
            or not self._motion_commanded
            or self._last_command_at is None
        ):
            return
        if time.monotonic() - self._last_command_at > self.command_timeout:
            self._watchdog_trips += 1
            self._zero_targets()

    def _latch_control_fault(self, exc: BaseException) -> None:
        """Fail closed after a control-loop exception.

        The fault is latched (it is reported in every snapshot and refuses new
        commands/enable until the daemon is restarted) and the drives are
        asked to disable on a best-effort basis. The loop thread keeps running
        so the failure is observable instead of silently ending the thread."""
        first = self._control_fault is None
        self._control_fault = f"{type(exc).__name__}: {exc}"
        self._enabled = False
        if not first:
            return
        for drive in self._joints.values():
            try:
                if isinstance(drive, PhysicalCiA402Drive):
                    drive.disable()
                else:
                    drive.set_target_velocity(0.0)
                    self._send_rpdo(drive, co.CW_QUICK_STOP, 0)
            except Exception:  # noqa: BLE001 - best effort while already faulted
                pass

    # -- CiA 402 sequencing ------------------------------------------------------
    def _enable_all(self) -> None:
        """NMT start + shutdown/switch-on/enable per drive, one RPDO each.

        On a physical bus each transition waits for the drive's statusword
        (CiA 402 requires it); on the virtual bus the simulated slaves accept
        the sequence immediately. Velocity targets are zeroed first, so a
        setpoint left over from before the enable can never start motion the
        moment the drive reaches OPERATION_ENABLED."""
        with self._sequence_lock:
            self._sequencing = True
            try:
                if self._control_fault is not None:
                    raise ValueError(
                        f"control loop fault latched: {self._control_fault}"
                    )
                self._zero_targets()
                self.bus.send(CanFrame(co.NMT_COB_ID, bytes([co.NMT_START, 0x00])))
                if self._master:
                    results = [
                        drive.enable()
                        for drive in self._joints.values()
                        if isinstance(drive, PhysicalCiA402Drive)
                    ]
                    self._enabled = bool(results) and all(results)
                    return
                for drive in self._joints.values():
                    self._send_rpdo(drive, co.CW_SHUTDOWN, 0)
                    self._send_rpdo(drive, co.CW_SWITCH_ON, 0)
                    self._send_rpdo(drive, co.CW_ENABLE_OPERATION, 0)
                self._enabled = True
            finally:
                self._sequencing = False

    def _disable_all(self) -> None:
        with self._sequence_lock:
            self._sequencing = True
            try:
                self._zero_targets()
                if self._master:
                    for drive in self._joints.values():
                        if isinstance(drive, PhysicalCiA402Drive):
                            drive.disable()
                    self._enabled = False
                    return
                for drive in self._joints.values():
                    self._send_rpdo(drive, co.CW_QUICK_STOP, 0)
                    self._send_rpdo(drive, co.CW_DISABLE_VOLTAGE, 0)
                self.bus.send(CanFrame(co.NMT_COB_ID, bytes([co.NMT_STOP, 0x00])))
                self._enabled = False
            finally:
                self._sequencing = False

    def _send_rpdo(
        self, drive: VirtualCiA402Drive | PhysicalCiA402Drive, cw: int, vel: float
    ) -> None:
        if isinstance(drive, PhysicalCiA402Drive):
            drive.send_controlword(cw, vel)
            return
        vel_mrad = int(round(vel / co.VEL_UNIT_RAD))
        self.bus.send(
            CanFrame(
                co.RPDO1_BASE + drive.node_id,
                co.encode_rpdo1(cw, vel_mrad),
            )
        )

    # -- command application -----------------------------------------------------
    def apply_command(self, commands: dict[str, float]) -> None:
        """Validate the whole batch before applying any joint targets."""
        if not isinstance(commands, dict):
            raise ValueError("'commands' must be a JSON object")
        if self._control_fault is not None:
            raise ValueError(f"control loop fault latched: {self._control_fault}")
        if self._sequencing:
            raise ValueError("enable/disable sequence in progress; retry the command")

        prepared: list[tuple[str, float, VirtualCiA402Drive]] = []
        with self._lock:
            # Validate every joint/value before mutating any drive. In
            # particular, NaN must not pass through min/max clamping and
            # become a full-scale positive command.
            for name, raw_velocity in commands.items():
                if not isinstance(name, str):
                    raise ValueError("joint names must be strings")
                drive = self._joints.get(name)
                if drive is None:
                    raise KeyError(f"unknown joint '{name}'")
                if isinstance(raw_velocity, bool) or not isinstance(raw_velocity, (int, float)):
                    raise ValueError(f"velocity for '{name}' must be a finite JSON number")
                try:
                    velocity = float(raw_velocity)
                except (TypeError, ValueError, OverflowError) as exc:
                    raise ValueError(
                        f"velocity for '{name}' must be a finite JSON number"
                    ) from exc
                if not math.isfinite(velocity):
                    raise ValueError(f"velocity for '{name}' must be finite")
                prepared.append((name, velocity, drive))

            self._last_command_at = time.monotonic()
            self._motion_commanded = any(v != 0.0 for _n, v, _d in prepared)
            for _name, velocity, drive in prepared:
                if isinstance(drive, PhysicalCiA402Drive):
                    # The drive holds the setpoint; RPDO1 is pushed below.
                    continue
                drive.set_target_velocity(velocity)

            if self._enabled:
                # Push an enable-state RPDO carrying the new setpoints so
                # the drives see fresh commands immediately.
                for _name, velocity, drive in prepared:
                    if drive.state == CiA402State.OPERATION_ENABLED:
                        self._send_rpdo(drive, co.CW_ENABLE_OPERATION, velocity)

    # -- state snapshot -----------------------------------------------------------
    def snapshot(self) -> dict:
        drives = {}
        for name, drive in self._joints.items():
            state = drive.snapshot()
            # Interface parity: virtual drives are always "alive" because the
            # daemon hosts them; physical drives report the node-guard verdict.
            state.setdefault("heartbeat_ok", True)
            drives[name] = state
        return {
            "type": "state",
            "t": time.monotonic() - self._start_monotonic,
            "enabled": self._enabled,
            "control_fault": self._control_fault,
            "watchdog_trips": self._watchdog_trips,
            "master": self._master,
            "drives": drives,
        }

    # -- TCP endpoint ---------------------------------------------------------------
    def serve_forever(
        self, host: str = "127.0.0.1", port: int = 7700, allow_remote: bool = False
    ) -> None:
        """Blocking TCP server; run in a thread for tests."""
        if not allow_remote and not _is_loopback(host):
            raise ValueError(
                f"refusing to listen on non-loopback address {host!r}: the "
                "endpoint is unauthenticated (pass allow_remote=True / "
                "--allow-remote only on an isolated network)"
            )
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen(4)
        self._listener.settimeout(0.5)
        while self._listener is not None:
            try:
                conn, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self._clients_lock:
                too_many = len(self._clients) >= self.max_clients
                if not too_many:
                    self._clients.append(conn)
            if too_many:
                try:
                    conn.sendall(b'{"type": "error", "error": "too many clients"}\n')
                except OSError:
                    pass
                conn.close()
                continue
            threading.Thread(
                target=self._serve_client, args=(conn,), daemon=True
            ).start()

    def _serve_client(self, conn: socket.socket) -> None:
        # ``conn`` was registered in ``_clients`` by the accept loop.
        conn.settimeout(self.client_idle_timeout)
        buf = b""
        try:
            while True:
                chunk = conn.recv(65536)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if len(line) > self.max_line_bytes:
                        conn.sendall(b'{"type": "error", "error": "line too long"}\n')
                        return
                    if not line.strip():
                        continue
                    reply = self._handle(line)
                    if reply is not None:
                        conn.sendall(json.dumps(reply).encode() + b"\n")
                if len(buf) > self.max_line_bytes:
                    # no newline within the limit: unbounded memory otherwise
                    conn.sendall(b'{"type": "error", "error": "line too long"}\n')
                    return
        except (OSError, json.JSONDecodeError):  # includes idle timeout
            pass
        finally:
            self._close_client(conn)

    def _close_client(self, conn: socket.socket) -> None:
        try:
            conn.close()
        except OSError:
            pass
        with self._clients_lock:
            if conn in self._clients:
                self._clients.remove(conn)

    def _handle(self, line: bytes) -> dict | None:
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            return {"type": "error", "error": "invalid JSON"}
        if not isinstance(msg, dict):
            return {"type": "error", "error": "request must be a JSON object"}
        mtype = msg.get("type")
        try:
            if mtype == "command":
                self.apply_command(msg.get("commands", {}))
                return self.snapshot()
            if mtype == "enable":
                self._enable_all()
                return self.snapshot()
            if mtype == "disable":
                self._disable_all()
                return self.snapshot()
            if mtype == "state":
                return self.snapshot()
            if mtype == "heartbeat":
                return {
                    "type": "heartbeat",
                    "t": time.monotonic() - self._start_monotonic,
                }
            if mtype == "fault":
                if not isinstance(self.bus, VirtualCanBus):
                    return {"type": "error", "error": "fault injection is virtual-bus only"}
                drive = self._joints.get(msg.get("joint", ""))
                if drive is None:
                    return {"type": "error", "error": "unknown joint"}
                drive.inject_fault(int(msg.get("code", 0x7500)))
                return self.snapshot()
        except (KeyError, TypeError, ValueError) as exc:
            return {"type": "error", "error": str(exc)}
        return {"type": "error", "error": f"unknown message type '{mtype}'"}

    # -- helpers -------------------------------------------------------------------
    @staticmethod
    def parse_joints(args: list[str]) -> list[JointSpec]:
        """Parse repeated ``name:node_id[:max_vel]`` specs."""
        joints = []
        for arg in args:
            parts = arg.split(":")
            name = parts[0]
            node_id = int(parts[1])
            max_vel = float(parts[2]) if len(parts) > 2 else 10.0
            joints.append(JointSpec(name=name, node_id=node_id, max_velocity=max_vel))
        return joints
