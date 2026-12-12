# Fault-reaction matrix

> **Status:** engineering inventory (QA audit issue #99). It records, fault by fault, what the **software in this repository** does today and which hardware-level reactions are **not yet defined or implemented**. It is not a safety analysis: nothing here is safety-rated, nothing was validated on physical hardware, and no hazard analysis or risk assessment backs it. Passing simulation or unit tests is never physical safety certification.
>
> Evidence tags: **[FACT]** read from the named source file; **[REC]** Valtoryn recommendation, not implemented; **[UNRESOLVED]** not established. Implementation tiers follow `IMPLEMENTATION_STATUS.md` (*implemented*, *build-tested*, *simulated*, *physically validated*).

Reading rule: a row only says "implemented" if the code exists on the default branch and a test or CI check exercises it. Every row's evidence tier today is **software unit test or simulation at most**; none is physically validated.

## 1. Reactions implemented in software

| # | Fault / condition | Detected by | Reaction in the code today | Tier | Source |
|---|---|---|---|---|---|
| 1 | A drive reports a fault | Drive snapshot `fault` flag, read by the `ros2_control` hardware plugin | `read()`/`write()` return `ERROR`; the controller manager calls `on_error`, which sends `disable`, drops the daemon link and zeroes commands. | build-tested; virtual drives only | `src/valtoryn_diff_drive/src/diff_drive_hardware.cpp` |
| 2 | The ROS client dies, hangs or the link stalls while a non-zero velocity is commanded | Daemon command watchdog (default 0.5 s without a `command`) | Targets forced to zero, `watchdog_trips` counted in every snapshot; a new command re-arms it. | simulated (virtual bus) | `src/valtoryn_drive/valtoryn_drive/daemon.py` (#63) |
| 3 | An exception in the daemon control loop | `_control_loop` exception handler | Fault latched (`control_fault` in every snapshot), drives asked to disable, `command` and `enable` refused until restart. | simulated (virtual bus) | `daemon.py` (#64) |
| 4 | `enable`/`disable` racing commands; stale target at enable | Sequence lock and `_sequencing` flag | Targets zeroed before enable/disable; commands during a sequence are refused. | simulated (virtual bus) | `daemon.py` (#66) |
| 5 | Velocity command stops arriving at the controller | `diff_drive_controller` `cmd_vel_timeout` | Wheel velocities set to zero after 0.5 s (= 0.6 m of travel at the 1.2 m/s configured maximum, [CALC]). This is a controller timeout, not a stopping-distance guarantee. | simulated (Gazebo scenario suite) | `src/valtoryn_bringup/config/controllers*.yaml` (#84) |
| 6 | Safety-domain status: e-stop active, protective field not clear, domain not alive, status older than 0.5 s, or a malformed/non-finite timestamp | `safety_gate.evaluate` | Verdict `DENY` is published as `SafetyGateStatus` on `/safety_gate_status` and as `std_msgs/Bool` on `/safety_gate`. Freshness uses the message's own stamp (#87). The `safety_gate_consumer` node consumes the status message and is the only publisher of the drive command topic: no fresh verdict, a stale verdict, or `DENY` publishes zero velocity, and `ALLOW_DEGRADED` scales the request (#88). `safety_gate.launch.py` starts both nodes; simulation starts them only when `safety_gate:=True`, the gate must be the only publisher of that topic, and a clearly labelled `simulated_safety_status` node supplies the status. The Gazebo scenario suite runs once with the gate on in CI. This is not a safety-rated stop path. | unit-tested logic; ROS-level check in CI; simulated scenario run with a simulated status source | `src/valtoryn_safety/`, `src/valtoryn_bringup/launch/safety_gate.launch.py` |
| 7 | Robot loses its link to the coordinator | `go_offline` | The robot finishes the route already released to it; completion is reconciled on reconnect; no new order is dispatched to an offline robot (#38). | simulated (software fleet simulation) | `src/valtoryn_facility/valtoryn_facility/coordinator.py`, `dispatch.py` |
| 8 | A Nav2 goal is rejected, errors, ends non-successfully, or returns no result within 120 s | `GoalTracker` in the fleet bridge | Goal cancelled where possible, late results from the old goal ignored, retry with backoff, give up after 5 consecutive failures and fail the order (#102). What happens to the corridor reservation after giving up is tracked in #113 / #40. | simulated (stubbed-callback tests; CI Gazebo run) | `tools/fleet_ros_bridge.py`, `goal_tracker.py` |
| 9 | Battery below the dispatch minimum | `select_robot` | The robot is not assigned new orders below 25 % (`DEFAULT_MIN_BATTERY`); charge dispatch exists in the simulator and ROS bridge only (#42). | simulated | `dispatch.py`, `coordinator.py` |
| 10 | Persisted state file corrupt or edited | Mandatory checksum (optional HMAC) on load | The file is refused with a `StateFormatError`; the service start fails instead of loading it (#54). | unit-tested | `state_io.py` |
| 11 | An unvalidated physical CAN bus is requested | Daemon constructor | Refused unless `--allow-unvalidated-physical-bus` is passed (#67). | unit-tested | `daemon.py`, `daemon_cli.py` |

## 2. Reactions that are **not** implemented or not defined

These are the fault classes a real robot needs a defined reaction for. The repository has **no implementation and no specification** for them; the rows are the checklist for the hardware workstream (HA-5 MCU link, HA-6 safety channel, issue #20) and must be filled from a hazard analysis, not from this table.

| # | Fault / condition | Intended owner of the reaction | Status |
|---|---|---|---|
| 12 | Emergency stop pressed | Independent safety domain (outside ROS); hardwired chain | **[UNRESOLVED]** no circuit, no interface beyond the proposed `SafetyStatus` message |
| 13 | Protective scanner field violation | Safety scanner outputs into the safety domain | **[UNRESOLVED]** `SafetyStatus.protective_field_clear` is a proposed, unimplemented interface |
| 14 | Safe torque off / safe stop (STO, SS1) | Drive safety inputs, safety controller | **[UNRESOLVED]** read-only status is proposed; no wiring or drive selected |
| 15 | Holding brake engagement on power loss or fault | Drive/MCU hardware | **[UNRESOLVED]** no brake in the reference configuration |
| 16 | Drive over-current, over-temperature, encoder fault | Drive firmware; reported via CiA 402 error code | **[UNRESOLVED]** codec decodes the error code; no thresholds or vendor drive |
| 17 | CAN bus-off, bus load, cable fault | CAN controller/driver and `PhysicalCiA402Drive` node guard | **[UNRESOLVED]** node-guard deadlines are placeholder EDS values; no bus-off recovery behaviour |
| 18 | Battery/BMS trip, pack over-temperature, deep discharge | BMS and power distribution | **[UNRESOLVED]** no BMS in the reference configuration; SoC is only modelled |
| 19 | Compute (Jetson) hang or ROS graph loss | Hardware watchdog that cuts drive enable | **[UNRESOLVED]** no hardware watchdog; software watchdogs above only help while the daemon runs |
| 20 | Localisation loss / large pose uncertainty during motion | Nav2 and behaviour tree recovery | **[UNRESOLVED]** no velocity limiting or stop tied to localisation quality |
| 21 | Payload shift or drop | Payload module and mission logic | **[UNRESOLVED]** docking and payload nodes are fail-closed stubs |

## 3. How to use this table

1. Treat section 1 as *what the software does if the rest of the system behaves*, not as protection against hazards.
2. For each row in section 2, a hazard analysis by a qualified person decides the reaction, the detecting component and the required reaction time; only then can an implementation row move to section 1, with its evidence tier recorded.
3. Update this file when a reaction is added or changed, and verify each "implemented" row against source and CI before editing (CLAUDE.md status rule).
