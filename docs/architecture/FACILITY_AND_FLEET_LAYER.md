# Facility model and fleet-coordination layer

> **Status — 3 December 2026:** the facility/fleet software layer is implemented, unit-tested, and exercised both in a deterministic software simulation and through a two-robot Gazebo/Nav2 CI check. It remains a prototype: no physical fleet validation, live WMS validation, live VDA 5050 master interoperability, or production deployment is claimed.
> **Current baseline:** see [IMPLEMENTATION_STATUS.md](../engineering/IMPLEMENTATION_STATUS.md).

## 1. Scope and implementation map

Phase 4 adds fleet intelligence (L6) above the single-robot autonomy stack. The current implementation is:

| Component | Location | Current status |
|---|---|---|
| Internal facility model | `src/valtoryn_facility/valtoryn_facility/facility_model.py` | Implemented; schema and structural validation; unit-tested |
| Facility document schema and reference map | `schemas/facility-map.schema.json`, `facilities/warehouse_ref.yaml` | Implemented; CI validation |
| Exporters | `exporters.py` | Nav2 GeoJSON round-trip tested; RMF/LIF structural exports tested but not imported by upstream tools; VDA 5050 v3 documents validated against vendored schemas in exporter tests |
| Capability dispatch | `dispatch.py` | Implemented; default-deny matching and route feasibility tests |
| Fleet coordinator | `coordinator.py` | Implemented; whole-route reservations, order lifecycle, charging and reconnect reconciliation |
| Deterministic fleet simulation | `sim.py`, `tools/run_fleet_sim.py` | Implemented; software model of two robots, not a physics simulation |
| ROS fleet bridge | `tools/fleet_ros_bridge.py` | Implemented for simulation; publishes facility map, accepts ROS order services and sends Nav2 goals |
| Gazebo multi-robot check | `tools/run_multi_robot_check.py` | Two namespaced robots complete coordinated simulated orders in the CI workflow |
| HTTP order API | `api.py`, `tools/serve_fleet_api.py` | Functional prototype; loopback HTTP tests, optional auth/TLS/rate limits/audit log and JSON state file |
| Restart-safe state | `state_io.py` | Single-document JSON persistence with atomic replace, version and checksum; no database or replication |
| VDA 5050 v3 MQTT gateway | `vda_mqtt.py` | Thin pluggable MQTT prototype; unit tests use a fake client; live master not tested |
| Benchmark | `tools/benchmark_fleet.py` | Single-host software benchmark; not a warehouse throughput prediction |

The CI workflow's latest recorded successful run is [47046295023](https://github.com/valtoryn/warehouse-robotics/actions/runs/47046295023). Its Gazebo job builds the workspace, runs the scenario suite, and runs the two-robot fleet bring-up check.

## 2. Internal facility model

The internal facility model is the source of truth for route topology, zones, assets and map version (FR-F1, FR-A4). External formats are projections of this model, not its storage representation.

- **Nodes** have an ID, extensible node type and 2D pose in the facility frame.
- **Edges** represent directed lane links, with optional maximum velocity, bidirectionality and edge type. Length is derived from endpoint poses.
- **Zones** are polygons with an extensible type. This baseline enforces speed limits, keep-out areas and blocked lanes.
- **Assets** include pick/drop stations and charging stations. Each asset carries its own version, independently of the facility-map version.
- **Versioning** separates the facility document schema version from the monotonically increasing map version.

`facilities/warehouse_ref.yaml` describes the authored 20 m × 16 m warehouse world. It includes the north, central and south aisles, west/east halls, pick/drop stations, a charging bay, a central speed-limit zone, a pallet keep-out zone and an inactive maintenance zone.

Node positions are engineering estimates aligned to the simulation world. They are not surveyed physical-warehouse coordinates. The SDF world is the physics source of truth; the facility document is the routing source of truth.

Validation is two-stage:

1. JSON Schema validates document shape and types.
2. `FacilityMap.validate()` checks structural properties such as duplicate IDs, edge endpoints, self-loops, asset parents, zone polygons, speed-limit constraints, and graph reachability.

Routing uses minimum-time Dijkstra over the lane graph. Edge speed is capped by any active speed-limit zone intersecting its midpoint. Active blocked zones remove traversability; keep-out zones make nodes illegal. This is a coarse fleet-routing abstraction, not a replacement for Nav2's local costmaps and collision avoidance.

## 3. Export formats

External formats are generated from the internal facility model:

- **Nav2 GeoJSON:** exports node points, lane lines, zone polygons and asset points. Its own exporter/importer round-trip is covered by tests.
- **Open-RMF navigation graph:** exports a single-level graph containing vertices and lanes. Upstream RMF import/validation remains open.
- **LIF:** exports integer-indexed vertices and lanes. Upstream LIF/traffic-editor import remains open.
- **VDA 5050 v3 order/state documents:** the builders emit v3 envelope, node/edge sequence and release fields, vehicle state, battery and safety-state fields. Vendored upstream schemas are used by exporter tests. This is not a conformance certification.

Do not describe the RMF or LIF output as upstream-verified until it has been imported and checked using the corresponding upstream tools.

## 4. Capability-based dispatch

A task names its required capabilities. By default, dispatch assigns it only to a robot that:

1. declares every required capability;
2. has each required capability marked verified when `require_verified` is true;
3. is available and above the configured battery threshold; and
4. has feasible routes from its current location to pickup and from pickup to dropoff.

A task with no declared requirements is denied rather than treated as universally assignable. Declared and verified capabilities are distinct. Current verification references in the simulation fleet point to simulation evidence; they are not physical qualification or safety evidence.

The closest eligible robot is selected by route time to pickup, with robot ID as a deterministic tie-breaker. Transient denials caused by reservations or a recoverable low-battery/charging state can remain queued.

## 5. Coordination, reservations and order lifecycle

The baseline coordinator uses an intentionally conservative whole-route reservation model:

- A robot reserves every node and lane on its assigned route atomically.
- If any reservation conflicts, the whole assignment waits; the robot does not hold a partial route while waiting for another resource.
- Reservations are released as the robot advances, with repeated nodes/edges retained when a route retraces them.
- Reservations are cleared on completed, failed, or operator-parked verification outcomes.

This approach prevents cyclic waiting in the baseline because no robot holds a partial reservation while waiting for more. It limits concurrency on shared aisles. Negotiated, time-window or finer-grained reservation approaches are future work; this is not an Open-RMF traffic negotiation implementation.

Reservations carry no time dimension. A robot gateway can send a timestamped progress/ETA report for its current route (`POST /robots/{id}/progress` with `eta_seconds` and an optional `delay_reason`). The coordinator stores one report per robot, shows it as `progress` on the robot and order responses, marks it stale after 60 s, and turns fresh reports into a lower-bound `wait_estimate` for pending orders. The report does not add a time window to a reservation: a delayed robot still keeps its whole route reserved, and waiting orders still report `queue_detail` "route held by another robot". The report does not reorder the queue, preempt a robot, replan a route, or verify or extrapolate the robot's number, and `wait_estimate` is not an arrival promise for a queued order. Robot progress otherwise arrives only as discrete node reports (`POST /robots/{id}/position`, `POST /robots/{id}/completed`). Operator cancellation is not implemented: a robot can be held after a failed or ambiguous outcome, but no cancel operation releases a route early. These limits, the evidence and the decision to defer time-windowed reservations and ETA-aware ordering are recorded in
[ADR-015](ARCHITECTURE_DECISION_RECORDS.md).

Order states are:

`PENDING → IN_PROGRESS → COMPLETED`

with `REJECTED`, `FAILED`, and `NEEDS_VERIFICATION` for denial, confirmed failure and ambiguous material-handling outcomes. An ambiguous outcome is never silently converted to success; it is parked for explicit verification.

Idempotency keys prevent duplicate creation on retry. Reusing an order ID with a different key is a conflict.

### Connectivity loss

The coordinator models store-and-forward behavior: the robot receives a released route, can finish that released base while offline, and the order is reconciled only after reconnect. This behavior is covered in the software fleet simulation and tests. The ROS/Gazebo fleet bridge explicitly documents that it does not exercise this communications-loss path.

### Charging

An idle, available robot below the charge threshold can reserve a route to a reachable charging-station asset, dock, and recharge as simulation/service time advances. A hysteresis resume threshold prevents repeated dispatch/charge oscillation. This is a software model; charger hardware, charging handshake, battery physics and real charging safety are not implemented.

## 6. Order API

`api.py` exposes the coordinator through a transport-agnostic `OrderService`; `tools/serve_fleet_api.py` binds it to the Python standard-library HTTP server.

The `/api/v1` surface includes:

| Endpoint | Purpose |
|---|---|
| `GET /health` | API liveness and facility-map version |
| `GET /facility` | Facility summary |
| `POST /orders` | Idempotent order intake |
| `GET /orders` and `GET /orders/{id}` | Query orders |
| `POST /orders/{id}/outcome` | Report confirmed, failed or ambiguous outcome |
| `POST /orders/{id}/verification` | Resolve an ambiguous outcome |
| `POST /dispatch` | Dispatch pending work |
| `GET /robots` and `GET /robots/{id}` | Query robot state/capabilities |
| `POST /robots/{id}/position` | Robot-gateway route-progress callback |
| `POST /robots/{id}/progress` | Robot-gateway timestamped progress/ETA report (runtime-only, no time window) |
| `POST /robots/{id}/completed` | Robot-gateway route-completion callback |
| `POST /robots/{id}/connectivity` | Connectivity-loss/reconnect callback |
| `GET /snapshot` | Coordinator snapshot |

The service enforces an idempotency key, validates request fields and facility nodes, and reports dispatch denials through order state. Optional hardening includes bearer-token authentication, TLS, per-client token-bucket rate limiting, a second per-token budget (checked after authentication) and audit logging. A proxy address or CIDR block can be marked trusted; only such a peer may set the client identity with the rightmost `X-Forwarded-For` entry, so callers behind a shared proxy do not share one bucket.

Optional `state_path` persistence serializes the coordinator into one versioned JSON document with a checksum and atomic file replacement. It preserves orders, reservations, routes, robot states, charging tasks, offline reconciliation and events across a service restart. Progress/ETA reports are runtime-only and are not persisted; after a restart they are absent until a robot reports again. It is not a transactional database: there is no replication, multi-writer coordination, database migration framework, or production backup strategy.

The API has been exercised over loopback HTTP in tests and CI. It has not been validated against an external WMS or deployed behind a production identity, network, secret-management and observability stack.

## 7. ROS bridge and Gazebo integration

`tools/fleet_ros_bridge.py` is the simulation bridge between the coordinator and the Nav2 robots. It publishes the facility map on `/facility_map`, exposes ROS order/status services, consumes odometry, publishes a VDA-shaped vehicle state on ROS topics, and sends per-waypoint `NavigateToPose` goals.

The CI multi-robot check starts two namespaced robots and submits independent orders through the facility layer. This is meaningful physics-simulation integration evidence.

The bridge's own limitations remain important:

- Capability verification references point to simulation evidence.
- Battery drain is estimated from odometry distance, without a validated wheel-slip/power model.
- A successful Nav2 route is auto-confirmed by the simulation bridge; there is no physical pick/drop confirmation.
- Connectivity-loss/store-and-forward behavior is tested in the coordinator software simulation, not this Gazebo bridge.
- This bridge is not a production fleet manager and does not implement upstream RMF negotiation.

## 8. VDA 5050 v3 MQTT gateway

`vda_mqtt.py` implements a thin MQTT prototype over a pluggable paho-compatible client. It subscribes to its current order-topic helper and emits state and instantActions payloads using its present helper-generated paths. **These paths are not yet VDA 5050 v3 topic-conformant.** The current helpers place the topic name before manufacturer/serial, while v3.0.0 §4.3 specifies `interfaceName/majorVersion/manufacturer/serialNumber/topic`. In addition, the prototype publishes `instantActions` from the robot side, while the standard requires fleet control to publish and the mobile robot to subscribe. Correct both before claiming protocol interoperability or connecting to a live master.

Tests inject a fake MQTT client; a live broker and fleet master are not required for the unit suite. This verifies topic construction, handler routing and message-building behavior, not real broker interoperability.

The current inbound default handler maps an incoming document to the internal order contract using the first and last recognized facility nodes. It does not execute the entire incoming horizon, per-edge release semantics, action states or all v3 control behaviors node-by-node. Do not claim full VDA 5050 implementation or live-master conformance.

## 9. Performance measurements

`tools/benchmark_fleet.py` measures a single Python process on one host. It includes intake, dispatch, sequential order cycles, a closed-loop software fleet simulation, and concurrent loopback HTTP requests. The numbers in this document's historical benchmark record are measurements of coordinator/API software cost on the specified host and revision; they are not predicted robot throughput, warehouse throughput or multi-host performance.

The benchmark should be rerun after algorithmic or data-structure changes. CI runs only a quick smoke workload and does not enforce timing thresholds.

## 10. Boundaries and remaining work

This layer is a software coordination baseline. It is not a physical robot control stack, safety controller, WMS product or certified fleet manager.

External/software integration work remains:

- Import RMF and LIF exports using upstream tooling and record the exact versions/results.
- Validate the HTTP contract with a real WMS and define authorization scopes, secret rotation, audit retention and deployment topology.
- Validate VDA v3 order/state/instantActions behavior against a live master and upstream conformance cases.
- Implement full horizon/action execution and ensure an incoming robot-addressed order cannot be reassigned to another robot by fleet dispatch.
- Add production persistence/replication only with an explicit consistency and recovery design.
- Characterize throughput beyond a single host and closed-loop test.

Physical work remains separately gated by [issues #18–#23](https://github.com/valtoryn/warehouse-robotics/issues). No simulation result in this document should be presented as physical or safety validation.
