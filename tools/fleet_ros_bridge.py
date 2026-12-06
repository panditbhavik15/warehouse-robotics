#!/usr/bin/env python3
"""ROS 2 bridge between the Valtoryn fleet coordinator and Nav2 (Phase 4).

This node is the first real consumer/producer pair for the facility layer:

* loads ``facilities/warehouse_ref.yaml`` through ``facility_model`` and
  publishes it as ``valtoryn_interfaces/FacilityMap`` on ``/facility_map``
  (transient-local, latched for late subscribers);
* hosts a ``FleetCoordinator`` with the registered robot fleet and exposes
  ``/fleet/submit_order`` (SubmitOrder) and ``/fleet/order_status``
  (GetOrderStatus) services — the ROS transport for the order contract that
  ``OrderService`` already defines for HTTP;
* executes assigned routes by sending ``navigate_to_pose`` goals to each
  robot's namespaced Nav2 stack and reporting node arrivals back to the
  coordinator (``advance_to`` / ``complete_route`` / ``report_outcome``).

Honesty boundary: this is a *simulation* bridge. Battery drain is approximated
by route distance, outcomes are auto-confirmed on goal success (no real pick
verification exists yet), and comms-loss handling is not exercised. It makes
no claim about the HTTP order API, VDA 5050, or any physical robot.

Usage (inside the ROS environment, repo root as cwd):

  python3 tools/fleet_ros_bridge.py \
      --facility facilities/warehouse_ref.yaml \
      --robot amr_01:pick_1:/ \
      --robot amr_02:pick_2:/amr02
"""
from __future__ import annotations

import argparse
import hmac
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

import rclpy  # noqa: E402
from geometry_msgs.msg import Point32, PoseStamped  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from valtoryn_facility.auth_token import TokenError, resolve_token  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import Capability, OrderRequest, RobotState  # noqa: E402
from valtoryn_facility.exporters import vehicle_state  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.goal_tracker import ADVANCE, GIVE_UP, GoalTracker  # noqa: E402
from valtoryn_facility.occupancy import StallDetector  # noqa: E402

import valtoryn_interfaces.msg as iface_msgs  # noqa: E402
import valtoryn_interfaces.srv as iface_srvs  # noqa: E402

MOVE_CAPABILITIES = ("navigation.autonomous", "traffic.route_following")
GOAL_TIMEOUT = 120.0  # seconds; corridor legs are ~10-30 s in sim


def _capabilities() -> dict[str, Capability]:
    return {
        name: Capability(
            name,
            "navigation" if name.startswith("navigation") else "traffic",
            verified=True,
            verification_ref="ci:generated/scenario_report.json (Phase 3 simulation)",
        )
        for name in MOVE_CAPABILITIES
    }


def facility_to_msg(facility, stamp) -> "iface_msgs.FacilityMap":
    msg = iface_msgs.FacilityMap()
    msg.header.stamp = stamp
    msg.header.frame_id = facility.frame
    msg.facility_map_version = str(facility.facility_map_version)
    for n in facility.nodes.values():
        node = iface_msgs.FacilityNode()
        node.id = n.id
        node.node_type = n.node_type
        node.pose.x = n.pose.x
        node.pose.y = n.pose.y
        node.pose.theta = n.pose.theta
        node.parent_map_frame = facility.frame
        msg.nodes.append(node)
    for e in facility.edges.values():
        edge = iface_msgs.FacilityEdge()
        edge.id = e.id
        edge.start_node = e.start_node
        edge.end_node = e.end_node
        edge.max_velocity = e.max_velocity if e.max_velocity is not None else 0.0
        edge.bidirectional = e.bidirectional
        edge.edge_type = e.edge_type
        msg.edges.append(edge)
    for z in facility.zones.values():
        zone = iface_msgs.FacilityZone()
        zone.id = z.id
        zone.zone_type = z.zone_type
        zone.speed_limit = z.speed_limit if z.speed_limit is not None else 0.0
        zone.active = z.active
        for px, py in z.polygon:
            zone.polygon.append(Point32(x=px, y=py))
        msg.zones.append(zone)
    for a in facility.assets.values():
        asset = iface_msgs.FacilityAsset()
        asset.id = a.id
        asset.asset_type = a.asset_type
        asset.asset_version = a.asset_version
        asset.pose.x = a.pose.x
        asset.pose.y = a.pose.y
        asset.pose.theta = a.pose.theta
        asset.parent_node = a.parent_node
        asset.available = a.available
        msg.assets.append(asset)
    return msg


class FleetBridge(Node):
    def __init__(
        self,
        facility_path: str,
        robots: list[tuple[str, str, str]],
        state_out: str | None = None,
    ) -> None:
        super().__init__("fleet_bridge")
        self._state_out = Path(state_out) if state_out else None
        self.facility = load_facility(facility_path)
        caps = _capabilities()
        self.coordinator = FleetCoordinator(
            self.facility,
            {
                rid: RobotState(
                    robot_id=rid,
                    capabilities=dict(caps),
                    at_node=at_node,
                    battery=0.95,
                )
                for rid, at_node, _ns in robots
            },
        )
        # robot_id -> execution state for the goal currently in flight
        self._robots = {
            rid: {
                "ns": ns,
                # goal lifecycle (generation-tagged events, timeout, retries)
                "tracker": GoalTracker(timeout=GOAL_TIMEOUT),
            }
            for rid, _at, ns in robots
        }
        # NOTE: must not be named ``_clients`` — that attribute is rclpy's
        # internal list of service Client objects on Node.
        self._goal_clients = {
            rid: ActionClient(
                self, NavigateToPose, f"{ns.rstrip('/')}/navigate_to_pose"
            )
            for rid, _at, ns in robots
        }
        self._t0 = time.monotonic()
        self._last_tick = self._t0
        self._stalls = StallDetector()
        self._state_headers: dict[str, int] = {}

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_pub = self.create_publisher(
            iface_msgs.FacilityMap, "/facility_map", latched
        )
        self.create_timer(1.0, self._publish_map)
        self._publish_map()

        # Telemetry: odom -> battery drain; vehicleState JSON -> /fleet/<id>/state
        self._odom_prev: dict[str, tuple[float, float] | None] = {
            rid: None for rid, _at, _ns in robots
        }
        self._odom_pose: dict[str, tuple[float, float, float]] = {}
        self._state_pubs = {}
        for rid, _at, ns in robots:
            odom_topic = f"{ns.rstrip('/')}/diff_drive_controller/odom"
            # BEST_EFFORT subscriber is compatible with both reliable and
            # best-effort odom publishers.
            self.create_subscription(
                Odometry,
                odom_topic,
                lambda msg, r=rid: self._odom_cb(r, msg),
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            # Latched like the facility map: a late-joining subscriber (e.g.
            # a VDA master or ros2 topic echo) gets the latest state at once.
            self._state_pubs[rid] = self.create_publisher(
                String, f"/fleet/{rid}/state", latched
            )
        self.create_timer(1.0, self._publish_states)

        self.create_service(
            iface_srvs.SubmitOrder, "/fleet/submit_order", self._submit_order
        )
        self.create_service(
            iface_srvs.GetOrderStatus,
            "/fleet/order_status",
            self._order_status,
        )
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"fleet_bridge up: {len(robots)} robots, "
            f"{len(self.facility.nodes)} nodes, "
            f"map v{self.facility.facility_map_version}"
        )

    # ---- facility map -------------------------------------------------
    def _publish_map(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._map_pub.publish(facility_to_msg(self.facility, stamp))

    # ---- order services ----------------------------------------------
    def _now(self) -> float:
        return time.monotonic() - self._t0

    def _check_auth(self, request) -> bool:
        token = getattr(self, "_auth_token", None)
        if token is None:
            return True
        return hmac.compare_digest(
            getattr(request, "auth_token", "") or "", token
        )

    def _submit_order(self, request, response):
        if not self._check_auth(request):
            response.accepted = False
            response.state = "UNAUTHORIZED"
            response.detail = "invalid or missing auth_token"
            return response
        try:
            order_request = OrderRequest(
                order_id=request.order_id,
                idempotency_key=request.idempotency_key,
                task_type=request.task_type,
                required_capabilities=tuple(request.required_capabilities),
                pickup_node=request.pickup_node,
                dropoff_node=request.dropoff_node,
                require_verified=request.require_verified,
                priority=request.priority,
            )
            order = self.coordinator.submit(order_request, t=self._now())
            self.coordinator.assign_pending(t=self._now())
            response.accepted = True
            response.state = order.state.value
            response.detail = order.rejection_detail or order.queue_detail
        except Exception as exc:  # invalid request shape etc.
            response.accepted = False
            response.state = ""
            response.detail = str(exc)
        return response

    def _order_status(self, request, response):
        if not self._check_auth(request):
            response.found = False
            response.state = "UNAUTHORIZED"
            response.detail = "invalid or missing auth_token"
            return response
        if not self.coordinator.has_order(request.order_id):
            response.found = False
            return response
        order = self.coordinator.order(request.order_id)
        response.found = True
        response.state = order.state.value
        response.robot_id = order.robot_id or ""
        response.detail = order.rejection_detail or order.queue_detail
        response.route_nodes = list(order.route_nodes)
        return response

    # ---- telemetry ----------------------------------------------------
    def _odom_cb(self, robot_id: str, msg: Odometry) -> None:
        p = msg.pose.pose.position
        prev = self._odom_prev.get(robot_id)
        if prev is not None:
            dist = math.hypot(p.x - prev[0], p.y - prev[1])
            if 0.0 < dist < 1.0:  # guard against teleports/spawn jumps
                self.coordinator.consume_distance(robot_id, dist)
        self._odom_prev[robot_id] = (p.x, p.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self._odom_pose[robot_id] = (p.x, p.y, yaw)

    def _next_state_header(self, robot_id: str) -> int:
        """headerId increases by one per vehicleState message per robot."""
        value = self._state_headers.get(robot_id, 0)
        self._state_headers[robot_id] = value + 1
        return value

    def _publish_states(self) -> None:
        """Emit a VDA 5050 v3 vehicleState JSON per robot (master-facing)."""
        try:
            self._publish_states_inner()
        except Exception as exc:
            self.get_logger().error(f"vehicleState publish failed: {exc}")

    def _publish_states_inner(self) -> None:
        docs = {}
        for robot_id, state in self._robots.items():
            order = self.coordinator.active_order(robot_id)
            charge = self.coordinator.charge_tasks.get(robot_id)
            robot = self.coordinator.robots[robot_id]
            if order is not None:
                route_nodes = order.route_nodes
                route_edges = order.route_edges
                idx = self.coordinator.route_index.get(robot_id, 0)
                order_id = order.order_id
                # The coordinator reserves the WHOLE route atomically and releases
                # it to the robot at assignment (store-and-forward), so every
                # node of the active route is released in the reported state.
                released = len(route_nodes)
            elif charge is not None:
                route_nodes = charge.node_ids
                route_edges = self.coordinator.route_edges.get(robot_id, ())
                idx = self.coordinator.route_index.get(robot_id, 0)
                order_id = ""
                released = len(route_nodes)
            else:
                route_nodes = ()
                route_edges = ()
                idx = 0
                order_id = ""
                released = 0
            last_node = route_nodes[idx] if route_nodes else ""
            last_seq = idx if route_nodes else 0
            doc = vehicle_state(
                self.facility,
                robot_id=robot_id,
                order_id=order_id,
                order_update_id=0,
                node_states=[
                    (nid, seq, seq < released) for seq, nid in enumerate(route_nodes)
                ],
                edge_states=[
                    (eid, seq, seq + 1 < released)
                    for seq, eid in enumerate(route_edges)
                ],
                last_node_id=last_node,
                last_node_sequence_id=last_seq,
                position=self._odom_pose.get(robot_id),
                battery=robot.battery,
                driving=state["tracker"].busy,
                charging=charge is not None and charge.docked,
                header_id=self._next_state_header(robot_id),
                timestamp=datetime.now(timezone.utc).strftime(
                    "%Y-%m-%dT%H:%M:%S.%f"
                )[:-3] + "Z",
                serial_number=robot_id,
            )
            pub = self._state_pubs[robot_id]
            pub.publish(String(data=json.dumps(doc)))
            docs[robot_id] = doc
        if self._state_out is not None and docs:
            # Mirror the latest vehicleState docs to disk so CI/tests can
            # verify telemetry without depending on DDS discovery timing.
            try:
                self._state_out.parent.mkdir(parents=True, exist_ok=True)
                tmp = self._state_out.with_suffix(".tmp")
                tmp.write_text(json.dumps(docs), encoding="utf-8")
                tmp.replace(self._state_out)
            except OSError as exc:
                self.get_logger().warn(f"state dump failed: {exc}")

    # ---- execution ----------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        t = self._now()
        self.coordinator.tick(dt, t=t)
        self.coordinator.assign_pending(t=t)
        for event in self._stalls.check(self.coordinator, t):
            self.coordinator.record_event(t, f"{event.kind} {event.robot_id}: {event.detail}")
            self.get_logger().warn(f"{event.kind} {event.robot_id}: {event.detail}")
        for robot_id in self._robots:
            if self.coordinator.active_order(robot_id) is None:
                self.coordinator.maybe_send_to_charge(robot_id, t=t)
        for robot_id, state in self._robots.items():
            if robot_id in self.coordinator.offline:
                continue
            order = self.coordinator.active_order(robot_id)
            if order is not None or robot_id in self.coordinator.charge_tasks:
                self._drive_route(robot_id, state)
            elif state["tracker"].busy:
                # The order/charge task ended or was aborted elsewhere while a
                # goal was still in flight: stop that goal.
                self._cancel_goal(robot_id, "no active order or charge task")

    def _cancel_goal(self, robot_id: str, reason: str) -> None:
        """Abandon the in-flight goal (late events are ignored) and cancel it."""
        goal = self._robots[robot_id]["tracker"].abandon()
        if goal is None:
            return
        self.get_logger().warn(
            f"{robot_id}: cancelling goal -> {goal.target} ({reason})"
        )
        if goal.handle is not None:
            try:
                goal.handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"{robot_id}: goal cancel failed: {exc}")

    def _drive_route(self, robot_id: str, state: dict) -> None:
        tracker: GoalTracker = state["tracker"]
        route = self.coordinator.routes.get(robot_id)
        if route is None:
            self._cancel_goal(robot_id, "route released")
            return
        index = self.coordinator.route_index[robot_id]
        order = self.coordinator.active_order(robot_id)
        order_id = order.order_id if order is not None else None
        expected = route[index + 1] if index + 1 < len(route) else None
        goal = tracker.current
        if goal is not None and (goal.order_id != order_id or goal.target != expected):
            # The route moved on (or the order changed) under the goal.
            self._cancel_goal(robot_id, "goal no longer matches the route")
        now = time.monotonic()
        expired = tracker.expire(now)
        if expired is not None:
            if expired.goal.handle is not None:
                try:
                    expired.goal.handle.cancel_goal_async()
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error(f"{robot_id}: goal cancel failed: {exc}")
            self._handle_resolution(robot_id, expired)
            return
        if index >= len(route) - 1:
            # Last node reached: finish order or leave the docked charger be.
            if order is not None:
                self.coordinator.complete_route(robot_id, t=self._now())
                self.get_logger().info(
                    f"{order.order_id} route complete on {robot_id}"
                )
            return
        if tracker.busy or not tracker.can_send(now):
            return  # goal in flight, or backing off after a failed one
        client = self._goal_clients[robot_id]
        if not client.server_is_ready():  # non-blocking: never stall the executor
            self.get_logger().warn(
                f"{robot_id}: action server not ready", throttle_duration_sec=5.0
            )
            return
        target_node = route[index + 1]
        node = self.facility.nodes[target_node]
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose.header.frame_id = self.facility.frame
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        nav_goal.pose.pose.position.x = node.pose.x
        nav_goal.pose.pose.position.y = node.pose.y
        nav_goal.pose.pose.orientation.z = math.sin(node.pose.theta / 2.0)
        nav_goal.pose.pose.orientation.w = math.cos(node.pose.theta / 2.0)
        leg = tracker.begin(target_node, order_id, now)
        client.send_goal_async(nav_goal).add_done_callback(
            lambda fut, rid=robot_id, gen=leg.generation: self._goal_done(rid, gen, fut)
        )
        self.get_logger().info(f"{robot_id}: goal -> {target_node}")

    def _goal_done(self, robot_id: str, generation: int, future) -> None:
        """The action server answered the goal request (accepted or not)."""
        tracker: GoalTracker = self._robots[robot_id]["tracker"]
        now = time.monotonic()
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._handle_resolution(
                robot_id,
                tracker.send_failed(generation, now, f"{type(exc).__name__}: {exc}"),
            )
            return
        if not getattr(handle, "accepted", False):
            self._handle_resolution(robot_id, tracker.rejected(generation, now))
            return
        if not tracker.attach_handle(generation, handle):
            # The goal was abandoned while the request was in flight: cancel
            # the orphan so Nav2 does not keep driving it.
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"{robot_id}: orphan goal cancel failed: {exc}")
            return
        try:
            handle.get_result_async().add_done_callback(
                lambda rf, rid=robot_id, gen=generation: self._goal_result(rid, gen, rf)
            )
        except Exception as exc:  # noqa: BLE001
            self._handle_resolution(
                robot_id,
                tracker.result_failed(generation, now, f"{type(exc).__name__}: {exc}"),
            )

    def _goal_result(self, robot_id: str, generation: int, future) -> None:
        tracker: GoalTracker = self._robots[robot_id]["tracker"]
        now = time.monotonic()
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001
            resolution = tracker.result_failed(
                generation, now, f"{type(exc).__name__}: {exc}"
            )
        else:
            resolution = tracker.result(generation, status, now)
        self._handle_resolution(robot_id, resolution)

    def _handle_resolution(self, robot_id: str, resolution) -> None:
        """Act on a goal outcome. ``None`` means a stale event: ignore it."""
        if resolution is None:
            return
        goal = resolution.goal
        order = self.coordinator.active_order(robot_id)
        order_id = order.order_id if order is not None else None
        if resolution.kind == ADVANCE:
            if goal.order_id != order_id:
                self.get_logger().warn(
                    f"{robot_id}: ignoring arrival at {goal.target}; its order "
                    "is no longer active"
                )
                return
            try:
                self.coordinator.advance_to(robot_id, goal.target, t=self._now())
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"{robot_id}: advance_to failed: {exc}")
                return
            self.get_logger().info(f"{robot_id}: reached {goal.target}")
            return
        failures = self._robots[robot_id]["tracker"].failures
        self.get_logger().warn(
            f"{robot_id}: goal to {goal.target} failed ({resolution.reason}); "
            f"{'giving up' if resolution.kind == GIVE_UP else f'retry, failure {failures}'}"
        )
        if resolution.kind == GIVE_UP and order is None and robot_id in self.coordinator.charge_tasks:
            # A charge route that cannot be driven: hold the robot where it
            # is (corridor stays reserved) instead of retrying forever.
            self.coordinator.abort_charge(robot_id, t=self._now(), reason=resolution.reason)
            return
        if resolution.kind == GIVE_UP and order is not None and goal.order_id == order_id:
            try:
                self.coordinator.report_outcome(order.order_id, False, t=self._now())
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"outcome report failed: {exc}")


def parse_robot(spec: str) -> tuple[str, str, str]:
    parts = spec.split(":")
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(
            "robot spec must be id:at_node:action_namespace, e.g. amr_02:pick_2:/amr02"
        )
    return parts[0], parts[1], parts[2]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--facility",
        default=str(ROOT / "facilities" / "warehouse_ref.yaml"),
    )
    parser.add_argument(
        "--robot",
        action="append",
        type=parse_robot,
        required=True,
        help="robot spec id:at_node:action_namespace (repeatable)",
    )
    parser.add_argument(
        "--state-out",
        default=None,
        help="optional path to mirror latest vehicleState JSON docs to",
    )
    parser.add_argument(
        "--auth-token",
        default=None,
        help="DEPRECATED (visible in the process list): prefer the "
        "VALTORYN_API_TOKEN environment variable or --auth-token-file. "
        "Requires this shared secret in order service requests.",
    )
    parser.add_argument(
        "--auth-token-file",
        type=Path,
        default=None,
        help="read the shared secret from the first line of this file",
    )
    args = parser.parse_args()
    try:
        auth_token, token_warnings = resolve_token(
            args.auth_token, args.auth_token_file
        )
    except TokenError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    for warning in token_warnings:
        print(f"WARNING: {warning}", file=sys.stderr)

    rclpy.init()
    node = FleetBridge(args.facility, args.robot, state_out=args.state_out)
    node._auth_token = auth_token
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        # Shutdown races (e.g. wait-set init on a torn-down context) are
        # benign here; the process is exiting anyway.
        print(f"fleet_bridge exiting: {exc}", file=sys.stderr)
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
