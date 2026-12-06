#!/usr/bin/env python3
"""Fleet-bridge goal callbacks with stubbed ROS and mocked Nav2 futures.

No ROS runtime is needed: the ROS modules are replaced by light stubs and the
bridge's callback methods are driven directly with fake futures. This is a
local test of the callbacks, **not** a Gazebo/Nav2 run (QA audit #101, #117).
"""
from __future__ import annotations

import json
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))


def _install_ros_stubs() -> None:
    """Register just enough fake ROS modules for ``fleet_ros_bridge`` to import."""
    if "rclpy" in sys.modules and not isinstance(sys.modules["rclpy"], mock.MagicMock):
        return  # a real ROS install is present: use it

    class Node:  # minimal stand-in for rclpy.node.Node
        def __init__(self, *a, **k):
            pass

    names = [
        "rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.qos",
        "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "nav_msgs", "nav_msgs.msg", "std_msgs", "std_msgs.msg",
        "valtoryn_interfaces", "valtoryn_interfaces.msg", "valtoryn_interfaces.srv",
    ]
    for name in names:
        sys.modules[name] = mock.MagicMock(name=name)
    sys.modules["rclpy.node"].Node = Node


_install_ros_stubs()

import fleet_ros_bridge as bridge  # noqa: E402
from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.goal_tracker import GoalTracker  # noqa: E402

ABORTED = 6
SUCCEEDED = 4


class FakeFuture:
    def __init__(self, value=None, exc=None):
        self._value, self._exc = value, exc
        self.callbacks = []

    def result(self):
        if self._exc is not None:
            raise self._exc
        return self._value

    def add_done_callback(self, cb):
        self.callbacks.append(cb)

    def complete(self):
        for cb in self.callbacks:
            cb(self)


class FakeHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.cancelled = False
        self.result_future = FakeFuture()

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancelled = True


class FakeClient:
    def __init__(self):
        self.ready = True
        self.sent = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        future = FakeFuture()
        self.sent.append(future)
        return future


class Logger:
    def __init__(self):
        self.lines = []

    def _log(self, level):
        return lambda msg, **kw: self.lines.append((level, msg))

    def __getattr__(self, name):
        if name in ("info", "warn", "error"):
            return self._log(name)
        raise AttributeError(name)


def make_bridge(timeout=120.0):
    b = object.__new__(bridge.FleetBridge)
    facility = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")
    b.facility = facility
    b.coordinator = FleetCoordinator(facility, build_fleet())
    b._robots = {
        rid: {"ns": "/", "tracker": GoalTracker(timeout=timeout)}
        for rid in b.coordinator.robots
    }
    b._goal_clients = {rid: FakeClient() for rid in b.coordinator.robots}
    b._t0 = 0.0
    b._logger = Logger()
    b.get_logger = lambda: b._logger
    b.get_clock = lambda: mock.MagicMock()
    return b


def start_order(b):
    order = b.coordinator.submit(
        OrderRequest("o1", "k1", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), 0.0
    )
    b.coordinator.assign_pending(1.0)
    return order, order.robot_id


class BridgeGoalCallbackTests(unittest.TestCase):
    def send_leg(self, b, robot_id):
        with mock.patch.object(bridge.time, "monotonic", return_value=100.0):
            b._drive_route(robot_id, b._robots[robot_id])
        client = b._goal_clients[robot_id]
        self.assertEqual(len(client.sent), 1, "a goal should have been sent")
        return client, b._robots[robot_id]["tracker"]

    def test_successful_leg_advances_the_route(self):
        b = make_bridge()
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        handle = FakeHandle()
        client.sent[0].__dict__["_value"] = handle
        client.sent[0].complete()
        handle.result_future.__dict__["_value"] = types.SimpleNamespace(status=SUCCEEDED)
        handle.result_future.complete()
        self.assertFalse(tracker.busy)
        self.assertEqual(b.coordinator.route_index[rid], 1)

    def test_send_exception_clears_busy_and_leaves_index_unchanged(self):
        b = make_bridge()
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        self.assertTrue(tracker.busy)
        client.sent[0].__dict__["_exc"] = RuntimeError("send failed")
        client.sent[0].complete()
        self.assertFalse(tracker.busy)
        self.assertEqual(b.coordinator.route_index[rid], 0)
        self.assertEqual(order.state, OrderState.IN_PROGRESS)

    def test_result_exception_clears_busy(self):
        b = make_bridge()
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        handle = FakeHandle()
        client.sent[0].__dict__["_value"] = handle
        client.sent[0].complete()
        handle.result_future.__dict__["_exc"] = RuntimeError("result failed")
        handle.result_future.complete()
        self.assertFalse(tracker.busy)
        self.assertEqual(b.coordinator.route_index[rid], 0)

    def test_rejected_goal_does_not_leave_the_robot_busy(self):
        b = make_bridge()
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        client.sent[0].__dict__["_value"] = FakeHandle(accepted=False)
        client.sent[0].complete()
        self.assertFalse(tracker.busy)

    def test_no_result_past_the_declared_timeout_expires_and_cancels(self):
        b = make_bridge(timeout=120.0)
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        handle = FakeHandle()
        client.sent[0].__dict__["_value"] = handle
        client.sent[0].complete()  # accepted, but no result will ever come
        with mock.patch.object(bridge.time, "monotonic", return_value=100.0 + 121.0):
            b._drive_route(rid, b._robots[rid])
        self.assertFalse(tracker.busy)
        self.assertTrue(handle.cancelled)
        self.assertEqual(b.coordinator.route_index[rid], 0)
        # a timeout alone does not complete, fail or free the order's corridor
        self.assertEqual(order.state, OrderState.IN_PROGRESS)
        self.assertTrue(b.coordinator.node_owner)

    def test_late_result_of_an_expired_goal_does_not_advance_a_replacement(self):
        b = make_bridge(timeout=10.0)
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        old_handle = FakeHandle()
        client.sent[0].__dict__["_value"] = old_handle
        client.sent[0].complete()
        # expire the first goal, then send a replacement after the backoff
        with mock.patch.object(bridge.time, "monotonic", return_value=111.0):
            b._drive_route(rid, b._robots[rid])
        with mock.patch.object(bridge.time, "monotonic", return_value=200.0):
            b._drive_route(rid, b._robots[rid])
        self.assertEqual(len(client.sent), 2)
        self.assertTrue(tracker.busy)
        # the OLD goal's result finally arrives: it must be ignored
        old_handle.result_future.__dict__["_value"] = types.SimpleNamespace(status=SUCCEEDED)
        old_handle.result_future.complete()
        self.assertTrue(tracker.busy)
        self.assertEqual(b.coordinator.route_index[rid], 0)

    def test_order_aborted_elsewhere_cancels_the_in_flight_goal(self):
        b = make_bridge()
        order, rid = start_order(b)
        client, tracker = self.send_leg(b, rid)
        handle = FakeHandle()
        client.sent[0].__dict__["_value"] = handle
        client.sent[0].complete()
        b.coordinator.report_outcome("o1", False, t=5.0)  # operator/WMS abort
        b._cancel_goal(rid, "no active order or charge task")
        self.assertTrue(handle.cancelled)
        self.assertFalse(tracker.busy)

    def test_server_not_ready_does_not_block_or_send(self):
        b = make_bridge()
        order, rid = start_order(b)
        b._goal_clients[rid].ready = False
        with mock.patch.object(bridge.time, "monotonic", return_value=100.0):
            b._drive_route(rid, b._robots[rid])
        self.assertEqual(b._goal_clients[rid].sent, [])
        self.assertFalse(b._robots[rid]["tracker"].busy)

    def test_five_failures_still_fail_the_order(self):
        b = make_bridge()
        order, rid = start_order(b)
        tracker = b._robots[rid]["tracker"]
        for i in range(5):
            now = 100.0 + 1000.0 * i
            with mock.patch.object(bridge.time, "monotonic", return_value=now):
                b._drive_route(rid, b._robots[rid])
            client = b._goal_clients[rid]
            handle = FakeHandle()
            client.sent[-1].__dict__["_value"] = handle
            with mock.patch.object(bridge.time, "monotonic", return_value=now + 1):
                client.sent[-1].complete()
                handle.result_future.__dict__["_value"] = types.SimpleNamespace(status=ABORTED)
                handle.result_future.complete()
        self.assertEqual(order.state, OrderState.FAILED)
        self.assertFalse(tracker.busy)


class VehicleStateTests(unittest.TestCase):
    """Issue #109: reported state matches the execution model."""

    def published_docs(self, b, rid, n=1):
        sent = []
        b._state_pubs = {r: mock.MagicMock() for r in b.coordinator.robots}
        b._odom_pose = {}
        b._state_out = None
        b._state_headers = {}
        with mock.patch.object(bridge, "String", side_effect=lambda data: sent.append(json.loads(data))):
            for _ in range(n):
                b._publish_states_inner()
        return [d for d in sent if d["serialNumber"] == rid]

    def test_whole_active_route_is_reported_released_and_header_increments(self):
        b = make_bridge()
        order, rid = start_order(b)
        docs = self.published_docs(b, rid, n=3)
        self.assertEqual([d["headerId"] for d in docs], [0, 1, 2])
        nodes = docs[0]["nodeStates"]
        self.assertGreater(len(nodes), 2)
        self.assertTrue(all(n["released"] for n in nodes))
        self.assertTrue(all(e["released"] for e in docs[0]["edgeStates"]))


if __name__ == "__main__":
    unittest.main()
