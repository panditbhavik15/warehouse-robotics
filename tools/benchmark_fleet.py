#!/usr/bin/env python3
"""Throughput benchmark for the reservation/queue fleet coordinator.

Measures the software coordinator, not robots. Four workloads over the
reference facility and reference fleet (`run_fleet_sim.build_fleet`):

* ``intake``   — submit N distinct orders through ``FleetCoordinator.submit``.
* ``dispatch`` — submit N orders, then time one ``assign_pending`` pass over the
  whole backlog (capability matching plus a shortest-path search per order).
* ``cycle``    — complete N sequential order lifecycles end to end:
  submit, dispatch, advance every reserved node, complete the route.
* ``fleet``    — run N orders through ``FleetSimulator`` (two robots, fixed
  simulation steps) and report completion rate per simulated hour and per wall
  second.
* ``api``      — POST N orders over real loopback HTTP with C concurrent
  clients and report request rate plus latency percentiles.

The numbers are wall-clock measurements of this process on this host, with the
Python GIL held by the coordinator; they are not a fleet-throughput prediction
and say nothing about robot motion, Wi-Fi, ROS 2, Gazebo or a WMS. The
coordinator indexes orders by id, keeps a PENDING worklist and tracks each
robot's active order, so the ``cycle`` workload should stay near-flat as the
backlog grows; it is measured and reported rather than assumed.

Exit status is non-zero only when a correctness check fails (an order does not
complete or an HTTP request does not return 201); there is no speed threshold,
because CI hardware and developer machines differ.

Usage:
  python tools/benchmark_fleet.py
  python tools/benchmark_fleet.py --orders 5000 --api-requests 2000 --concurrency 8
  python tools/benchmark_fleet.py --quick
  python tools/benchmark_fleet.py --report /tmp/benchmark_report.json
"""
from __future__ import annotations

import argparse
import http.client
import json
import os
from collections import Counter
import platform
import sys
import threading
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_facility.api import OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.sim import FleetSimulator  # noqa: E402

from valtoryn_tooling.run_fleet_sim import build_fleet  # noqa: E402
MOVE_CAPABILITIES = ("navigation.autonomous", "traffic.route_following")
STATIONS = (
    ("pick_1", "drop_1"),
    ("pick_2", "drop_2"),
    ("pick_1", "drop_2"),
    ("pick_2", "drop_1"),
)


def order_request(index: int, pickup: str, dropoff: str) -> OrderRequest:
    return OrderRequest(
        order_id=f"bench-{index:06d}",
        idempotency_key=f"bench:{index:06d}:v1",
        task_type="move_pallet",
        required_capabilities=MOVE_CAPABILITIES,
        pickup_node=pickup,
        dropoff_node=dropoff,
    )


def percentile(values: list[float], fraction: float) -> float:
    """Nearest-rank percentile of a non-empty sample, in the sample's units."""
    if not values:
        raise ValueError("percentile of an empty sample")
    ordered = sorted(values)
    rank = max(0, min(len(ordered) - 1, int(round(fraction * len(ordered) + 0.5)) - 1))
    return ordered[rank]


def _result(workload: str, units: int, elapsed: float, **extra: Any) -> dict[str, Any]:
    return {
        "workload": workload,
        "units": units,
        "wall_seconds": round(elapsed, 6),
        "per_second": round(units / elapsed, 2) if elapsed > 0 else None,
        **extra,
    }


# ---- workloads ---------------------------------------------------------
def bench_intake(orders: int) -> dict[str, Any]:
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    start = time.perf_counter()
    for index in range(orders):
        pickup, dropoff = STATIONS[index % len(STATIONS)]
        coordinator.submit(order_request(index, pickup, dropoff), t=float(index))
    elapsed = time.perf_counter() - start
    return _result(
        "intake",
        orders,
        elapsed,
        orders_recorded=len(coordinator.orders),
        per_order_us=round(elapsed / orders * 1e6, 2),
    )


def bench_dispatch(orders: int) -> dict[str, Any]:
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    for index in range(orders):
        pickup, dropoff = STATIONS[index % len(STATIONS)]
        coordinator.submit(order_request(index, pickup, dropoff), t=0.0)
    start = time.perf_counter()
    started = coordinator.assign_pending(0.0)
    elapsed = time.perf_counter() - start
    rejected = sum(
        1 for order in coordinator.orders if order.state is OrderState.REJECTED
    )
    return _result(
        "dispatch",
        orders,
        elapsed,
        decisions_per_second=round(orders / elapsed, 2) if elapsed > 0 else None,
        orders_started=len(started),
        orders_pending=len(coordinator.pending_orders()),
        orders_rejected=rejected,
        robots=len(coordinator.robots),
    )


def bench_cycle(orders: int) -> dict[str, Any]:
    """N sequential lifecycles on one robot; fails if any order does not complete."""
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    completed = 0
    failures: list[str] = []
    start = time.perf_counter()
    for index in range(orders):
        pickup, dropoff = STATIONS[index % len(STATIONS)]
        t = float(index)
        coordinator.submit(order_request(index, pickup, dropoff), t)
        coordinator.assign_pending(t)
        active = coordinator.order(f"bench-{index:06d}")
        if active.state is not OrderState.IN_PROGRESS or active.robot_id is None:
            failures.append(f"{index}: order not in progress after dispatch")
            continue
        for node_id in active.route_nodes:
            coordinator.advance_to(active.robot_id, node_id, t)
        finished = coordinator.complete_route(active.robot_id, t)
        if finished is not None and finished.state is OrderState.COMPLETED:
            completed += 1
        else:
            failures.append(f"{index}: order did not complete")
    elapsed = time.perf_counter() - start
    return _result(
        "cycle",
        orders,
        elapsed,
        orders_completed=completed,
        per_order_us=round(elapsed / orders * 1e6, 2),
        failures=failures[:5],
    )


def bench_fleet(orders: int, max_sim_seconds: float) -> dict[str, Any]:
    """Closed-loop saturation run: a new order is released only when a robot is
    idle and nothing is queued, so completions measure what the fleet can
    finish. The baseline has no charging model, so the run ends with
    ``NO_ELIGIBLE_ROBOT`` denials once the energy budget is spent; those
    rejections are reported, and every submitted order must still be accounted
    for as completed or rejected."""
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    requests = [order_request(index, *STATIONS[index % len(STATIONS)]) for index in range(orders)]
    simulator = FleetSimulator(coordinator)
    issued = 0
    start = time.perf_counter()
    while simulator.time < max_sim_seconds:
        if issued >= orders and not coordinator.unfinished_orders():
            break
        simulator.step()
        while (
            issued < orders
            and not coordinator.pending_orders()
            and any(robot.available for robot in coordinator.robots.values())
        ):
            coordinator.submit(requests[issued], simulator.time)
            issued += 1
            coordinator.assign_pending(simulator.time)
    elapsed = time.perf_counter() - start
    report = simulator.report()
    completed = sum(
        1 for order in report["orders"] if order["state"] == OrderState.COMPLETED.value
    )
    rejected = sum(
        1 for order in report["orders"] if order["state"] == OrderState.REJECTED.value
    )
    stalled = sum(
        1
        for order in report["orders"]
        if order["state"] in (OrderState.PENDING.value, OrderState.IN_PROGRESS.value)
    )
    reasons = Counter(
        order["rejection_reason"]
        for order in report["orders"]
        if order["state"] == OrderState.REJECTED.value
    )
    sim_time = report["sim_time"]
    return _result(
        "fleet",
        completed,
        elapsed,
        orders_completed=completed,
        orders_submitted=len(report["orders"]),
        orders_rejected=rejected,
        orders_stalled=stalled,
        rejection_reasons=dict(sorted(reasons.items())),
        sim_seconds=sim_time,
        orders_per_sim_hour=round(completed / sim_time * 3600, 1) if sim_time else None,
        steps_per_second=round(len(report["events"]) / elapsed, 1) if elapsed else None,
        converged=not coordinator.unfinished_orders(),
        violations=len(report["violations"]),
    )


def bench_api(orders: int, concurrency: int) -> dict[str, Any]:
    """POST distinct orders over real loopback HTTP with persistent connections."""
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    service = OrderService(facility, coordinator, order_prefix="api")
    server = make_server(service, port=0)
    port = server.server_address[1]
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()

    per_client = max(1, orders // concurrency)
    total = per_client * concurrency
    latencies: list[float] = []
    errors: list[str] = []
    lock = threading.Lock()
    barrier = threading.Barrier(concurrency)

    def client(client_id: int) -> None:
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=60)
        local: list[float] = []
        try:
            barrier.wait()
            for index in range(per_client):
                pickup, dropoff = STATIONS[(client_id + index) % len(STATIONS)]
                body = json.dumps(
                    {
                        "task_type": "move_pallet",
                        "required_capabilities": list(MOVE_CAPABILITIES),
                        "pickup_node": pickup,
                        "dropoff_node": dropoff,
                    }
                )
                started = time.perf_counter()
                connection.request(
                    "POST",
                    "/api/v1/orders",
                    body,
                    {
                        "Content-Type": "application/json",
                        "Idempotency-Key": f"bench-api:{client_id}:{index}",
                    },
                )
                response = connection.getresponse()
                payload = response.read()
                local.append(time.perf_counter() - started)
                if response.status != 201:
                    with lock:
                        errors.append(f"{response.status}: {payload[:120]!r}")
        finally:
            connection.close()
            with lock:
                latencies.extend(local)

    threads = [
        threading.Thread(target=client, args=(client_id,), daemon=True)
        for client_id in range(concurrency)
    ]
    try:
        start = time.perf_counter()
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        elapsed = time.perf_counter() - start
    finally:
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=5)

    return _result(
        "api",
        total,
        elapsed,
        concurrency=concurrency,
        http_status_errors=errors[:5],
        p50_ms=round(percentile(latencies, 0.50) * 1e3, 3) if latencies else None,
        p95_ms=round(percentile(latencies, 0.95) * 1e3, 3) if latencies else None,
        p99_ms=round(percentile(latencies, 0.99) * 1e3, 3) if latencies else None,
        orders_recorded=len(coordinator.orders),
    )


# ---- reporting ---------------------------------------------------------
def summarize(report: dict[str, Any]) -> list[str]:
    """Human-readable lines from the report plus any correctness failures."""
    problems: list[str] = []
    rows: list[str] = []
    for result in report["results"]:
        workload = result["workload"]
        if workload == "intake":
            rows.append(
                f"intake          {result['units']:>6} orders submitted   "
                f"{result['per_second']:>10.0f} orders/s   "
                f"{result['per_order_us']:>7.1f} us/order"
            )
            if result["orders_recorded"] != result["units"]:
                problems.append(f"intake recorded {result['orders_recorded']} of {result['units']}")
        elif workload == "dispatch":
            rows.append(
                f"dispatch        {result['units']:>6} orders to match   "
                f"{result['decisions_per_second']:>10.0f} decisions/s   "
                f"started={result['orders_started']} pending={result['orders_pending']} "
                f"rejected={result['orders_rejected']}"
            )
            accounted = (
                result["orders_started"]
                + result["orders_pending"]
                + result["orders_rejected"]
            )
            if accounted != result["units"]:
                problems.append(
                    f"dispatch accounted for {accounted} of {result['units']} orders"
                )
        elif workload == "cycle":
            rows.append(
                f"cycle           {result['units']:>6} lifecycles     "
                f"{result['per_second']:>10.0f} orders/s   "
                f"{result['per_order_us']:>7.1f} us/order   "
                f"completed={result['orders_completed']}"
            )
            if result["orders_completed"] != result["units"]:
                problems.append(
                    f"cycle completed {result['orders_completed']} of {result['units']}"
                )
            if result.get("failures"):
                problems.append(f"cycle failures: {result['failures']}")
        elif workload == "fleet":
            rejected = result["orders_rejected"]
            reasons = result.get("rejection_reasons") or {}
            suffix = ""
            if rejected:
                suffix = "  rejected=" + str(rejected) + " (" + ", ".join(
                    f"{reason}x{count}" for reason, count in reasons.items()
                ) + ")"
            rows.append(
                f"fleet           {result['units']:>6} orders completed "
                f"{result['per_second']:>10.0f} orders/s wall   "
                f"{result['orders_per_sim_hour']:>8.1f} orders/sim-hour   "
                f"sim={result['sim_seconds']:.1f}s"
                f"{suffix}"
            )
            if not result["converged"] or result["violations"]:
                problems.append(
                    f"fleet workload did not converge cleanly: converged="
                    f"{result['converged']} violations={result['violations']}"
                )
            # Every submitted order must be accounted for. Rejections are the
            # measured saturation behaviour (the baseline has no charging, so a
            # closed loop eventually exhausts the fleet's energy budget); an
            # order still pending or in progress at the end means it stalled.
            accounted = result["orders_completed"] + rejected
            if accounted != result["orders_submitted"]:
                problems.append(
                    f"fleet accounted for {accounted} of "
                    f"{result['orders_submitted']} submitted orders "
                    f"(completed={result['orders_completed']}, "
                    f"rejected={rejected}, stalled={result.get('orders_stalled')})"
                )
        elif workload == "api":
            rows.append(
                f"api             {result['units']:>6} POST /orders    "
                f"{result['per_second']:>10.0f} req/s   "
                f"p50={result['p50_ms']:.2f}ms p95={result['p95_ms']:.2f}ms "
                f"p99={result['p99_ms']:.2f}ms c={result['concurrency']}"
            )
            if result["http_status_errors"]:
                problems.append(f"api errors: {result['http_status_errors']}")
    return rows + ([f"FAILURE: {problem}" for problem in problems])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--orders", type=int, default=2000, help="intake/dispatch orders")
    parser.add_argument("--fleet-orders", type=int, default=40, help="orders in the fleet simulation")
    parser.add_argument("--api-requests", type=int, default=1000, help="HTTP order requests")
    parser.add_argument("--concurrency", type=int, default=8, help="concurrent HTTP clients")
    parser.add_argument(
        "--sizes",
        default="250,1000,4000",
        help="comma-separated order counts for the lifecycle workload",
    )
    parser.add_argument("--max-sim-seconds", type=float, default=100000.0)
    parser.add_argument(
        "--report",
        type=Path,
        default=ROOT / "generated" / "benchmark_report.json",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="small sizes for smoke runs (CI), not for published numbers",
    )
    args = parser.parse_args(argv)

    sizes = [int(value) for value in args.sizes.split(",") if value.strip()]
    if args.quick:
        args.orders = 200
        args.fleet_orders = 12
        args.api_requests = 200
        args.concurrency = 4
        sizes = [100]

    if args.orders < 1 or args.fleet_orders < 1 or args.api_requests < 1:
        parser.error("order counts must be positive")
    if args.concurrency < 1:
        parser.error("--concurrency must be positive")

    started = time.perf_counter()
    results = [bench_intake(args.orders), bench_dispatch(args.orders)]
    results.extend(bench_cycle(size) for size in sizes)
    results.append(bench_fleet(args.fleet_orders, args.max_sim_seconds))
    results.append(bench_api(args.api_requests, args.concurrency))
    total_seconds = time.perf_counter() - started

    report = {
        "host": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "machine": platform.machine(),
            "cpu_count": os.cpu_count(),
        },
        "parameters": {
            "orders": args.orders,
            "fleet_orders": args.fleet_orders,
            "api_requests": args.api_requests,
            "concurrency": args.concurrency,
            "sizes": sizes,
            "quick": args.quick,
        },
        "results": results,
        "total_wall_seconds": round(total_seconds, 3),
        "notes": [
            "Single-process wall-clock measurement of the coordinator and its "
            "stdlib HTTP binding; no robot, ROS 2, Gazebo, DDS or Wi-Fi is involved.",
            "Coordinator lookups use the order-id index, so per-order cost does not grow with backlog size.",
            "No speed threshold is asserted; CI hardware differs from developer hosts.",
        ],
    }

    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    lines = summarize(report)
    print(f"host: {report['host']['platform']} / Python {report['host']['python']}")
    for line in lines:
        print(line)
    print(f"total wall time {total_seconds:.2f}s; report written to {args.report}")
    return 0 if not any(line.startswith("FAILURE:") for line in lines) else 1


if __name__ == "__main__":
    sys.exit(main())
