#!/usr/bin/env python3
"""Serve the WMS-facing order API skeleton over the reference facility.

Wraps `valtoryn_facility.api.OrderService` in its stdlib HTTP server, using the
same reference fleet and facility the coordination simulation uses. This is a
development/demonstration surface for the order contract (FR-F7): in-memory
state, no authentication, no TLS, loopback by default. It is not a production
fleet-control service.

Order progress over HTTP follows the robot-gateway callbacks:

    POST /api/v1/orders                 submit (Idempotency-Key required)
    POST /api/v1/dispatch               dispatch whatever can start now
    POST /api/v1/robots/{id}/position   reached a node on the reserved route
    POST /api/v1/robots/{id}/completed  route finished
    POST /api/v1/orders/{id}/outcome    pick/drop confirmed, failed or ambiguous
    POST /api/v1/orders/{id}/verification   resolve an ambiguous outcome

Usage:
  python tools/serve_fleet_api.py
  python tools/serve_fleet_api.py --port 9000 --facility facilities/warehouse_ref.yaml
  python tools/serve_fleet_api.py --quiet
  python tools/serve_fleet_api.py --self-check --port 0  # serve, GET /health, exit

Then, for example:
  curl -s -X POST http://127.0.0.1:8080/api/v1/orders \
    -H 'Idempotency-Key: wms:3001:v1' -H 'Content-Type: application/json' \
    -d '{"order_id":"move-3001","task_type":"move_pallet",
         "required_capabilities":["navigation.autonomous","traffic.route_following"],
         "pickup_node":"pick_1","dropoff_node":"drop_1"}'
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from valtoryn_facility.api import (  # noqa: E402
    API_PREFIX,
    FleetApiServer,
    OrderService,
    load_credentials_file,
    make_server,
    stderr_log,
)
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.state_io import load_state  # noqa: E402

from run_fleet_sim import build_fleet  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="bind address (default loopback)")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--facility", type=Path, default=None, help="facility document to serve")
    parser.add_argument(
        "--state-file",
        type=Path,
        default=None,
        help="persist coordinator state to this JSON file and reload it on start",
    )
    parser.add_argument("--quiet", action="store_true", help="do not log each request")
    parser.add_argument(
        "--token",
        default=None,
        help="DEPRECATED: bearer token on the command line leaks via the "
        "process list — use VALTORYN_API_TOKEN or --token-file instead",
    )
    parser.add_argument(
        "--token-file",
        type=Path,
        default=None,
        help="file containing the bearer token (first line, whitespace-trimmed)",
    )
    parser.add_argument(
        "--credentials-file",
        type=Path,
        default=None,
        help="JSON file of named credentials and scopes "
        '({"credentials": [{"name", "token", "scopes"}]}); replaces --token',
    )
    parser.add_argument("--cert", type=Path, default=None, help="TLS certificate file")
    parser.add_argument("--key", type=Path, default=None, help="TLS private key file")
    parser.add_argument(
        "--rate-limit",
        type=float,
        default=None,
        help="max requests/second per client (token bucket); omit to disable",
    )
    parser.add_argument(
        "--rate-limit-file",
        type=Path,
        default=None,
        help="persist rate-limit buckets to this JSON file (requires --rate-limit)",
    )
    parser.add_argument(
        "--audit-log",
        type=Path,
        default=None,
        help="append a JSON line per request to this file",
    )
    parser.add_argument(
        "--server-clock-only",
        action="store_true",
        help="reject client-supplied 'time' fields; use the service clock "
        "(recommended whenever clients are not fully trusted)",
    )
    parser.add_argument(
        "--allow-unchecksummed-state",
        action="store_true",
        help="one-time migration: accept a --state-file written before state "
        "checksums existed (it is re-written with a checksum on the next save)",
    )
    parser.add_argument(
        "--max-terminal-orders",
        type=int,
        default=None,
        help="retention: keep at most this many finished orders (and their "
        "idempotency keys); default keeps everything",
    )
    parser.add_argument(
        "--self-check",
        action="store_true",
        help="serve briefly, request /health over loopback, then exit",
    )
    args = parser.parse_args(argv)

    token = args.token
    if args.token:
        print(
            "WARNING: --token exposes the secret in the process list; "
            "prefer VALTORYN_API_TOKEN or --token-file",
            file=sys.stderr,
        )
    if token is None:
        token = os.environ.get("VALTORYN_API_TOKEN") or None
    if args.token_file is not None:
        token = args.token_file.read_text(encoding="utf-8").splitlines()[0].strip()
    if args.token and args.token_file:
        print("ERROR: use either --token or --token-file, not both", file=sys.stderr)
        return 1
    credentials = None
    if args.credentials_file is not None:
        if token is not None:
            print(
                "ERROR: use either --credentials-file or a single bearer token, not both",
                file=sys.stderr,
            )
            return 1
        try:
            credentials = load_credentials_file(args.credentials_file)
        except ValueError as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 1
    if (args.cert is None) != (args.key is None):
        print("ERROR: --cert and --key must be given together", file=sys.stderr)
        return 1

    facility = load_facility(args.facility)
    if args.state_file is not None and args.state_file.exists():
        coordinator = load_state(
            facility,
            args.state_file,
            allow_unchecksummed=args.allow_unchecksummed_state,
        )
        print(f"restored coordinator state from {args.state_file}")
    else:
        coordinator = FleetCoordinator(facility, build_fleet())
    service = OrderService(
        facility,
        coordinator,
        state_path=str(args.state_file) if args.state_file else None,
        allow_client_time=not args.server_clock_only,
        max_terminal_orders=args.max_terminal_orders,
    )

    try:
        server = make_server(
            service,
            host=args.host,
            port=args.port,
            log=None if args.quiet else stderr_log,
            auth_token=token,
            certfile=str(args.cert) if args.cert else None,
            keyfile=str(args.key) if args.key else None,
            rate_limit=args.rate_limit,
            rate_limit_path=args.rate_limit_file,
            audit_log_path=args.audit_log,
            credentials=credentials,
        )
    except OSError as exc:
        print(f"ERROR: cannot bind {args.host}:{args.port}: {exc}", file=sys.stderr)
        return 1

    if args.self_check:
        return _self_check(server)

    host, port = server.server_address[:2]
    print(f"facility : {facility.name} (map version {facility.facility_map_version})")
    print(f"robots   : {', '.join(sorted(coordinator.robots))}")
    scheme = "https" if args.cert else "http"
    print(f"listening: {scheme}://{host}:{port}{API_PREFIX}")
    if credentials:
        described = ", ".join(
            f"{c.name} ({' '.join(sorted(c.scopes))})" for c in credentials
        )
        print(f"auth     : credentials {described} (except /health)")
    elif token:
        print("auth     : bearer token required (except /health)")
    if args.cert:
        print(f"tls      : {args.cert} / {args.key}")
    print("endpoints: /health /facility /orders /orders/{id} /orders/{id}/outcome")
    print("           /orders/{id}/verification /dispatch /robots /robots/{id}")
    print("           /robots/{id}/position /robots/{id}/completed")
    print("           /robots/{id}/connectivity /snapshot")
    print("state is in-memory only; this is a development surface, not a service contract")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nshutting down")
    finally:
        server.server_close()
    return 0


def _self_check(server: FleetApiServer) -> int:
    """Serve on loopback, request /health, and report the real response code."""
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        host, port = server.server_address[:2]
        url = f"http://{host}:{port}{API_PREFIX}/health"
        with urllib.request.urlopen(url, timeout=10) as response:
            payload = json.loads(response.read())
            status = response.status
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)
    print(f"self-check: GET {API_PREFIX}/health -> {status} ({payload.get('status')})")
    return 0 if status == 200 and payload.get("status") == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
