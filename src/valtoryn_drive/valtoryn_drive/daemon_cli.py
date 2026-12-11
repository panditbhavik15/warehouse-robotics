#!/usr/bin/env python3
"""CLI entry point for the Valtoryn drive daemon.

Examples:
  # HIL / development: two virtual drives on an in-process bus
  python -m valtoryn_drive.daemon_cli \
      --bus virtual --joint wheel_left:2 --joint wheel_right:3 \
      --listen 127.0.0.1:7700

  # Physical bring-up (requires python-can, a configured CAN interface, and a
  # filled-in EDS mapping). Implemented but not yet run against a real drive:
  # see docs/engineering/CAN_BENCH_VALIDATION.md.
  python -m valtoryn_drive.daemon_cli \
      --bus socketcan:can0 --bitrate 500000 \
      --eds config/drives/ref-amr-diff-v1.yaml

On ``socketcan`` the daemon is the CiA 402 master of the real drives: joint
names, node ids, PDO mapping and heartbeat/node-guard deadlines come from the
``--eds`` file. On ``virtual`` it keeps hosting simulated slave drives.
"""
from __future__ import annotations

import argparse
import sys

from .daemon import DriveDaemon
from .eds import load_eds_file


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Valtoryn drive daemon")
    parser.add_argument(
        "--bus",
        default="virtual",
        help="bus spec: 'virtual[:name]' (default) or 'socketcan:IFACE'; a socketcan bus "
        "additionally needs --allow-unvalidated-physical-bus",
    )
    parser.add_argument(
        "--bitrate", type=int, default=500_000, help="reserved for a future physical CAN adapter; unused on virtual bus"
    )
    parser.add_argument(
        "--joint",
        action="append",
        default=[],
        metavar="NAME:NODE_ID[:MAX_VEL]",
        help="actuated joint = CAN node; repeatable",
    )
    parser.add_argument(
        "--listen",
        default="127.0.0.1:7700",
        help="TCP endpoint (loopback by default; the endpoint has no authentication)",
    )
    parser.add_argument(
        "--allow-remote",
        action="store_true",
        help="permit --listen on a non-loopback address (unauthenticated endpoint: "
        "isolated network only)",
    )
    parser.add_argument(
        "--period", type=float, default=0.01, help="control period, seconds"
    )
    parser.add_argument(
        "--allow-unvalidated-physical-bus",
        action="store_true",
        help="permit a non-virtual bus. The physical CiA 402 master has never "
        "been run against a real drive; use only for supervised bench bring-up "
        "with a hardware stop in reach",
    )
    parser.add_argument(
        "--allow-placeholder-eds",
        action="store_true",
        help="permit a physical bus with placeholder (model 'unconfigured') drive "
        "EDS mappings; unsafe for driving a real drive",
    )
    parser.add_argument(
        "--command-timeout",
        type=float,
        default=0.5,
        help="seconds without a 'command' before non-zero velocity targets are "
        "forced to zero (0 disables; bench use only)",
    )
    parser.add_argument(
        "--eds",
        default=None,
        help="per-drive EDS mapping file (PDO layout, scaling, heartbeat/guard)",
    )
    args = parser.parse_args(argv)

    eds = load_eds_file(args.eds) if args.eds else None
    if not args.joint and not eds:
        parser.error("at least one --joint NAME:NODE_ID or an --eds file is required")

    joints = DriveDaemon.parse_joints(args.joint) if args.joint else None
    daemon = DriveDaemon(
        bus_spec=args.bus,
        joints=joints,
        control_period=args.period,
        bitrate=args.bitrate,
        eds=eds,
        command_timeout=args.command_timeout,
        allow_physical_bus=args.allow_unvalidated_physical_bus,
        allow_placeholder_eds=args.allow_placeholder_eds,
    )
    daemon.start_control_loop()
    host, _, port = args.listen.rpartition(":")
    host = host or "127.0.0.1"
    try:
        daemon.serve_forever(host, int(port), allow_remote=args.allow_remote)
    except KeyboardInterrupt:
        pass
    finally:
        daemon.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
