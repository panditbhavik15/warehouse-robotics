#!/usr/bin/env python3
"""Export a VDA 5050-aligned vehicle factsheet for a robot config.

Usage::

    python tools/export_factsheet.py config/robots/ref-amr-diff-v1.yaml \
        --serial SN-001 --out factsheet.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_facility.exporters import vehicle_factsheet  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--manufacturer", default="valtoryn")
    parser.add_argument("--serial", default="")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)

    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    manifests = {}
    for mod in cfg.get("modules", []):
        mpath = ROOT / "modules" / mod["type"] / "manifest.yaml"
        manifests[mod.get("instance", mod["type"])] = yaml.safe_load(
            mpath.read_text(encoding="utf-8")
        )

    doc = vehicle_factsheet(
        cfg, manifests, manufacturer=args.manufacturer, serial_number=args.serial
    )
    text = json.dumps(doc, indent=2) + "\n"
    if args.out:
        args.out.write_text(text, encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
