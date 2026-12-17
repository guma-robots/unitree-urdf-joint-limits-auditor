"""Command-line interface for Unitree URDF Joint Limits & Inertia Auditor."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import List, Optional

from .auditor import audit_urdf_file, audit_urdf_text, build_demo_urdf


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="unitree-urdf-audit",
        description="Zero-dependency static URDF joint limit, inertia & topology linter for Unitree robots.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_audit = sub.add_parser("audit", help="Audit an existing URDF XML file.")
    p_audit.add_argument("--input", "-i", required=True, help="Path to .urdf XML file.")
    p_audit.add_argument(
        "--strict-naming",
        action="store_true",
        help="Warn when link or joint names violate lowercase snake_case.",
    )
    p_audit.add_argument(
        "--strict",
        action="store_true",
        help="Exit non-zero on WARN as well as REJECT.",
    )
    p_audit.add_argument("--format", choices=["text", "json"], default="text")
    p_audit.add_argument("--out", help="Optional output file path.")

    p_demo = sub.add_parser("demo", help="Run self-check on a built-in valid 2-link Unitree-style URDF.")
    p_demo.add_argument("--format", choices=["text", "json"], default="text")
    p_demo.add_argument("--out", help="Optional output file path.")
    return parser


def _emit(payload: str, out_path: Optional[str]) -> None:
    if out_path:
        dest = Path(out_path)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(payload + "\n", encoding="utf-8")
    else:
        print(payload)


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    try:
        if args.command == "demo":
            report = audit_urdf_text(build_demo_urdf())
            strict_fail = False
        else:
            report = audit_urdf_file(args.input, strict_snake_case=args.strict_naming)
            strict_fail = bool(args.strict and report.status == "WARN")
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    output = json.dumps(report.to_dict(), indent=2, ensure_ascii=False) if args.format == "json" else report.to_text()
    _emit(output, getattr(args, "out", None))

    if report.status == "REJECT" or strict_fail:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
