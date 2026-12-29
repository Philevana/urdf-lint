"""Command-line interface: ``python -m urdf_lint robot.urdf [--json] [--strict]``."""

from __future__ import annotations

import argparse
import json
import sys

from .checker import check_file


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="urdf-lint",
        description="Catch common URDF mistakes before your simulator does.")
    parser.add_argument("files", nargs="+", help="URDF file(s) to check")
    parser.add_argument("--json", action="store_true", help="Output issues as JSON")
    parser.add_argument("--strict", action="store_true",
                        help="Treat warnings as failures too")
    parser.add_argument("--profile", choices=["mujoco", "isaac"],
                        help="Also run simulator-readiness checks")
    parser.add_argument("--package", action="append", default=[],
                        metavar="NAME=PATH",
                        help="Map a ROS package name to a directory for "
                             "package:// mesh and $(find ...) resolution "
                             "(repeatable)")
    args = parser.parse_args(argv)
    package_map = {}
    for item in args.package:
        if "=" not in item:
            parser.error(f"--package expects NAME=PATH, got '{item}'")
        name, _, path = item.partition("=")
        package_map[name] = path

    report: dict[str, list[dict]] = {}
    failed = False
    for path in args.files:
        try:
            issues = check_file(path, package_map=package_map or None, profile=args.profile)
        except OSError as exc:
            print(f"{path}: cannot read file ({exc})", file=sys.stderr)
            failed = True
            continue
        report[path] = [issue.to_dict() for issue in issues]
        for issue in issues:
            if issue.severity == "error" or args.strict:
                failed = True
            if not args.json:
                print(f"{path}: {issue.severity.upper()} [{issue.code}] {issue.message}")
        if not issues and not args.json:
            print(f"{path}: OK")

    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
