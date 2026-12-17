"""Command-line interface for survey-obstacle-planner."""

from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path

from .formats import convert_mission, route_mission


def _add_common_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("input", help="Input mission file (.plan, .kml, .geojson, .waypoints)")
    parser.add_argument("-o", "--output", help="Output file path (format inferred from extension if --to omitted)")
    parser.add_argument("--from", dest="input_format", help="Explicit input format (plan, kml, geojson, waypoints)")
    parser.add_argument("--to", dest="output_format", help="Output format (plan, kml, geojson, waypoints, gpx, csv)")
    parser.add_argument("--angle", type=float, default=None, help="Grid angle in degrees")
    parser.add_argument("--spacing", type=float, default=None, help="Transect spacing in meters")
    parser.add_argument("--clearance", type=float, default=None, help="Obstacle clearance in meters (default: 2.0)")
    parser.add_argument("--inset", type=float, default=None, help="Survey boundary inward inset in meters")
    parser.add_argument("--turnaround", type=float, default=None, help="Turnaround distance in meters")
    parser.add_argument("--altitude", type=float, default=None, help="Flight altitude in meters")
    parser.add_argument("--start-vertex", type=int, default=None, help="0-based survey polygon corner index to start from")
    parser.add_argument("--refly90", action="store_true", default=None, help="Enable 90-degree cross-grid refly")
    parser.add_argument("--no-2opt", action="store_true", help="Disable 2-Opt route shortening")
    parser.add_argument("--lang", choices=("en", "tr"), default=None, help="Output label/error language")


def _extract_overrides(args: argparse.Namespace) -> dict:
    overrides: dict = {}
    if args.angle is not None:
        overrides["grid_angle"] = args.angle
    if args.spacing is not None:
        overrides["spacing"] = args.spacing
    if args.clearance is not None:
        overrides["clearance"] = args.clearance
    if args.inset is not None:
        overrides["boundary_inset"] = args.inset
    if args.turnaround is not None:
        overrides["turnaround_distance"] = args.turnaround
    if args.altitude is not None:
        overrides["altitude"] = args.altitude
    if args.start_vertex is not None:
        overrides["start_vertex_index"] = args.start_vertex
    if args.refly90:
        overrides["refly_90_degrees"] = True
    if args.no_2opt:
        overrides["optimize_order"] = False
    if args.lang is not None:
        overrides["lang"] = args.lang
    return overrides


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="survey-obstacle-planner",
        description="Obstacle-avoiding UAV survey mission planner and format converter.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_route = sub.add_parser("route", help="Re-route a mission around exclusion obstacles and export it")
    _add_common_options(p_route)

    p_convert = sub.add_parser("convert", help="Convert a mission between standard formats (with optional re-routing)")
    _add_common_options(p_convert)
    p_convert.add_argument("--no-reroute", action="store_true", help="Skip obstacle avoidance during conversion")

    args = parser.parse_args(argv)
    overrides = _extract_overrides(args)

    try:
        if args.command == "route":
            fmt = args.output_format
            if fmt is None and not args.output:
                fmt = "kml"
            routed = route_mission(
                args.input,
                input_format=args.input_format,
                output_format=fmt,
                output_path=args.output,
                **overrides,
            )
            if not routed.ok:
                print(f"Error ({routed.result.error_code}): {routed.result.error}", file=sys.stderr)
                return 2
            if args.output:
                stats = routed.stats
                assert stats is not None
                print(
                    f"Saved {Path(args.output)} ({routed.output_format}) — "
                    f"{stats.transect_count} transects, {stats.waypoint_count} waypoints, "
                    f"{stats.total_distance:.1f} m total (coverage {stats.coverage_distance:.1f} m)"
                )
            elif routed.content is not None:
                sys.stdout.write(routed.content)
            return 0

        if args.command == "convert":
            fmt = args.output_format
            if fmt is None:
                if args.output:
                    fmt = Path(args.output).suffix.lstrip(".")
                else:
                    parser.error("Provide --to <format> or -o <output_file>.")
            content = convert_mission(
                args.input,
                to_format=fmt,
                input_format=args.input_format,
                output_path=args.output,
                reroute=not args.no_reroute,
                **overrides,
            )
            if args.output:
                print(f"Converted {args.input} -> {args.output} ({fmt})")
            else:
                sys.stdout.write(content)
            return 0
    except (OSError, ValueError, KeyError, TypeError, ET.ParseError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
