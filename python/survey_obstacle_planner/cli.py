"""Command-line interface for survey-obstacle-planner."""

from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path

from .formats import DJI_DRONE_PROFILES, convert_mission, export_qgc_plan, route_mission
from .i18n import SUPPORTED_LANGUAGES
from .models import EntryLocation
from .planner import CAMERA_PRESETS, compute_camera_footprint


def _parse_vertex_offsets(raw: str) -> list[float]:
    parts = [p.strip() for p in raw.split(",") if p.strip()]
    return [float(p) for p in parts]


def _add_common_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("input", help="Input mission file (.plan, .kml, .geojson, .waypoints)")
    parser.add_argument("-o", "--output", help="Output file path (format inferred from extension if --to omitted)")
    parser.add_argument("--from", dest="input_format", help="Explicit input format (plan, kml, geojson, waypoints)")
    parser.add_argument("--to", dest="output_format", help="Output format (plan, kml, kmz, geojson, waypoints, gpx, csv)")
    parser.add_argument(
        "--camera",
        choices=sorted(CAMERA_PRESETS.keys()),
        default=None,
        help="Camera preset to auto-compute spacing & trigger distance from altitude and overlaps",
    )
    parser.add_argument("--front-overlap", type=float, default=80.0, help="Camera front overlap %% (default: 80)")
    parser.add_argument("--side-overlap", type=float, default=70.0, help="Camera side overlap %% (default: 70)")
    parser.add_argument(
        "--max-flight-time",
        type=float,
        default=None,
        help="Split mission into multiple batteries with this max flight duration in minutes",
    )
    parser.add_argument(
        "--battery-reserve",
        type=float,
        default=20.0,
        help="Battery safety reserve percentage when splitting (default: 20)",
    )
    parser.add_argument(
        "--dji-drone",
        choices=sorted(DJI_DRONE_PROFILES.keys()),
        default="mavic3e",
        help="DJI drone/payload profile for .kmz WPML export (default: mavic3e)",
    )
    parser.add_argument("--angle", type=float, default=None, help="Grid angle in degrees")
    parser.add_argument("--spacing", type=float, default=None, help="Transect spacing in meters")
    parser.add_argument("--clearance", type=float, default=None, help="Obstacle clearance in meters (default: 2.0)")
    parser.add_argument("--inset", type=float, default=None, help="Survey boundary inward inset in meters")
    parser.add_argument(
        "--vertex-offsets",
        default=None,
        help="Comma-separated per-corner shrink (+m) / expand (-m) offsets, e.g. '10,0,-5,0'",
    )
    parser.add_argument("--turnaround", type=float, default=None, help="Turnaround distance in meters")
    parser.add_argument("--altitude", type=float, default=None, help="Flight altitude in meters")
    parser.add_argument("--entry", type=int, choices=(0, 1, 2, 3), default=None, help="Entry corner (0=TL,1=TR,2=BL,3=BR)")
    parser.add_argument("--start-vertex", type=int, default=None, help="0-based survey polygon corner index to start from")
    parser.add_argument("--clear-start-vertex", action="store_true", help="Clear any pinned survey start corner")
    parser.add_argument(
        "--auto-optimize",
        action="store_true",
        help="Automatically find the grid angle (and entry corner) minimizing total flight distance",
    )
    parser.add_argument("--refly90", action="store_true", default=None, help="Enable 90-degree cross-grid refly")
    parser.add_argument("--no-2opt", action="store_true", help="Disable 2-Opt route shortening")
    parser.add_argument(
        "--free-endpoints",
        action="store_true",
        help="Let the route around obstacles start and end at any survey line",
    )
    parser.add_argument(
        "--lang",
        choices=SUPPORTED_LANGUAGES,
        default=None,
        help=f"Output label/error language ({', '.join(SUPPORTED_LANGUAGES)})",
    )


def _extract_overrides(args: argparse.Namespace) -> dict:
    overrides: dict = {}
    if args.camera is not None:
        fp = compute_camera_footprint(
            preset=args.camera,
            altitude=args.altitude if args.altitude is not None else 30.0,
            front_overlap=args.front_overlap,
            side_overlap=args.side_overlap,
        )
        if args.spacing is None:
            overrides["spacing"] = fp.spacing
        overrides["trigger_distance"] = fp.trigger_distance
    if args.angle is not None:
        overrides["grid_angle"] = args.angle
    if args.spacing is not None:
        overrides["spacing"] = args.spacing
    if args.clearance is not None:
        overrides["clearance"] = args.clearance
    if args.inset is not None:
        overrides["boundary_inset"] = args.inset
    if args.vertex_offsets is not None:
        overrides["vertex_offsets"] = _parse_vertex_offsets(args.vertex_offsets)
    if args.turnaround is not None:
        overrides["turnaround_distance"] = args.turnaround
    if args.altitude is not None:
        overrides["altitude"] = args.altitude
    if args.entry is not None:
        overrides["entry_point"] = EntryLocation(args.entry)
    if args.start_vertex is not None:
        overrides["start_vertex_index"] = args.start_vertex
    if args.clear_start_vertex:
        overrides["clear_start_vertex"] = True
    if args.auto_optimize:
        overrides["auto_optimize"] = True
    if args.refly90:
        overrides["refly_90_degrees"] = True
    if args.no_2opt:
        overrides["optimize_order"] = False
    if args.free_endpoints:
        overrides["free_endpoints"] = True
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
                output_path=None if (args.max_flight_time is not None or fmt == "kmz") else args.output,
                **overrides,
            )
            if not routed.ok:
                print(f"Error ({routed.result.error_code}): {routed.result.error}", file=sys.stderr)
                return 2
            split_res = None
            if args.max_flight_time is not None:
                split_res = routed.split_by_battery(
                    max_flight_time_sec=args.max_flight_time * 60.0,
                    reserve_percent=args.battery_reserve,
                )
                if not split_res.ok:
                    print("Battery budget exceeded. Review time, reserve and Home.", file=sys.stderr)
                    return 2
                target = (fmt or Path(args.output or "").suffix.lstrip(".")).lower()
                if split_res.battery_count > 1 and target in {"plan", "qgc"} and args.output:
                    from zipfile import ZipFile

                    output = Path(args.output).with_suffix(".zip")
                    with ZipFile(output, "w") as archive:
                        for part in split_res.missions:
                            archive.writestr(f"battery-{part.index}.plan", export_qgc_plan(part.result, routed.mission))
                    print(f"Saved {split_res.battery_count} plans to {output}")
                    return 0
            if args.output:
                out_path = Path(args.output)
                if split_res is not None or fmt == "kmz" or out_path.suffix.lower() == ".kmz":
                    routed.save(
                        out_path,
                        fmt=fmt,
                        drone_profile=args.dji_drone,
                        battery_missions=split_res.missions if split_res and split_res.ok else None,
                    )
                stats = routed.stats
                assert stats is not None
                opt_note = f", optimal angle {routed.optimal_angle:.0f}°" if routed.auto_optimized and routed.optimal_angle is not None else ""
                bat_note = f", {split_res.battery_count} batteries" if split_res and split_res.ok else ""
                print(
                    f"Saved {out_path} ({routed.output_format or out_path.suffix.lstrip('.')}) — "
                    f"{stats.transect_count} transects, {stats.waypoint_count} waypoints, "
                    f"{stats.total_distance:.1f} m total (coverage {stats.coverage_distance:.1f} m{opt_note}{bat_note})"
                )
            elif routed.content is not None:
                if isinstance(routed.content, bytes):
                    sys.stdout.buffer.write(routed.content)
                else:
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
            elif isinstance(content, bytes):
                sys.stdout.buffer.write(content)
            else:
                sys.stdout.write(content)
            return 0
    except (OSError, ValueError, KeyError, TypeError, ET.ParseError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
