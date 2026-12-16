"""Command-line interface.

    lidar-plan swath --agl 120 --fov 70
    lidar-plan density --prr 240000 --speed 10 --agl 120 --fov 70 --sidelap 0.3
    lidar-plan plan --spec mission.json [--format json]
    lidar-plan scanners
    lidar-plan quality --density 8
    lidar-plan export --spec mission.json --format geojson --out lines.geojson
      --origin-lat 23.81 --origin-lon 90.41 [--heading 0]

A mission spec file is JSON with the MissionSpec fields: scanner, agl_m,
speed_mps, sidelap, area_width_m, area_length_m, and optionally name,
prr_hz, max_flight_time_min, turn_time_s, bytes_per_point,
target_quality_level. See examples/dhaka_lidar_plan.json.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .export import lines_to_csv, lines_to_geojson, plan_to_mission_planner_json
from .geometry import (
    aggregate_density_pts_m2,
    line_spacing_m,
    nominal_pulse_spacing_m,
    single_pass_density_pts_m2,
    slant_range_edge_m,
    swath_width_m,
)
from .plan import plan_from_dict, plan_to_dict
from .quality import QUALITY_LEVELS, best_density_level
from .scanners import list_scanners, scanner


def _load_spec(path: str) -> dict:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        print(f"error: no such file: {path}", file=sys.stderr)
        raise SystemExit(2) from None
    except json.JSONDecodeError as exc:
        print(f"error: {path} is not valid JSON: {exc}", file=sys.stderr)
        raise SystemExit(2) from None


def _cmd_swath(args: argparse.Namespace) -> int:
    swath = swath_width_m(args.agl, args.fov)
    print(f"swath width: {swath:.1f} m")
    print(f"line spacing at {args.sidelap:.0%} sidelap: {line_spacing_m(swath, args.sidelap):.1f} m")
    print(f"slant range at swath edge: {slant_range_edge_m(args.agl, args.fov):.1f} m")
    return 0


def _cmd_density(args: argparse.Namespace) -> int:
    swath = swath_width_m(args.agl, args.fov)
    single = single_pass_density_pts_m2(args.prr, args.speed, swath)
    aggregate = aggregate_density_pts_m2(args.prr, args.speed, swath, args.sidelap)
    nps = nominal_pulse_spacing_m(aggregate)
    level = best_density_level(aggregate)
    print(f"swath width: {swath:.1f} m")
    print(f"single-pass density: {single:.2f} pts/m2")
    print(f"aggregate density: {aggregate:.2f} pts/m2")
    print(f"nominal pulse spacing: {nps:.3f} m")
    print(f"best USGS 3DEP quality level (density only): {level or 'none'}")
    return 0


def _cmd_plan(args: argparse.Namespace) -> int:
    spec = _load_spec(args.spec)
    try:
        plan = plan_from_dict(spec)
    except (ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    data = plan_to_dict(plan)
    if args.format == "json":
        print(json.dumps(data, indent=2))
        return 0
    print(f"{plan.name}: {plan.scanner_name} at {plan.agl_m:.0f} m AGL, {plan.speed_mps:.1f} m/s")
    print(f"swath {plan.swath_m:.1f} m, line spacing {plan.line_spacing_m:.1f} m, {plan.n_lines} lines")
    print(
        f"flight distance {plan.flight_distance_m / 1000:.2f} km, "
        f"total time {plan.total_time_s / 60:.1f} min "
        f"({plan.time_on_line_s / 60:.1f} min on line, {plan.turn_time_total_s / 60:.1f} min turning)"
    )
    print(f"total pulses {plan.total_pulses:,.0f}, data volume {plan.data_volume_bytes / 1e6:.1f} MB")
    print(
        f"aggregate density {plan.aggregate_density_pts_m2:.2f} pts/m2, "
        f"NPS {plan.nominal_pulse_spacing_m:.3f} m, "
        f"best level {plan.best_quality_level or 'none'}"
    )
    print(f"slant range at edge {plan.slant_range_edge_m:.1f} m, pulses in air {plan.pulses_in_air:.2f}")
    print(f"sorties: {plan.sorties} ({', '.join(str(x) for x in plan.lines_per_sortie)} lines each)")
    for warning in plan.warnings:
        print(f"warning: {warning}")
    return 0


def _cmd_scanners(_args: argparse.Namespace) -> int:
    for name in list_scanners():
        spec = scanner(name)
        print(f"{name}: {spec.name}")
        print(f"  pulse rate {spec.prr_hz:,.0f} Hz, FOV {spec.fov_deg} deg, "
              f"max range {spec.max_range_m:.0f} m ({spec.range_note})")
        print(f"  max returns {spec.max_returns}, "
              f"point rate {spec.max_points_per_s:,.0f} pts/s single return")
        print(f"  source: {spec.source}")
    return 0


def _cmd_quality(args: argparse.Namespace) -> int:
    level = best_density_level(args.density)
    print(f"density {args.density:.2f} pts/m2, NPS {nominal_pulse_spacing_m(args.density):.3f} m")
    print(f"best USGS 3DEP quality level (density only): {level or 'none'}")
    for q in QUALITY_LEVELS:
        mark = "meets" if args.density >= q.min_density_pts_m2 else "below"
        print(f"  {q.level}: {mark} (min {q.min_density_pts_m2:.1f} pts/m2, "
              f"NPS <= {q.max_nps_m:.2f} m, RMSEz <= {q.rmse_z_m * 100:.0f} cm)")
    return 0


def _cmd_export(args: argparse.Namespace) -> int:
    spec = _load_spec(args.spec)
    try:
        plan = plan_from_dict(spec)
    except (ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    try:
        if args.format == "csv":
            text = lines_to_csv(plan)
        elif args.format == "geojson":
            data = lines_to_geojson(
                plan,
                args.origin_lat,
                args.origin_lon,
                args.heading or 0.0,
                spec.get("area_width_m"),
                spec.get("area_length_m"),
            )
            text = json.dumps(data, indent=2) + "\n"
        elif args.format == "mission-planner":
            data = plan_to_mission_planner_json(
                plan, args.origin_lat, args.origin_lon, args.heading or 0.0
            )
            text = json.dumps(data, indent=2) + "\n"
        else:  # pragma: no cover - argparse restricts the choices
            raise ValueError(f"unknown format {args.format}")
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(text, end="")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="lidar-plan",
        description="LiDAR mission planning: swath, point density, flight lines, and USGS 3DEP quality checks.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("swath", help="swath width and edge range for a height and FOV")
    p.add_argument("--agl", type=float, required=True, help="height above ground, metres")
    p.add_argument("--fov", type=float, required=True, help="full across-track field of view, degrees")
    p.add_argument("--sidelap", type=float, default=0.3, help="sidelap fraction, default 0.3")
    p.set_defaults(func=_cmd_swath)

    p = sub.add_parser("density", help="pulse density and quality level for a scanner setup")
    p.add_argument("--prr", type=float, required=True, help="pulse repetition rate, Hz")
    p.add_argument("--speed", type=float, required=True, help="ground speed, m/s")
    p.add_argument("--agl", type=float, required=True, help="height above ground, metres")
    p.add_argument("--fov", type=float, required=True, help="full across-track field of view, degrees")
    p.add_argument("--sidelap", type=float, default=0.3, help="sidelap fraction, default 0.3")
    p.set_defaults(func=_cmd_density)

    p = sub.add_parser("plan", help="plan a mission from a JSON spec file")
    p.add_argument("--spec", required=True, help="mission spec JSON file")
    p.add_argument("--format", choices=["text", "json"], default="text")
    p.set_defaults(func=_cmd_plan)

    p = sub.add_parser("scanners", help="list the scanner presets")
    p.set_defaults(func=_cmd_scanners)

    p = sub.add_parser("quality", help="USGS 3DEP quality level for a pulse density")
    p.add_argument("--density", type=float, required=True, help="aggregate pulse density, pts/m2")
    p.set_defaults(func=_cmd_quality)

    p = sub.add_parser("export", help="export flight lines from a mission spec")
    p.add_argument("--spec", required=True, help="mission spec JSON file")
    p.add_argument("--format", choices=["geojson", "csv", "mission-planner"], required=True)
    p.add_argument("--out", help="output file (default: stdout)")
    p.add_argument("--origin-lat", type=float, help="origin latitude for geo exports")
    p.add_argument("--origin-lon", type=float, help="origin longitude for geo exports")
    p.add_argument("--heading", type=float, default=0.0, help="flight line heading, degrees clockwise from north")
    p.set_defaults(func=_cmd_export)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
