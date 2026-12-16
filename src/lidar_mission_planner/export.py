"""Export flight lines: GeoJSON, CSV, and drone-mission-planner JSON.

Local plan coordinates are (u, w) in metres from the block corner: u
runs along the flight lines, w across them. With an origin (latitude,
longitude) and a heading, they convert to geographic coordinates by an
equirectangular approximation, good for blocks of a few kilometres and
stated as such in the output. Without an origin, GeoJSON and the
mission-planner export are refused; CSV always works, since it stays in
local coordinates.
"""

from __future__ import annotations

import csv
import io
import json
import math

from .plan import MissionPlan

METRES_PER_DEGREE_LAT = 111_320.0


def local_to_latlon(
    u_m: float, w_m: float, origin_lat: float, origin_lon: float, heading_deg: float
) -> tuple[float, float]:
    """Convert local (u, w) metres to (latitude, longitude).

    Heading is clockwise from north, the direction the flight lines run.
    """
    heading = math.radians(heading_deg)
    east_m = u_m * math.sin(heading) + w_m * math.cos(heading)
    north_m = u_m * math.cos(heading) - w_m * math.sin(heading)
    lat = origin_lat + north_m / METRES_PER_DEGREE_LAT
    lon = origin_lon + east_m / (
        METRES_PER_DEGREE_LAT * math.cos(math.radians(origin_lat))
    )
    return lat, lon


def _require_origin(origin_lat, origin_lon, heading_deg):
    if origin_lat is None or origin_lon is None:
        raise ValueError("an origin latitude and longitude are required for this export")
    if not -90 <= origin_lat <= 90:
        raise ValueError(f"origin latitude out of range: {origin_lat}")
    if not -180 <= origin_lon <= 180:
        raise ValueError(f"origin longitude out of range: {origin_lon}")
    if heading_deg is None:
        heading_deg = 0.0
    return heading_deg


def lines_to_geojson(
    plan: MissionPlan,
    origin_lat: float,
    origin_lon: float,
    heading_deg: float = 0.0,
    area_width_m: float | None = None,
    area_length_m: float | None = None,
) -> dict:
    """Flight lines as a GeoJSON FeatureCollection of LineStrings."""
    heading_deg = _require_origin(origin_lat, origin_lon, heading_deg)
    features = []
    for line in plan.lines:
        start = local_to_latlon(
            line.start_u_m, line.start_w_m, origin_lat, origin_lon, heading_deg
        )
        end = local_to_latlon(
            line.end_u_m, line.end_w_m, origin_lat, origin_lon, heading_deg
        )
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "line": line.index,
                    "length_m": round(line.length_m, 1),
                    "agl_m": plan.agl_m,
                    "scanner": plan.scanner_name,
                },
                "geometry": {
                    "type": "LineString",
                    "coordinates": [
                        [round(start[1], 6), round(start[0], 6)],
                        [round(end[1], 6), round(end[0], 6)],
                    ],
                },
            }
        )
    if area_width_m is not None and area_length_m is not None:
        corners = [
            local_to_latlon(0, 0, origin_lat, origin_lon, heading_deg),
            local_to_latlon(area_length_m, 0, origin_lat, origin_lon, heading_deg),
            local_to_latlon(
                area_length_m, area_width_m, origin_lat, origin_lon, heading_deg
            ),
            local_to_latlon(0, area_width_m, origin_lat, origin_lon, heading_deg),
            local_to_latlon(0, 0, origin_lat, origin_lon, heading_deg),
        ]
        features.append(
            {
                "type": "Feature",
                "properties": {"name": plan.name + " survey block"},
                "geometry": {
                    "type": "Polygon",
                    "coordinates": [
                        [[round(c[1], 6), round(c[0], 6)] for c in corners]
                    ],
                },
            }
        )
    return {
        "type": "FeatureCollection",
        "properties": {
            "name": plan.name,
            "note": "Coordinates use an equirectangular approximation from "
            "the origin; good for blocks of a few kilometres.",
        },
        "features": features,
    }


def lines_to_csv(plan: MissionPlan) -> str:
    """Flight lines as CSV in local coordinates."""
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(
        ["line", "start_u_m", "start_w_m", "end_u_m", "end_w_m", "length_m"]
    )
    for line in plan.lines:
        writer.writerow(
            [
                line.index,
                round(line.start_u_m, 2),
                round(line.start_w_m, 2),
                round(line.end_u_m, 2),
                round(line.end_w_m, 2),
                round(line.length_m, 2),
            ]
        )
    return buf.getvalue()


def plan_to_mission_planner_json(
    plan: MissionPlan,
    origin_lat: float,
    origin_lon: float,
    heading_deg: float = 0.0,
) -> dict:
    """Flight lines as a drone-mission-planner mission file.

    Waypoints are the serpentine line endpoints, altitude is the survey
    height above ground, and the action is "none": a LiDAR line is flown,
    not photographed. The altitudes are height above the survey block, so
    add the terrain elevation if the mission file needs height above sea
    level. Loads into drone-mission-planner with ``mission-planner check``.
    """
    heading_deg = _require_origin(origin_lat, origin_lon, heading_deg)
    waypoints = []
    for line in plan.lines:
        for u_m, w_m in (
            (line.start_u_m, line.start_w_m),
            (line.end_u_m, line.end_w_m),
        ):
            lat, lon = local_to_latlon(u_m, w_m, origin_lat, origin_lon, heading_deg)
            waypoints.append(
                {
                    "lat": round(lat, 6),
                    "lon": round(lon, 6),
                    "altitude_m": plan.agl_m,
                    "action": "none",
                }
            )
    return {
        "name": plan.name,
        "cruise_speed_mps": plan.speed_mps,
        "waypoints": waypoints,
    }


def write_json(data: dict, path: str) -> None:
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
