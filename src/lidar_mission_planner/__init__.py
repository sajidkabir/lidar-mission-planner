"""lidar-mission-planner: airborne LiDAR mission planning in Python.

Swath geometry, pulse density, USGS 3DEP quality checks, flight line
layout, mission pricing, and export to GeoJSON, CSV, and
drone-mission-planner mission files. Pure standard library, no
dependencies.
"""

from .export import (
    lines_to_csv,
    lines_to_geojson,
    local_to_latlon,
    plan_to_mission_planner_json,
)
from .geometry import (
    SPEED_OF_LIGHT_M_S,
    aggregate_density_pts_m2,
    along_track_spacing_m,
    footprint_diameter_m,
    line_count,
    line_spacing_m,
    max_prr_for_range_hz,
    nominal_pulse_spacing_m,
    pulses_in_air,
    scan_angle_edge_deg,
    scan_line_spacing_m,
    single_pass_density_pts_m2,
    slant_range_edge_m,
    swath_width_m,
)
from .plan import FlightLine, MissionPlan, MissionSpec, plan_from_dict, plan_mission, plan_to_dict
from .quality import QUALITY_LEVELS, QualityLevel, best_density_level, level, meets_level, quality_verdict
from .scanners import ScannerSpec, list_scanners, scanner

__version__ = "0.1.0"

__all__ = [
    "SPEED_OF_LIGHT_M_S",
    "QUALITY_LEVELS",
    "FlightLine",
    "MissionPlan",
    "MissionSpec",
    "QualityLevel",
    "ScannerSpec",
    "aggregate_density_pts_m2",
    "along_track_spacing_m",
    "best_density_level",
    "footprint_diameter_m",
    "level",
    "line_count",
    "line_spacing_m",
    "lines_to_csv",
    "lines_to_geojson",
    "list_scanners",
    "local_to_latlon",
    "max_prr_for_range_hz",
    "meets_level",
    "nominal_pulse_spacing_m",
    "plan_from_dict",
    "plan_mission",
    "plan_to_dict",
    "plan_to_mission_planner_json",
    "pulses_in_air",
    "quality_verdict",
    "scan_angle_edge_deg",
    "scan_line_spacing_m",
    "scanner",
    "single_pass_density_pts_m2",
    "slant_range_edge_m",
    "swath_width_m",
]
