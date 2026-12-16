"""Export checks: GeoJSON, CSV, and drone-mission-planner JSON."""

import json
import math

import pytest

from lidar_mission_planner.export import (
    lines_to_csv,
    lines_to_geojson,
    local_to_latlon,
    plan_to_mission_planner_json,
)
from lidar_mission_planner.plan import MissionSpec, plan_mission


def _plan():
    return plan_mission(
        MissionSpec(
            scanner="zenmuse-l2",
            agl_m=120.0,
            speed_mps=10.0,
            sidelap=0.3,
            area_width_m=500.0,
            area_length_m=300.0,
        )
    )


def test_local_to_latlon_heading_zero():
    lat, lon = local_to_latlon(0.0, 0.0, 23.81, 90.41, 0.0)
    assert lat == pytest.approx(23.81)
    assert lon == pytest.approx(90.41)
    # 300 m north at heading 0 is 300 / 111320 degrees of latitude.
    lat, lon = local_to_latlon(300.0, 0.0, 23.81, 90.41, 0.0)
    assert lat == pytest.approx(23.81 + 300.0 / 111_320.0)
    assert lon == pytest.approx(90.41)
    # 100 m east is 100 / (111320 cos lat) degrees of longitude.
    lat, lon = local_to_latlon(0.0, 100.0, 23.81, 90.41, 0.0)
    assert lon == pytest.approx(90.41 + 100.0 / (111_320.0 * math.cos(math.radians(23.81))))


def test_local_to_latlon_heading_90():
    # Heading 90 (east): u runs east, w runs south.
    lat, lon = local_to_latlon(300.0, 0.0, 23.81, 90.41, 90.0)
    assert lat == pytest.approx(23.81, abs=1e-9)
    assert lon == pytest.approx(90.41 + 300.0 / (111_320.0 * math.cos(math.radians(23.81))))
    lat, lon = local_to_latlon(0.0, 100.0, 23.81, 90.41, 90.0)
    assert lat == pytest.approx(23.81 - 100.0 / 111_320.0)


def test_geojson_structure():
    plan = _plan()
    data = lines_to_geojson(plan, 23.81, 90.41, 0.0, 500.0, 300.0)
    assert data["type"] == "FeatureCollection"
    assert len(data["features"]) == 5  # 4 lines + survey block polygon
    lines = [f for f in data["features"] if f["geometry"]["type"] == "LineString"]
    assert len(lines) == 4
    assert lines[0]["properties"]["line"] == 1
    assert lines[0]["properties"]["agl_m"] == 120.0
    first = lines[0]["geometry"]["coordinates"]
    assert first[0] == [pytest.approx(90.41 + 84.03 / (111_320.0 * math.cos(math.radians(23.81))), abs=1e-6), 23.81]
    assert first[1][1] == pytest.approx(23.81 + 300.0 / 111_320.0, abs=1e-6)
    polygon = [f for f in data["features"] if f["geometry"]["type"] == "Polygon"][0]
    assert len(polygon["geometry"]["coordinates"][0]) == 5  # closed ring


def test_geojson_without_area_has_no_polygon():
    plan = _plan()
    data = lines_to_geojson(plan, 23.81, 90.41)
    assert len(data["features"]) == 4


def test_geojson_requires_origin():
    plan = _plan()
    with pytest.raises(ValueError, match="origin"):
        lines_to_geojson(plan, None, None)
    with pytest.raises(ValueError):
        lines_to_geojson(plan, 100.0, 90.41)


def test_csv_export():
    plan = _plan()
    rows = lines_to_csv(plan).strip().splitlines()
    assert rows[0] == "line,start_u_m,start_w_m,end_u_m,end_w_m,length_m"
    assert len(rows) == 5
    assert rows[1].startswith("1,0.0,84.02,300.0,84.02,300.0")
    assert rows[2].startswith("2,300.0,201.66,0.0,201.66,300.0")


def test_mission_planner_export():
    plan = _plan()
    data = plan_to_mission_planner_json(plan, 23.81, 90.41, 0.0)
    assert data["name"] == "lidar survey"
    assert data["cruise_speed_mps"] == 10.0
    # One waypoint per line endpoint, in serpentine order.
    assert len(data["waypoints"]) == 8
    first = data["waypoints"][0]
    assert first["lat"] == pytest.approx(23.81)
    assert first["lon"] == pytest.approx(90.41 + 84.03 / (111_320.0 * math.cos(math.radians(23.81))), abs=1e-6)
    assert first["altitude_m"] == 120.0
    assert first["action"] == "none"
    # Second waypoint is the far end of line 1, 300 m north.
    second = data["waypoints"][1]
    assert second["lat"] == pytest.approx(23.81 + 300.0 / 111_320.0, abs=1e-6)
    assert second["lon"] == first["lon"]
    # The export is valid JSON with the mission-planner shape.
    parsed = json.loads(json.dumps(data))
    assert all("lat" in w and "lon" in w for w in parsed["waypoints"])


def test_mission_planner_export_requires_origin():
    plan = _plan()
    with pytest.raises(ValueError, match="origin"):
        plan_to_mission_planner_json(plan, None, 90.41)
