"""Mission planning checks.

The 500 m by 300 m L2 mission is hand-computed in the test comments.
The corridor mission reuses the HSM GEOM-350 worked example (24 km by
2 km, H 1100 m, 65 m/s, FOV 40 deg, PRR 800 kHz, 30% sidelap).
"""

import math

import pytest

from lidar_mission_planner.plan import MissionSpec, plan_from_dict, plan_mission, plan_to_dict
from lidar_mission_planner.scanners import ScannerSpec


def l2_mission(**overrides):
    spec = {
        "scanner": "zenmuse-l2",
        "agl_m": 120.0,
        "speed_mps": 10.0,
        "sidelap": 0.3,
        "area_width_m": 500.0,
        "area_length_m": 300.0,
    }
    spec.update(overrides)
    return plan_mission(MissionSpec(**spec))


def test_l2_block_geometry():
    # Swath 168.05 m, spacing 117.63 m, 4 lines over the 500 m width.
    plan = l2_mission()
    assert plan.swath_m == pytest.approx(168.05, abs=0.01)
    assert plan.line_spacing_m == pytest.approx(117.63, abs=0.01)
    assert plan.n_lines == 4
    # First line half a swath in from the edge, then one spacing each.
    assert plan.lines[0].start_w_m == pytest.approx(84.03, abs=0.01)
    assert plan.lines[1].start_w_m == pytest.approx(201.66, abs=0.01)
    assert plan.lines[2].start_w_m == pytest.approx(319.29, abs=0.01)
    assert plan.lines[3].start_w_m == pytest.approx(436.93, abs=0.01)
    # Serpentine: odd lines fly one way, even lines the other.
    assert plan.lines[0].start_u_m == 0.0
    assert plan.lines[0].end_u_m == 300.0
    assert plan.lines[1].start_u_m == 300.0
    assert plan.lines[1].end_u_m == 0.0
    # The swaths cover the whole block: first line starts at the edge,
    # last line ends past the far edge.
    assert plan.lines[0].start_w_m - plan.swath_m / 2 == pytest.approx(0.0, abs=0.01)
    assert plan.lines[-1].start_w_m + plan.swath_m / 2 >= 500.0


def test_l2_block_totals():
    plan = l2_mission()
    # 4 lines of 300 m on line, 3 semicircle turns of diameter 117.63 m.
    assert plan.time_on_line_s == pytest.approx(120.0)
    assert plan.turn_distance_m == pytest.approx(3 * math.pi * 117.63 / 2, abs=0.1)
    assert plan.turn_time_total_s == pytest.approx(45.0)
    assert plan.total_time_s == pytest.approx(165.0)
    assert plan.flight_distance_m == pytest.approx(1200.0 + plan.turn_distance_m)
    assert plan.total_pulses == pytest.approx(240_000.0 * 120.0)
    assert plan.data_volume_bytes == pytest.approx(28_800_000.0 * 32.0)
    assert plan.sorties == 1
    assert plan.lines_per_sortie == [4]
    assert plan.warnings == []


def test_l2_block_quality():
    plan = l2_mission()
    assert plan.single_pass_density_pts_m2 == pytest.approx(142.81, abs=0.01)
    assert plan.aggregate_density_pts_m2 == pytest.approx(204.02, abs=0.01)
    assert plan.nominal_pulse_spacing_m == pytest.approx(0.070, abs=0.001)
    assert plan.best_quality_level == "QL0"
    assert plan.slant_range_edge_m == pytest.approx(146.49, abs=0.01)
    assert plan.pulses_in_air == pytest.approx(0.235, abs=0.001)


def test_hsm_corridor_mission():
    custom = ScannerSpec(
        name="Corridor scanner",
        prr_hz=800_000.0,
        fov_deg=40.0,
        max_range_m=5000.0,
        range_note="test scanner",
        max_returns=1,
        max_points_per_s=800_000.0,
    )
    plan = plan_mission(
        MissionSpec(
            scanner=custom,
            agl_m=1100.0,
            speed_mps=65.0,
            sidelap=0.30,
            area_width_m=2000.0,
            area_length_m=24000.0,
        )
    )
    assert plan.n_lines == 4
    assert plan.aggregate_density_pts_m2 == pytest.approx(21.96, abs=0.01)
    assert plan.nominal_pulse_spacing_m == pytest.approx(0.213, abs=0.001)
    assert plan.best_quality_level == "QL0"
    # 96 km on line at 65 m/s is 1476.9 s, plus 45 s of turns: 25.4 min,
    # so the 20-minute sortie limit splits it into two flights.
    assert plan.total_time_s == pytest.approx(1476.92 + 45.0, abs=0.1)
    assert plan.sorties == 2
    assert plan.lines_per_sortie == [2, 2]
    # At 800 kHz and 1170 m slant range, 6.25 pulses are in the air: the
    # scanner must support multiple-pulses-in-air operation, which survey
    # scanners do. The plan flags it rather than pretending otherwise.
    assert len(plan.warnings) == 1
    assert "multiple-pulses-in-air" in plan.warnings[0]


def test_single_line_block_is_centred():
    plan = l2_mission(area_width_m=100.0)
    assert plan.n_lines == 1
    assert plan.lines[0].start_w_m == pytest.approx(50.0)
    assert plan.turn_distance_m == 0.0
    assert plan.turn_time_total_s == 0.0


def test_range_warning_when_slant_exceeds_detection_range():
    # L1 at 300 m: slant range at the edge is 367 m, past its 190 m range.
    plan = l2_mission(scanner="zenmuse-l1", agl_m=300.0)
    assert plan.slant_range_edge_m == pytest.approx(367.0, abs=0.5)
    assert len(plan.warnings) == 1
    assert "detection range" in plan.warnings[0]


def test_pulses_in_air_warning():
    custom = ScannerSpec(
        name="Fast scanner",
        prr_hz=1_000_000.0,
        fov_deg=70.0,
        max_range_m=5000.0,
        range_note="test scanner",
        max_returns=1,
        max_points_per_s=1_000_000.0,
    )
    plan = plan_mission(
        MissionSpec(
            scanner=custom,
            agl_m=300.0,
            speed_mps=10.0,
            sidelap=0.3,
            area_width_m=500.0,
            area_length_m=300.0,
        )
    )
    assert plan.pulses_in_air == pytest.approx(2.44, abs=0.01)
    assert any("multiple-pulses-in-air" in w for w in plan.warnings)


def test_target_quality_warning():
    custom = ScannerSpec(
        name="Slow scanner",
        prr_hz=240_000.0,
        fov_deg=70.0,
        max_range_m=5000.0,
        range_note="test scanner",
        max_returns=1,
        max_points_per_s=240_000.0,
    )
    plan = plan_mission(
        MissionSpec(
            scanner=custom,
            agl_m=400.0,
            speed_mps=60.0,
            sidelap=0.1,
            area_width_m=2000.0,
            area_length_m=2000.0,
            target_quality_level="QL0",
        )
    )
    assert plan.aggregate_density_pts_m2 < 8.0
    assert any("QL0" in w for w in plan.warnings)


def test_prr_override():
    plan = l2_mission(prr_hz=120_000.0)
    assert plan.aggregate_density_pts_m2 == pytest.approx(102.01, abs=0.01)
    assert plan.total_pulses == pytest.approx(120_000.0 * 120.0)


def test_validation_errors():
    with pytest.raises(ValueError):
        l2_mission(agl_m=0.0)
    with pytest.raises(ValueError):
        l2_mission(speed_mps=-5.0)
    with pytest.raises(ValueError):
        l2_mission(sidelap=1.0)
    with pytest.raises(ValueError):
        l2_mission(area_width_m=0.0)
    with pytest.raises(ValueError):
        l2_mission(area_length_m=0.0)
    with pytest.raises(ValueError):
        l2_mission(max_flight_time_min=0.0)
    with pytest.raises(ValueError):
        l2_mission(turn_time_s=-1.0)
    with pytest.raises(ValueError):
        l2_mission(bytes_per_point=0.0)
    with pytest.raises(ValueError):
        l2_mission(prr_hz=0.0)
    with pytest.raises(ValueError):
        l2_mission(target_quality_level="QL9")
    with pytest.raises(KeyError):
        l2_mission(scanner="zenmuse-l9")


def test_plan_from_dict():
    plan = plan_from_dict(
        {
            "name": "dict mission",
            "scanner": "zenmuse-l2",
            "agl_m": 120.0,
            "speed_mps": 10.0,
            "sidelap": 0.3,
            "area_width_m": 500.0,
            "area_length_m": 300.0,
        }
    )
    assert plan.name == "dict mission"
    assert plan.n_lines == 4
    with pytest.raises(ValueError, match="unknown mission keys"):
        plan_from_dict({"scanner": "zenmuse-l2", "agl_m": 120.0, "bogus": 1})
    with pytest.raises(ValueError, match="missing required mission key"):
        plan_from_dict({"scanner": "zenmuse-l2"})


def test_plan_to_dict_round_trip():
    plan = l2_mission()
    data = plan_to_dict(plan)
    assert data["n_lines"] == 4
    assert data["total_time_min"] == pytest.approx(2.8)
    assert data["data_volume_mb"] == pytest.approx(921.6)
    assert data["best_quality_level"] == "QL0"
    assert data["sorties"] == 1
    assert len(data["lines"]) == 4
    assert data["lines"][0]["start"] == [0.0, pytest.approx(84.02, abs=0.001)]
