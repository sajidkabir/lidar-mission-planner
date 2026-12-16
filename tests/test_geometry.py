"""Geometry checks.

The corridor numbers come from the HSM University GEOM-350 lesson on
airborne lidar, which works the same 24 km by 2 km corridor by hand:
H = 1100 m, v = 65 m/s, FOV 40 deg, PRR 800 kHz, sidelap 0.30.
"""

import math

import pytest

from lidar_mission_planner.geometry import (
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


def test_swath_width_basic():
    assert swath_width_m(100.0, 60.0) == pytest.approx(2 * 100 * math.tan(math.radians(30)))
    assert swath_width_m(120.0, 70.0) == pytest.approx(168.05, abs=0.01)


def test_swath_grows_with_height_and_fov():
    assert swath_width_m(200.0, 60.0) == pytest.approx(2 * swath_width_m(100.0, 60.0))
    assert swath_width_m(100.0, 80.0) > swath_width_m(100.0, 40.0)


def test_swath_rejects_bad_inputs():
    with pytest.raises(ValueError):
        swath_width_m(0.0, 60.0)
    with pytest.raises(ValueError):
        swath_width_m(-50.0, 60.0)
    with pytest.raises(ValueError):
        swath_width_m(100.0, 0.0)
    with pytest.raises(ValueError):
        swath_width_m(100.0, 180.0)


def test_line_spacing():
    assert line_spacing_m(800.0, 0.3) == pytest.approx(560.0)
    assert line_spacing_m(800.0, 0.0) == pytest.approx(800.0)
    with pytest.raises(ValueError):
        line_spacing_m(800.0, 1.0)
    with pytest.raises(ValueError):
        line_spacing_m(800.0, -0.1)


def test_line_count_hsm_corridor():
    # HSM GEOM-350: 2 km wide corridor, 800.73 m swath, 30% sidelap -> 4 lines.
    swath = swath_width_m(1100.0, 40.0)
    assert swath == pytest.approx(800.73, abs=0.01)
    assert line_spacing_m(swath, 0.30) == pytest.approx(560.51, abs=0.01)
    assert line_count(2000.0, swath, 0.30) == 4


def test_line_count_narrow_block_is_one_line():
    assert line_count(100.0, 168.0, 0.3) == 1
    assert line_count(168.0, 168.0, 0.3) == 1
    assert line_count(168.1, 168.0, 0.3) == 2


def test_density_hsm_corridor():
    # Same worked example: 15.37 pts/m2 single pass, 21.96 aggregate.
    swath = swath_width_m(1100.0, 40.0)
    assert single_pass_density_pts_m2(800_000.0, 65.0, swath) == pytest.approx(15.37, abs=0.01)
    assert aggregate_density_pts_m2(800_000.0, 65.0, swath, 0.30) == pytest.approx(21.96, abs=0.01)
    assert nominal_pulse_spacing_m(21.96) == pytest.approx(0.213, abs=0.001)


def test_density_l2_at_120m():
    swath = swath_width_m(120.0, 70.0)
    assert single_pass_density_pts_m2(240_000.0, 10.0, swath) == pytest.approx(142.81, abs=0.01)
    assert aggregate_density_pts_m2(240_000.0, 10.0, swath, 0.30) == pytest.approx(204.02, abs=0.01)


def test_density_scales_as_expected():
    # Density is linear in PRR, inverse in speed and swath.
    base = single_pass_density_pts_m2(240_000.0, 10.0, 168.05)
    assert single_pass_density_pts_m2(480_000.0, 10.0, 168.05) == pytest.approx(2 * base)
    assert single_pass_density_pts_m2(240_000.0, 20.0, 168.05) == pytest.approx(base / 2)
    assert single_pass_density_pts_m2(240_000.0, 10.0, 336.10) == pytest.approx(base / 2)


def test_density_rejects_bad_inputs():
    with pytest.raises(ValueError):
        single_pass_density_pts_m2(0.0, 10.0, 100.0)
    with pytest.raises(ValueError):
        single_pass_density_pts_m2(240_000.0, 0.0, 100.0)
    with pytest.raises(ValueError):
        aggregate_density_pts_m2(240_000.0, 10.0, 100.0, 1.0)


def test_nominal_pulse_spacing():
    assert nominal_pulse_spacing_m(8.0) == pytest.approx(0.3536, abs=0.0001)
    assert nominal_pulse_spacing_m(2.0) == pytest.approx(0.7071, abs=0.0001)
    assert nominal_pulse_spacing_m(0.5) == pytest.approx(1.4142, abs=0.0001)
    with pytest.raises(ValueError):
        nominal_pulse_spacing_m(0.0)


def test_scan_angle_and_slant_range():
    assert scan_angle_edge_deg(70.0) == pytest.approx(35.0)
    assert slant_range_edge_m(120.0, 70.0) == pytest.approx(146.49, abs=0.01)
    assert slant_range_edge_m(120.0, 0.0001) == pytest.approx(120.0, abs=0.01)
    with pytest.raises(ValueError):
        scan_angle_edge_deg(180.0)


def test_footprint_from_spot_size():
    # L2 datasheet spot: 4 cm horizontal at 100 m, so 4.8 cm at 120 m.
    assert footprint_diameter_m(120.0, spot_diameter_m_at_100m=0.04) == pytest.approx(0.048)
    assert footprint_diameter_m(200.0, spot_diameter_m_at_100m=0.12) == pytest.approx(0.24)


def test_footprint_from_divergence():
    # L1 horizontal divergence 0.52 mrad gives 6.24 cm at 120 m.
    assert footprint_diameter_m(120.0, beam_divergence_mrad=0.52) == pytest.approx(0.0624)
    with pytest.raises(ValueError):
        footprint_diameter_m(120.0)


def test_max_prr_and_pulses_in_air():
    assert max_prr_for_range_hz(250.0) == pytest.approx(SPEED_OF_LIGHT_M_S / 500.0)
    assert max_prr_for_range_hz(250.0) == pytest.approx(599_585.0, abs=1.0)
    assert pulses_in_air(240_000.0, 146.49) == pytest.approx(0.235, abs=0.001)
    assert pulses_in_air(max_prr_for_range_hz(250.0), 250.0) == pytest.approx(1.0)


def test_along_track_and_scan_line_spacing():
    assert along_track_spacing_m(10.0, 240_000.0) == pytest.approx(10.0 / 240_000.0)
    assert scan_line_spacing_m(10.0, 100.0) == pytest.approx(0.1)
    with pytest.raises(ValueError):
        scan_line_spacing_m(10.0, 0.0)
