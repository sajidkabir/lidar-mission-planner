"""Scanner preset checks. Values are the manufacturers' published specs."""

import pytest

from lidar_mission_planner.scanners import list_scanners, scanner


def test_list_scanners():
    names = list_scanners()
    assert "zenmuse-l2" in names
    assert "zenmuse-l1" in names


def test_zenmuse_l2_preset():
    spec = scanner("zenmuse-l2")
    assert spec.name == "DJI Zenmuse L2"
    assert spec.prr_hz == 240_000.0
    assert spec.fov_deg == 70.0
    assert spec.max_range_m == 250.0
    assert spec.max_returns == 5
    assert spec.max_points_per_s == 240_000.0
    assert spec.max_points_per_s_multi == 1_200_000.0
    assert spec.beam_div_h_mrad == 0.2
    assert spec.beam_div_v_mrad == 0.6
    assert spec.spot_h_m_at_100m == 0.04
    assert spec.spot_v_m_at_100m == 0.12
    assert "450 m" in spec.range_note
    assert spec.source.startswith("DJI")


def test_zenmuse_l1_preset():
    spec = scanner("zenmuse-l1")
    assert spec.name == "DJI Zenmuse L1"
    assert spec.prr_hz == 240_000.0
    assert spec.fov_deg == 70.4
    assert spec.max_range_m == 190.0
    assert spec.max_returns == 3
    assert spec.max_points_per_s_multi == 480_000.0
    assert spec.weight_kg == pytest.approx(0.93)
    assert spec.power_w == 30.0
    assert "190 m" in spec.range_note


def test_unknown_scanner_names_the_available_ones():
    with pytest.raises(KeyError, match="zenmuse-l2"):
        scanner("zenmuse-l9")
