"""USGS 3DEP quality level checks.

Thresholds are the USGS Lidar Base Specification 2025 rev. A, Table 1:
QL0/QL1 8.0 pts/m2 and 0.35 m NPS, QL2 2.0 pts/m2 and 0.71 m, QL3
0.5 pts/m2 and 1.41 m.
"""

import pytest

from lidar_mission_planner.quality import (
    QUALITY_LEVELS,
    best_density_level,
    level,
    meets_level,
    quality_verdict,
)


def test_table_values():
    table = {q.level: q for q in QUALITY_LEVELS}
    assert table["QL0"].min_density_pts_m2 == 8.0
    assert table["QL0"].max_nps_m == 0.35
    assert table["QL0"].rmse_z_m == 0.05
    assert table["QL0"].dem_cell_m == 0.5
    assert table["QL1"].min_density_pts_m2 == 8.0
    assert table["QL1"].rmse_z_m == 0.10
    assert table["QL2"].min_density_pts_m2 == 2.0
    assert table["QL2"].max_nps_m == 0.71
    assert table["QL3"].min_density_pts_m2 == 0.5
    assert table["QL3"].max_nps_m == 1.41
    assert table["QL3"].rmse_z_m == 0.20
    assert table["QL3"].dem_cell_m == 2.0


def test_meets_level_boundaries():
    assert meets_level(8.0, "QL0") is True
    assert meets_level(7.99, "QL0") is False
    assert meets_level(2.0, "QL2") is True
    assert meets_level(1.99, "QL2") is False
    assert meets_level(0.5, "QL3") is True
    assert meets_level(0.49, "QL3") is False
    assert meets_level(100.0, "QL3") is True


def test_best_density_level():
    assert best_density_level(8.0) == "QL0"
    assert best_density_level(100.0) == "QL0"
    assert best_density_level(7.99) == "QL2"
    assert best_density_level(2.0) == "QL2"
    assert best_density_level(1.99) == "QL3"
    assert best_density_level(0.5) == "QL3"
    assert best_density_level(0.49) is None
    assert best_density_level(0.0) is None


def test_level_rejects_unknown():
    with pytest.raises(KeyError, match="QL2"):
        level("QL9")


def test_negative_density_rejected():
    with pytest.raises(ValueError):
        meets_level(-1.0, "QL2")
    with pytest.raises(ValueError):
        best_density_level(-1.0)


def test_quality_verdict():
    verdict = quality_verdict(21.96)
    assert verdict["density_pts_m2"] == pytest.approx(21.96)
    assert verdict["nominal_pulse_spacing_m"] == pytest.approx(0.213, abs=0.001)
    assert verdict["best_level"] == "QL0"
    assert "QL0 and QL1" in verdict["note"]
    verdict = quality_verdict(0.4)
    assert verdict["best_level"] is None
    assert verdict["note"] == ""
