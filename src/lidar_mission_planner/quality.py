"""USGS 3DEP quality levels, as data.

From the USGS Lidar Base Specification 2025 rev. A, Table 1 (aggregate
nominal pulse spacing and density) and Table 4 (absolute vertical
accuracy). QL0 and QL1 share the density requirement and differ in
accuracy: QL0 allows 5 cm RMSEz, QL1 allows 10 cm. A density check
alone therefore cannot separate QL0 from QL1; best_density_level
reports QL0 when the density bar is met and says so.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class QualityLevel:
    level: str
    min_density_pts_m2: float
    max_nps_m: float
    rmse_z_m: float
    dem_cell_m: float


QUALITY_LEVELS: tuple[QualityLevel, ...] = (
    QualityLevel("QL0", 8.0, 0.35, 0.05, 0.5),
    QualityLevel("QL1", 8.0, 0.35, 0.10, 0.5),
    QualityLevel("QL2", 2.0, 0.71, 0.10, 1.0),
    QualityLevel("QL3", 0.5, 1.41, 0.20, 2.0),
)

_LEVELS = {q.level: q for q in QUALITY_LEVELS}


def level(name: str) -> QualityLevel:
    """One quality level by name, or KeyError naming the levels."""
    try:
        return _LEVELS[name]
    except KeyError:
        raise KeyError(
            f"unknown quality level {name!r}; available: "
            + ", ".join(q.level for q in QUALITY_LEVELS)
        ) from None


def meets_level(density_pts_m2: float, level_name: str) -> bool:
    """True when the aggregate pulse density meets the level's minimum."""
    if density_pts_m2 < 0:
        raise ValueError(f"density must not be negative, got {density_pts_m2}")
    return density_pts_m2 >= level(level_name).min_density_pts_m2


def best_density_level(density_pts_m2: float) -> str | None:
    """Highest level the density alone supports, or None.

    QL0 and QL1 share the 8 pts/m2 bar, so a density of 8 or more returns
    "QL0" with the accuracy caveat left to the caller: meeting the density
    bar is necessary, not sufficient, for either level.
    """
    if density_pts_m2 < 0:
        raise ValueError(f"density must not be negative, got {density_pts_m2}")
    for q in QUALITY_LEVELS:
        if density_pts_m2 >= q.min_density_pts_m2:
            return q.level
    return None


def quality_verdict(density_pts_m2: float) -> dict:
    """Density, nominal pulse spacing, and the best level the density meets."""
    from .geometry import nominal_pulse_spacing_m

    return {
        "density_pts_m2": density_pts_m2,
        "nominal_pulse_spacing_m": nominal_pulse_spacing_m(density_pts_m2),
        "best_level": best_density_level(density_pts_m2),
        "note": (
            "QL0 and QL1 share the 8 pts/m2 density bar and differ in "
            "vertical accuracy (5 cm vs 10 cm RMSEz); density alone cannot "
            "separate them."
            if best_density_level(density_pts_m2) == "QL0"
            else ""
        ),
    }
