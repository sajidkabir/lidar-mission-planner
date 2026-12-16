"""LiDAR mission geometry: swath, line spacing, point density, range limits.

All relations are the standard flat-ground airborne LiDAR geometry used in
survey planning (see the HSM University GEOM-350 lesson on airborne lidar
for the same formulas worked on a 24 km corridor):

    swath width            W  = 2 H tan(FOV / 2)
    line spacing           S  = W (1 - q), q the sidelap fraction
    single-pass density    D1 = PRR / (v W)
    aggregate density      D  = PRR / (v W (1 - q))
    nominal pulse spacing  NPS = 1 / sqrt(D)
    slant range at edge    R  = H / cos(FOV / 2)

Density here is pulse density (pulses per square metre), the quantity the
USGS Lidar Base Specification grades. Points per square metre are higher
when a pulse returns more than once; the density functions take the pulse
repetition rate, not the multi-return point rate.
"""

from __future__ import annotations

import math

SPEED_OF_LIGHT_M_S = 299_792_458.0


def _require_positive(name: str, value: float) -> None:
    if value <= 0:
        raise ValueError(f"{name} must be positive, got {value}")


def swath_width_m(agl_m: float, fov_deg: float) -> float:
    """Ground swath width in metres for a scanner at height ``agl_m``.

    ``fov_deg`` is the full across-track field of view in degrees.
    """
    _require_positive("agl_m", agl_m)
    if not 0 < fov_deg < 180:
        raise ValueError(f"fov_deg must be between 0 and 180, got {fov_deg}")
    return 2.0 * agl_m * math.tan(math.radians(fov_deg) / 2.0)


def line_spacing_m(swath_m: float, sidelap: float) -> float:
    """Distance between adjacent flight lines for a given sidelap fraction."""
    _require_positive("swath_m", swath_m)
    if not 0 <= sidelap < 1:
        raise ValueError(f"sidelap must be in [0, 1), got {sidelap}")
    return swath_m * (1.0 - sidelap)


def line_count(area_width_m: float, swath_m: float, sidelap: float) -> int:
    """Number of flight lines to cover a strip ``area_width_m`` wide.

    Lines are laid from one edge, spaced ``line_spacing_m`` apart, with the
    last line placed so the far edge is still inside the swath. At least
    one line is always returned.
    """
    _require_positive("area_width_m", area_width_m)
    _require_positive("swath_m", swath_m)
    spacing = line_spacing_m(swath_m, sidelap)
    if area_width_m <= swath_m:
        return 1
    return math.ceil((area_width_m - swath_m) / spacing) + 1


def single_pass_density_pts_m2(prr_hz: float, speed_mps: float, swath_m: float) -> float:
    """Pulse density from one pass, in pulses per square metre."""
    _require_positive("prr_hz", prr_hz)
    _require_positive("speed_mps", speed_mps)
    _require_positive("swath_m", swath_m)
    return prr_hz / (speed_mps * swath_m)


def aggregate_density_pts_m2(
    prr_hz: float, speed_mps: float, swath_m: float, sidelap: float
) -> float:
    """Pulse density over the whole project, counting the sidelap overlap.

    Overlap strips are covered twice, so the aggregate density is the
    single-pass density divided by (1 - sidelap).
    """
    if not 0 <= sidelap < 1:
        raise ValueError(f"sidelap must be in [0, 1), got {sidelap}")
    return single_pass_density_pts_m2(prr_hz, speed_mps, swath_m) / (1.0 - sidelap)


def nominal_pulse_spacing_m(density_pts_m2: float) -> float:
    """Typical distance between neighbouring pulses, 1 / sqrt(density)."""
    _require_positive("density_pts_m2", density_pts_m2)
    return 1.0 / math.sqrt(density_pts_m2)


def scan_angle_edge_deg(fov_deg: float) -> float:
    """Scan angle at the swath edge, half the full field of view."""
    if not 0 < fov_deg < 180:
        raise ValueError(f"fov_deg must be between 0 and 180, got {fov_deg}")
    return fov_deg / 2.0


def slant_range_edge_m(agl_m: float, fov_deg: float) -> float:
    """Slant range from scanner to the swath edge."""
    _require_positive("agl_m", agl_m)
    return agl_m / math.cos(math.radians(scan_angle_edge_deg(fov_deg)))


def footprint_diameter_m(
    range_m: float,
    beam_divergence_mrad: float | None = None,
    spot_diameter_m_at_100m: float | None = None,
) -> float:
    """Laser footprint diameter on the ground at ``range_m``.

    Prefer the datasheet spot size when it is known: it scales linearly
    with range. Otherwise the footprint is the beam divergence times the
    range. At least one of the two must be given.
    """
    _require_positive("range_m", range_m)
    if spot_diameter_m_at_100m is not None:
        _require_positive("spot_diameter_m_at_100m", spot_diameter_m_at_100m)
        return spot_diameter_m_at_100m * range_m / 100.0
    if beam_divergence_mrad is not None:
        _require_positive("beam_divergence_mrad", beam_divergence_mrad)
        return beam_divergence_mrad * 1e-3 * range_m
    raise ValueError("give beam_divergence_mrad or spot_diameter_m_at_100m")


def max_prr_for_range_hz(range_m: float) -> float:
    """Highest pulse rate with at most one pulse in the air, c / (2R)."""
    _require_positive("range_m", range_m)
    return SPEED_OF_LIGHT_M_S / (2.0 * range_m)


def pulses_in_air(prr_hz: float, range_m: float) -> float:
    """Mean number of pulses in flight at once for a given rate and range."""
    _require_positive("prr_hz", prr_hz)
    _require_positive("range_m", range_m)
    return prr_hz * 2.0 * range_m / SPEED_OF_LIGHT_M_S


def along_track_spacing_m(speed_mps: float, prr_hz: float) -> float:
    """Distance flown between successive pulses."""
    _require_positive("speed_mps", speed_mps)
    _require_positive("prr_hz", prr_hz)
    return speed_mps / prr_hz


def scan_line_spacing_m(speed_mps: float, scan_rate_hz: float) -> float:
    """Along-track distance between successive scan lines."""
    _require_positive("speed_mps", speed_mps)
    _require_positive("scan_rate_hz", scan_rate_hz)
    return speed_mps / scan_rate_hz
