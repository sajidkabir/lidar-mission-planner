"""Scanner presets.

Every preset value is taken from the manufacturer's published
specification and the source is recorded on the record. Where a value
was not in the published spec it is left as None rather than guessed;
pass your own ScannerSpec for anything else. The pulse rate used for
density is the single-return rate: density is graded on pulses, not
on multi-return points (USGS Lidar Base Specification).
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ScannerSpec:
    """A LiDAR scanner as the planner needs to see it."""

    name: str
    prr_hz: float
    fov_deg: float
    max_range_m: float
    range_note: str
    max_returns: int
    max_points_per_s: float
    max_points_per_s_multi: float | None = None
    beam_div_h_mrad: float | None = None
    beam_div_v_mrad: float | None = None
    spot_h_m_at_100m: float | None = None
    spot_v_m_at_100m: float | None = None
    weight_kg: float | None = None
    power_w: float | None = None
    source: str = ""


PRESETS: dict[str, ScannerSpec] = {
    "zenmuse-l2": ScannerSpec(
        name="DJI Zenmuse L2",
        prr_hz=240_000.0,
        fov_deg=70.0,
        max_range_m=250.0,
        range_note="250 m at 10% reflectivity, 100 klx; 450 m at 50%, 0 klx",
        max_returns=5,
        max_points_per_s=240_000.0,
        max_points_per_s_multi=1_200_000.0,
        beam_div_h_mrad=0.2,
        beam_div_v_mrad=0.6,
        spot_h_m_at_100m=0.04,
        spot_v_m_at_100m=0.12,
        source="DJI Zenmuse L2 specifications, enterprise.dji.com/zenmuse-l2/specs",
    ),
    "zenmuse-l1": ScannerSpec(
        name="DJI Zenmuse L1",
        prr_hz=240_000.0,
        fov_deg=70.4,
        max_range_m=190.0,
        range_note="190 m at 10% reflectivity, 100 klx; 450 m at 80%, 0 klx",
        max_returns=3,
        max_points_per_s=240_000.0,
        max_points_per_s_multi=480_000.0,
        beam_div_h_mrad=0.52,
        beam_div_v_mrad=4.89,
        weight_kg=0.93,
        power_w=30.0,
        source="DJI Zenmuse L1 specifications, via University of Edinburgh "
        "Airborne Research and Innovation sensor pages",
    ),
}


def list_scanners() -> list[str]:
    """Preset names, in the order they are defined."""
    return list(PRESETS)


def scanner(name: str) -> ScannerSpec:
    """A preset by name, or KeyError naming the available presets."""
    try:
        return PRESETS[name]
    except KeyError:
        raise KeyError(
            f"unknown scanner {name!r}; available: {', '.join(PRESETS)}"
        ) from None
