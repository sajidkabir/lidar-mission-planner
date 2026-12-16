"""Mission planning: lay flight lines over a rectangular block and price them.

The block is a rectangle ``area_width_m`` by ``area_length_m``. Flight
lines run along the length, spaced across the width, in a serpentine
(boustrophedon) pattern: line 1 flies one way, line 2 flies back, and so
on. Turns between lines are modelled as semicircles of diameter equal
to the line spacing, plus a fixed ``turn_time_s`` per turn for the
deceleration, turn, and re-acceleration a real aircraft needs. Both
numbers are planning assumptions and are reported in the plan so they
can be checked, not hidden.

Only time on a flight line counts toward pulses and data volume; turns
are flown with the scanner off. Sorties split the lines evenly across
the number of flights the total time requires.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .geometry import (
    aggregate_density_pts_m2,
    line_count,
    line_spacing_m,
    nominal_pulse_spacing_m,
    pulses_in_air,
    single_pass_density_pts_m2,
    slant_range_edge_m,
    swath_width_m,
)
from .quality import best_density_level
from .scanners import ScannerSpec, scanner as preset_scanner


@dataclass
class MissionSpec:
    """Everything a LiDAR mission plan needs."""

    scanner: str | ScannerSpec
    agl_m: float
    speed_mps: float
    sidelap: float
    area_width_m: float
    area_length_m: float
    name: str = "lidar survey"
    prr_hz: float | None = None
    max_flight_time_min: float = 20.0
    turn_time_s: float = 15.0
    bytes_per_point: float = 32.0
    target_quality_level: str | None = None

    def resolved_scanner(self) -> ScannerSpec:
        if isinstance(self.scanner, ScannerSpec):
            return self.scanner
        return preset_scanner(self.scanner)

    def resolved_prr_hz(self) -> float:
        return self.prr_hz if self.prr_hz is not None else self.resolved_scanner().prr_hz


@dataclass
class FlightLine:
    """One flight line in local coordinates (metres from the block corner)."""

    index: int
    start_u_m: float
    start_w_m: float
    end_u_m: float
    end_w_m: float
    length_m: float


@dataclass
class MissionPlan:
    """A priced mission, with the quality verdict and the warnings it earned."""

    name: str
    scanner_name: str
    agl_m: float
    speed_mps: float
    sidelap: float
    swath_m: float
    line_spacing_m: float
    lines: list[FlightLine]
    flight_distance_m: float
    turn_distance_m: float
    time_on_line_s: float
    turn_time_total_s: float
    total_time_s: float
    total_pulses: float
    data_volume_bytes: float
    single_pass_density_pts_m2: float
    aggregate_density_pts_m2: float
    nominal_pulse_spacing_m: float
    best_quality_level: str | None
    slant_range_edge_m: float
    pulses_in_air: float
    sorties: int
    lines_per_sortie: list[int]
    warnings: list[str] = field(default_factory=list)

    @property
    def n_lines(self) -> int:
        return len(self.lines)


def _validate(spec: MissionSpec) -> None:
    if spec.agl_m <= 0:
        raise ValueError(f"agl_m must be positive, got {spec.agl_m}")
    if spec.speed_mps <= 0:
        raise ValueError(f"speed_mps must be positive, got {spec.speed_mps}")
    if not 0 <= spec.sidelap < 1:
        raise ValueError(f"sidelap must be in [0, 1), got {spec.sidelap}")
    if spec.area_width_m <= 0:
        raise ValueError(f"area_width_m must be positive, got {spec.area_width_m}")
    if spec.area_length_m <= 0:
        raise ValueError(f"area_length_m must be positive, got {spec.area_length_m}")
    if spec.max_flight_time_min <= 0:
        raise ValueError(
            f"max_flight_time_min must be positive, got {spec.max_flight_time_min}"
        )
    if spec.turn_time_s < 0:
        raise ValueError(f"turn_time_s must not be negative, got {spec.turn_time_s}")
    if spec.bytes_per_point <= 0:
        raise ValueError(f"bytes_per_point must be positive, got {spec.bytes_per_point}")
    prr = spec.resolved_prr_hz()
    if prr <= 0:
        raise ValueError(f"prr_hz must be positive, got {prr}")
    if spec.target_quality_level is not None:
        from .quality import level as qlevel

        try:
            qlevel(spec.target_quality_level)
        except KeyError as exc:
            raise ValueError(str(exc)) from None


def plan_mission(spec: MissionSpec) -> MissionPlan:
    """Lay out the flight lines and price the mission."""
    _validate(spec)
    scan = spec.resolved_scanner()
    prr = spec.resolved_prr_hz()

    swath = swath_width_m(spec.agl_m, scan.fov_deg)
    spacing = line_spacing_m(swath, spec.sidelap)
    n = line_count(spec.area_width_m, swath, spec.sidelap)

    lines: list[FlightLine] = []
    for i in range(n):
        # The first line sits half a swath in from the near edge, so its
        # swath starts at the edge; later lines step one spacing across.
        # A lone line is centred on the block instead.
        if n == 1:
            w = spec.area_width_m / 2.0
        else:
            w = swath / 2.0 + i * spacing
        if i % 2 == 0:
            start_u, end_u = 0.0, spec.area_length_m
        else:
            start_u, end_u = spec.area_length_m, 0.0
        lines.append(
            FlightLine(
                index=i + 1,
                start_u_m=start_u,
                start_w_m=w,
                end_u_m=end_u,
                end_w_m=w,
                length_m=spec.area_length_m,
            )
        )

    on_line_distance = n * spec.area_length_m
    turn_distance = (n - 1) * math.pi * spacing / 2.0 if n > 1 else 0.0
    time_on_line = on_line_distance / spec.speed_mps
    turn_time_total = (n - 1) * spec.turn_time_s if n > 1 else 0.0
    total_time = time_on_line + turn_time_total
    total_pulses = prr * time_on_line
    data_bytes = total_pulses * spec.bytes_per_point

    single = single_pass_density_pts_m2(prr, spec.speed_mps, swath)
    aggregate = aggregate_density_pts_m2(prr, spec.speed_mps, swath, spec.sidelap)
    nps = nominal_pulse_spacing_m(aggregate)
    best_level = best_density_level(aggregate)
    slant = slant_range_edge_m(spec.agl_m, scan.fov_deg)
    in_air = pulses_in_air(prr, slant)

    max_flight_s = spec.max_flight_time_min * 60.0
    sorties = max(1, math.ceil(total_time / max_flight_s))
    per_sortie = [n // sorties + (1 if i < n % sorties else 0) for i in range(sorties)]

    warnings: list[str] = []
    if slant > scan.max_range_m:
        warnings.append(
            f"slant range at the swath edge ({slant:.1f} m) exceeds the "
            f"{scan.name} detection range ({scan.max_range_m:.0f} m); "
            "fly lower or accept weaker edge returns"
        )
    if in_air > 1.0:
        warnings.append(
            f"{in_air:.2f} pulses in the air at the swath edge; the scanner "
            "must support multiple-pulses-in-air operation to use this "
            "pulse rate at this range"
        )
    if spec.target_quality_level is not None:
        from .quality import level as qlevel

        try:
            target = qlevel(spec.target_quality_level)
        except KeyError as exc:
            raise ValueError(str(exc)) from None
        if aggregate < target.min_density_pts_m2:
            warnings.append(
                f"aggregate density {aggregate:.2f} pts/m2 is below the "
                f"{spec.target_quality_level} minimum "
                f"{target.min_density_pts_m2:.1f} pts/m2; fly lower, slower, "
                "or with more sidelap"
            )

    plan = MissionPlan(
        name=spec.name,
        scanner_name=scan.name,
        agl_m=spec.agl_m,
        speed_mps=spec.speed_mps,
        sidelap=spec.sidelap,
        swath_m=swath,
        line_spacing_m=spacing,
        lines=lines,
        flight_distance_m=on_line_distance + turn_distance,
        turn_distance_m=turn_distance,
        time_on_line_s=time_on_line,
        turn_time_total_s=turn_time_total,
        total_time_s=total_time,
        total_pulses=total_pulses,
        data_volume_bytes=data_bytes,
        single_pass_density_pts_m2=single,
        aggregate_density_pts_m2=aggregate,
        nominal_pulse_spacing_m=nps,
        best_quality_level=best_level,
        slant_range_edge_m=slant,
        pulses_in_air=in_air,
        sorties=sorties,
        lines_per_sortie=per_sortie,
        warnings=warnings,
    )
    return plan


def plan_from_dict(data: dict) -> MissionPlan:
    """Build a plan from a JSON-style dict. Unknown keys are rejected."""
    allowed = {
        "name",
        "scanner",
        "agl_m",
        "speed_mps",
        "sidelap",
        "area_width_m",
        "area_length_m",
        "prr_hz",
        "max_flight_time_min",
        "turn_time_s",
        "bytes_per_point",
        "target_quality_level",
    }
    unknown = set(data) - allowed
    if unknown:
        raise ValueError(f"unknown mission keys: {sorted(unknown)}")
    for key in ("scanner", "agl_m", "speed_mps", "sidelap", "area_width_m", "area_length_m"):
        if key not in data:
            raise ValueError(f"missing required mission key: {key}")
    return plan_mission(MissionSpec(**data))


def plan_to_dict(plan: MissionPlan) -> dict:
    """A JSON-serialisable view of the plan."""
    return {
        "name": plan.name,
        "scanner": plan.scanner_name,
        "agl_m": plan.agl_m,
        "speed_mps": plan.speed_mps,
        "sidelap": plan.sidelap,
        "swath_m": round(plan.swath_m, 2),
        "line_spacing_m": round(plan.line_spacing_m, 2),
        "n_lines": plan.n_lines,
        "lines": [
            {
                "index": ln.index,
                "start": [round(ln.start_u_m, 2), round(ln.start_w_m, 2)],
                "end": [round(ln.end_u_m, 2), round(ln.end_w_m, 2)],
            }
            for ln in plan.lines
        ],
        "flight_distance_m": round(plan.flight_distance_m, 1),
        "turn_distance_m": round(plan.turn_distance_m, 1),
        "time_on_line_s": round(plan.time_on_line_s, 1),
        "turn_time_total_s": round(plan.turn_time_total_s, 1),
        "total_time_s": round(plan.total_time_s, 1),
        "total_time_min": round(plan.total_time_s / 60.0, 1),
        "total_pulses": round(plan.total_pulses),
        "data_volume_mb": round(plan.data_volume_bytes / 1e6, 1),
        "single_pass_density_pts_m2": round(plan.single_pass_density_pts_m2, 2),
        "aggregate_density_pts_m2": round(plan.aggregate_density_pts_m2, 2),
        "nominal_pulse_spacing_m": round(plan.nominal_pulse_spacing_m, 3),
        "best_quality_level": plan.best_quality_level,
        "slant_range_edge_m": round(plan.slant_range_edge_m, 1),
        "pulses_in_air": round(plan.pulses_in_air, 3),
        "sorties": plan.sorties,
        "lines_per_sortie": plan.lines_per_sortie,
        "warnings": plan.warnings,
    }
