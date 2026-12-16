"""Reproduce the HSM University GEOM-350 corridor worked example.

A 24 km by 2 km corridor flown at 1100 m AGL, 65 m/s, with a 40 degree
field of view, an 800 kHz pulse rate, and 30% sidelap. The lesson works
the same numbers by hand: 800.7 m swath, 4 flight lines, 15.4 pts/m2
single pass, 22.0 pts/m2 aggregate.
"""

from lidar_mission_planner.geometry import (
    aggregate_density_pts_m2,
    line_count,
    line_spacing_m,
    nominal_pulse_spacing_m,
    single_pass_density_pts_m2,
    swath_width_m,
)
from lidar_mission_planner.plan import MissionSpec, plan_mission
from lidar_mission_planner.quality import best_density_level
from lidar_mission_planner.scanners import ScannerSpec

scanner = ScannerSpec(
    name="Corridor scanner",
    prr_hz=800_000.0,
    fov_deg=40.0,
    max_range_m=5000.0,
    range_note="worked-example scanner",
    max_returns=1,
    max_points_per_s=800_000.0,
)

swath = swath_width_m(1100.0, 40.0)
print(f"swath {swath:.1f} m")
print(f"line spacing {line_spacing_m(swath, 0.30):.1f} m")
print(f"flight lines {line_count(2000.0, swath, 0.30)}")
print(f"single-pass density {single_pass_density_pts_m2(800_000.0, 65.0, swath):.2f} pts/m2")
print(f"aggregate density {aggregate_density_pts_m2(800_000.0, 65.0, swath, 0.30):.2f} pts/m2")
print(f"NPS {nominal_pulse_spacing_m(aggregate_density_pts_m2(800_000.0, 65.0, swath, 0.30)):.3f} m")
print(f"best level {best_density_level(aggregate_density_pts_m2(800_000.0, 65.0, swath, 0.30))}")

plan = plan_mission(
    MissionSpec(
        scanner=scanner,
        agl_m=1100.0,
        speed_mps=65.0,
        sidelap=0.30,
        area_width_m=2000.0,
        area_length_m=24000.0,
    )
)
print(f"total time {plan.total_time_s / 60:.1f} min, sorties {plan.sorties}")
print(f"total pulses {plan.total_pulses:,.0f}")
