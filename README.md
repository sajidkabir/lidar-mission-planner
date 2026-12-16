# lidar-mission-planner
> Try it in your browser: [sajidkabir.com/lidar-mission-planner](https://sajidkabir.com/lidar-mission-planner) · Install: `pip install lidar-mission-planner`

[![CI](https://github.com/sajidkabir/lidar-mission-planner/actions/workflows/ci.yml/badge.svg)](https://github.com/sajidkabir/lidar-mission-planner/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/)

Airborne LiDAR mission planning in Python: swath geometry, pulse
density, USGS 3DEP quality checks, serpentine flight lines, mission
pricing, and export to GeoJSON, CSV, and drone-mission-planner mission
files. Pure standard library, no dependencies.

## Why this exists

A LiDAR survey is won or lost at the desk, before the aircraft leaves
the ground. The operator has to pick a flying height and speed, check
that the pulse density meets the quality level the client contracted
for, lay out the flight lines, and know how long the job takes and how
much data comes back. That work is still done in closed desktop
planners, web calculators, or spreadsheets: there is no pip-installable
Python library that does it as tested, scriptable functions. This
package is that library.

Surveyed 7 December 2026: the Python ecosystem has photogrammetry
flight planning (HOTOSM `drone-flightplan`, GSD and overlap), motor and
propeller sizing (`setuav-pythrust`), and battery estimation
(`uav-battery-estimator`), but no LiDAR mission planner on PyPI. Web
calculators (geoprims.com) and desktop software (Helix AERO Flight
Planner) do the same arithmetic behind a form or a licence. This
package makes the arithmetic a library: the same formulas, checked
against a published worked example, with the quality verdict attached.

## Install

```bash
pip install lidar-mission-planner
```

Or from source:

```bash
git clone https://github.com/sajidkabir/lidar-mission-planner.git
cd lidar-mission-planner
pip install -e .
```

## Quickstart

```bash
$ lidar-plan density --prr 240000 --speed 10 --agl 120 --fov 70
swath width: 168.0 m
single-pass density: 142.81 pts/m2
aggregate density: 204.02 pts/m2
nominal pulse spacing: 0.070 m
best USGS 3DEP quality level (density only): QL0

$ lidar-plan plan --spec examples/dhaka_lidar_plan.json
Bashundhara survey block: DJI Zenmuse L2 at 120 m AGL, 10.0 m/s
swath 168.0 m, line spacing 117.6 m, 4 lines
flight distance 1.75 km, total time 2.8 min (2.0 min on line, 0.8 min turning)
total pulses 28,800,000, data volume 921.6 MB
aggregate density 204.02 pts/m2, NPS 0.070 m, best level QL0
slant range at edge 146.5 m, pulses in air 0.23
sorties: 1 (4 lines each)
```

```python
from lidar_mission_planner import plan_mission, MissionSpec

plan = plan_mission(MissionSpec(
    scanner="zenmuse-l2", agl_m=120.0, speed_mps=10.0,
    sidelap=0.3, area_width_m=500.0, area_length_m=300.0,
    target_quality_level="QL2",
))
print(plan.n_lines, plan.aggregate_density_pts_m2, plan.best_quality_level)
print(plan.warnings)  # empty: the plan meets QL2 with room to spare
```

## What it computes

| Module | Contents |
| --- | --- |
| `geometry` | Swath width, line spacing and count, single-pass and aggregate pulse density, nominal pulse spacing, slant range at the swath edge, laser footprint, unambiguous-range pulse rate limit, pulses in the air |
| `scanners` | Scanner presets verified against manufacturer specs (DJI Zenmuse L2 and L1), plus custom scanners |
| `quality` | USGS 3DEP quality levels QL0 to QL3 as data, with a density verdict |
| `plan` | Serpentine flight lines over a rectangular block, flight distance and time, total pulses, data volume estimate, sortie splitting, and warnings |
| `export` | Flight lines to GeoJSON, CSV, and drone-mission-planner mission JSON |

## Scanner presets

| Scanner | Pulse rate | FOV | Max range | Max returns |
| --- | --- | --- | --- | --- |
| DJI Zenmuse L2 | 240 kHz | 70 deg | 250 m at 10% reflectivity | 5 |
| DJI Zenmuse L1 | 240 kHz | 70.4 deg | 190 m at 10% reflectivity | 3 |

Preset values are the manufacturers' published specifications, with the
source recorded on each record. Anything else is a custom `ScannerSpec`.

## USGS 3DEP quality levels

From the USGS Lidar Base Specification 2025 rev. A, Table 1 (density)
and Table 4 (accuracy). Density is graded on pulses, not on
multi-return points.

| Level | Min. aggregate density | Max. pulse spacing | RMSEz |
| --- | --- | --- | --- |
| QL0 | 8.0 pts/m2 | 0.35 m | 5 cm |
| QL1 | 8.0 pts/m2 | 0.35 m | 10 cm |
| QL2 | 2.0 pts/m2 | 0.71 m | 10 cm |
| QL3 | 0.5 pts/m2 | 1.41 m | 20 cm |

QL0 and QL1 share the density bar and differ in accuracy, so a density
check alone cannot separate them. The verdict says so when it applies.

## Key relations

```text
swath width         W  = 2 H tan(FOV / 2)
line spacing        S  = W (1 - q), q the sidelap fraction
single-pass density D1 = PRR / (v W)
aggregate density   D  = PRR / (v W (1 - q))
pulse spacing       NPS = 1 / sqrt(D)
slant range, edge   R  = H / cos(FOV / 2)
max unambiguous PRR    = c / (2R)
```

Turns between lines are semicircles of diameter equal to the line
spacing, plus a fixed turn time (default 15 s) for deceleration, turn,
and re-acceleration. Only time on a flight line counts toward pulses
and data volume; turns are flown with the scanner off.

## Validation

The corridor numbers reproduce the HSM University GEOM-350 lesson on
airborne lidar, which works the same 24 km by 2 km corridor by hand:
H 1100 m, 65 m/s, FOV 40 deg, PRR 800 kHz, 30% sidelap gives a 800.7 m
swath, 4 flight lines, 15.37 pts/m2 single pass, 21.96 pts/m2
aggregate, and 0.213 m nominal pulse spacing. See
`examples/corridor_example.py` and `tests/test_geometry.py`.

## Limitations, stated plainly

- Flat ground. Terrain following is not modelled: the height is a
  single AGL value for the whole block, and the swath and density are
  computed from it. On sloping ground the real density varies.
- The density is a pulse density over a uniform grid. It does not
  model scan-pattern non-uniformity (the L2 non-repetitive pattern
  concentrates pulses differently from the repetitive one), canopy
  penetration, or return loss in vegetation.
- Data volume is an estimate at 32 bytes per point; multi-return
  pulses multiply it.
- Pulse rates above the unambiguous limit put more than one pulse in
  the air at once; the plan flags this, and the scanner must support
  multiple-pulses-in-air operation to use such a rate at that range.
- Geographic export uses an equirectangular approximation from the
  origin, good for blocks of a few kilometres.
- Exported mission altitudes are height above the survey block. Add
  the terrain elevation if the mission file needs height above sea
  level.
- Planning aid, not a survey specification: check the result against
  the contract and the scanner datasheet before flying.

## Roadmap

- Terrain-following AGL from a DEM, so density is checked per line.
- Corridor missions (centreline plus width) alongside rectangular blocks.
- Oblique and cross-flight-line options for facade and powerline work.
- More scanner presets, each verified against its datasheet.
- A check of a planned mission against a flown point cloud (planned
  vs realised density).

## License

MIT. See [LICENSE](LICENSE).
