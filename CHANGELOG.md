# Changelog

## 0.1.0 (2026-12-07)

First release.

- Swath geometry: swath width, line spacing, line count, slant range at
  the swath edge, laser footprint, and the unambiguous-range pulse rate
  limit.
- Pulse density: single-pass and aggregate density, nominal pulse
  spacing, along-track pulse spacing.
- USGS 3DEP quality levels QL0 to QL3 as data, with a density verdict.
- Scanner presets verified against manufacturer specs: DJI Zenmuse L2
  and Zenmuse L1, plus custom scanners.
- Mission planning: serpentine flight lines over a rectangular block,
  flight distance and time (on line and turning), total pulses, data
  volume estimate, sortie splitting by maximum flight time, and
  warnings for detection-range, pulses-in-air, and target-quality
  misses.
- Export: flight lines to GeoJSON, CSV, and drone-mission-planner
  mission JSON.
- CLI: `lidar-plan` with swath, density, plan, scanners, quality, and
  export subcommands.
