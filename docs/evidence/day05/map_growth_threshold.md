# Day 5 — Map Growth Threshold Measurement

## Stationary measurement

- Duration: 60 seconds
- Samples: 61
- Minimum free area: 2.4000 m²
- Maximum free area: 2.4000 m²
- Total stationary noise: 0.0000 m²
- Maximum one-second change: 0.0000 m²

## Map resolution

- Resolution: 0.05 m/cell
- Area per cell: 0.0025 m²

## Selected threshold

A meaningful map-growth event requires at least four newly free cells:

`map_growth_epsilon_m2 = 4 × 0.0025 = 0.0100 m²`

This value is above the measured stationary noise and prevents a
single-cell map change from resetting the no-growth timer.
