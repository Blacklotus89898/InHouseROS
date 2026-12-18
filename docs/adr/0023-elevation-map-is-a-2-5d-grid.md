# 0023. Map the ground as one height per cell, averaged by variance

- Status: Accepted
- Date: 2026-12-18

## Context

The demo rover is moving to hills ([design](../design/rover-3d-terrain.md)). To plan, it must
know how high the ground is and how steep, from the points of a 3D lidar, while it drives.
Lidar points are noisy, and noisier with range; the map must not jitter cell to cell, must not
average a rock away, and must say which ground it has not seen.

## Decision

`ihrs::algo::perception::ElevationMap` is a 2.5D grid: per cell a height, its variance and
whether it was seen. A point's standard deviation is 2 cm plus 1 % of its range. A point within
three standard deviations of the estimate is averaged in by variance (a one-dimensional Kalman
update); one clearly above replaces the estimate (something stands there); one clearly below is
dropped (noise, or ground glimpsed past an edge). `traversability()` then derives slope (plane
fit over the robot's footprint), step and a cost per cell, and blocks cells too steep to drive.

## Alternatives considered

- A voxel grid (`voxel_grid.hpp`): represents overhangs, but costs memory per height level and
  the planners need a 2D map anyway.
- Keep the highest point per cell: no averaging, so one noisy point sets the height forever.
- A plain mean: a rock that appears later is averaged into the ground under it.

## Consequences

The map is cheap and shares the occupancy grid's geometry, so the 2D planners can run on it.
It cannot represent overhangs, caves or bridges, and a cell that was once too high never comes
down (fine for static terrain; a moving obstacle would need decay).
