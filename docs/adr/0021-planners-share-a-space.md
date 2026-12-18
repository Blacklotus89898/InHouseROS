# 0021. Give the sampling planners one `Space`: bounds, a free-point test and a resolution

- Status: Accepted
- Date: 2026-12-18

## Context

The demo robot runs A*, PRM, RRT and RRT* side by side on its map. The sampling planners
were written for an 800 x 600 pixel window: they sampled that rectangle with the global
`rand()`, took obstacles only as discs, and checked an edge at its ends (and middle), so
their paths could pass through a thin wall. Results changed from run to run. RRT* did not
update the cost of a rewired node's descendants.

## Decision

RRT, RRT* and PRM take a `Space`: a rectangle, an `is_free(point)` function and a
resolution. An edge is free only if points every `resolution` along it are free. Each
planner owns a `std::mt19937` with a seed, so the same seed gives the same path. Any map
works: discs (`outsideCircles`), an occupancy grid, or a function of the caller's.

A* keeps its `GridMap` and gains an optional 8-connected mode that never cuts a corner.

## Alternatives considered

- **Keep disc obstacles and fix the edge test:** the demo's map is a grid of cells, not
  discs, and would have to be turned into thousands of them.
- **A virtual `CollisionChecker` class:** the same as a `std::function`, with more code.
- **Exact segment tests per obstacle type:** exact, but needs one routine per shape; a
  resolution below the thinnest obstacle is enough here.

## Consequences

- Breaking change in `ihrs::algo`: `RRT::plan/reset/step`, `RRTStar::plan` and
  `PRM::buildRoadmap` take a `Space`; the examples are updated.
- A segment can clip a corner by less than `resolution`: grow obstacles by at least that.
- Planning time grows with path length / resolution per edge test.
