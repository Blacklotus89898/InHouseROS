# 0025. Find small objects as bumps in the height map

- Status: Accepted
- Date: 2026-12-18

## Context

The rover collects small rocks ([design](../design/rover-arm.md)). It has a 3D lidar and a
height map built from it (ADR 0023), no camera. A rock of 6 to 12 cm is a few raised cells in
that map; the ground around it can be a slope, and part of it may not have been seen yet.

## Decision

`ihrs::algo::perception::findBumps` marks a known cell as raised when it stands more than
4 cm above the median of the known cells on a ring 0.2 to 0.4 m around it, and needs at least
six known ring cells to judge. The median follows a slope and ignores the object itself. Raised
cells touching each other form one object; objects wider than 30 cm (big rocks, ridges) are
left out. Each result has its highest point and its size.

## Alternatives considered

- Cluster the raw lidar points above the ground: finer, but needs the ground first anyway and
  every program that wants objects would need the raw points.
- A camera and image detection: the most realistic, much more code before the arm moves; left
  for later.
- Compare a cell to a plane fitted around it: a rock on the fitting ring tilts the plane; the
  median shrugs it off.

## Consequences

Detection reuses the height map the planners already have and is cheap. Its resolution is the
map's (0.1 m in the demo), so objects under about two cells across may show as one cell, and
nothing under 4 cm is found. Objects lying close together merge into one.
