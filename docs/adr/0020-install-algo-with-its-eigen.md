# 0020. Install `ihrs::algo` with the Eigen headers it was built with

- Status: Accepted
- Date: 2026-12-18

## Context

The demo robot, a separate project, needs the occupancy grid and the planners of
`ihrs::algo`, but `cmake --install` left the library out. Its public types
(`Vector2`, `Pose2D`) are Eigen matrices, so whoever uses it also needs Eigen headers.
InHouseROS builds against its own copy of Eigen, a git submodule. The library also
linked SDL2 privately, which a static library passes on to its users anyway.

## Decision

`ihrs::algo` is installed and exported like the other libraries. The Eigen headers from
the submodule are installed under `include/ihrs/third_party/eigen3`, with Eigen's
license files, and the exported target adds that folder as a system include path.

The SDL2 graph window moves to its own target, `ihrs_algo_viz`, built only when SDL2 is
found and used only by the examples. It and its header are not installed.

## Alternatives considered

- **Require a system Eigen (`find_dependency(Eigen3)`):** the usual CMake practice, but
  users need one more package, and its version may differ from the one the library was
  compiled with.
- **Keep `ihrs::algo` internal:** the demo would copy the algorithms, and stop showing
  what the library offers.

## Consequences

- `find_package(InHouseROS)` gives `ihrs::algo` with no extra setup.
- About 9 MB more headers in the install.
- A project that uses another Eigen version and `ihrs::algo` together has two copies on
  its include path; whichever comes first wins. Mixing them is unsafe.
- `ihrs::algo` no longer links SDL2; its examples get it from `ihrs_algo_viz`.
