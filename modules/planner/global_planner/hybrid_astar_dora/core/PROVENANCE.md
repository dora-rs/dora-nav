# Vendored code in this module

## reeds_shepp.h / reeds_shepp.cpp

- Upstream: https://github.com/ompl/ompl, tag 1.7.0
  - `src/ompl/base/spaces/src/ReedsSheppStateSpace.cpp`
  - `src/ompl/base/spaces/ReedsSheppStateSpace.h`
- License: BSD-3-Clause (Copyright (c) 2010, Rice University). The license header is kept verbatim at the top of both files.
- Reference copy (outside the repo): `~/nvme/dora-lab/hunter/vendor/ompl_rs/`
- Modifications:
  - Plain `SE2 {x, y, yaw}` instead of `ompl::base::State` / `SE2StateSpace`; no `StateSpace` base class, no `MotionValidator`, no `ReedsSheppMotionValidator`, no boost, no OMPL headers.
  - Class `ReedsShepp` with `distance(a, b)` and `interpolate(a, b, t, int* dir)`; `dir` is the new output (+1 forward, -1 reverse at that point of the path, from the sign of the current segment length).
  - Path-word math (the 48 path words, `reedsShepp(x, y, phi)`) is unchanged, except `std::` qualifiers and `pi` as a literal; the path type table and path struct moved into an anonymous namespace.
  - `interpolate` yaw wrap uses `mod2pi` (same result as OMPL's `SO2::enforceBounds`).
