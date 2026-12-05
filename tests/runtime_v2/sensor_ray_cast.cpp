// Test-only ray caster for the P4B LiDAR stand-in (design §19.5 render budget): the same algorithm and float
// arithmetic as sensor_render.SurfaceModel.cast_reference (numpy), so both give identical ranges. Built into
// build-execution-v2 as a shared library and called through ctypes; no Dora, devices or sockets.
// Compile without FMA contraction (-ffp-contract=off) so float32 steps round exactly like numpy.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

extern "C" int sensor_ray_cast(const uint8_t* df, int64_t nx, int64_t ny, int64_t nz, const double* grid_origin,
                               double voxel, const double* origins, const double* directions, int64_t n,
                               double min_range, double max_range, int64_t max_steps, double* out) {
  if (!df || !grid_origin || !origins || !directions || !out || n < 0 || nx <= 0 || ny <= 0 || nz <= 0 || !(voxel > 0))
    return 1;
  const double shape[3] = {double(nx), double(ny), double(nz)};
  const int32_t top[3] = {int32_t(nx - 1), int32_t(ny - 1), int32_t(nz - 1)};
  const int64_t sx = ny * nz, sy = nz;
  const double inf = std::numeric_limits<double>::infinity();
  for (int64_t r = 0; r < n; ++r) {
    out[r] = std::numeric_limits<double>::quiet_NaN();
    double o[3], d[3], lo = -inf, hi = inf;
    for (int a = 0; a < 3; ++a) {
      o[a] = (origins[3 * r + a] - grid_origin[a]) / voxel;
      d[a] = directions[3 * r + a];
      const double inv = 1.0 / d[a];
      double t1 = (0.0 - o[a]) * inv, t2 = (shape[a] - o[a]) * inv;
      if (std::isnan(t1)) t1 = -inf;
      if (std::isnan(t2)) t2 = inf;
      lo = std::max(lo, std::min(t1, t2));
      hi = std::min(hi, std::max(t1, t2));
    }
    const double leave = std::min(hi - 1e-6, max_range / voxel);
    const double t0 = std::max(min_range / voxel, lo + 1e-6);
    if (!(t0 < leave)) continue;
    const float of[3] = {float(o[0]), float(o[1]), float(o[2])};
    const float dfl[3] = {float(d[0]), float(d[1]), float(d[2])};
    float t = float(t0);
    const float lf = float(leave);
    for (int64_t step = 0; step < max_steps; ++step) {
      int32_t ijk[3];
      for (int a = 0; a < 3; ++a) {
        const float p = of[a] + t * dfl[a];
        ijk[a] = std::min(int32_t(p), top[a]);
      }
      const uint8_t k = df[ijk[0] * sx + ijk[1] * sy + ijk[2]];
      if (k == 0) {
        out[r] = double(t) * voxel;
        break;
      }
      t = t + std::max(float(k) - 1.0f, 0.5f);
      if (!(t < lf)) break;
    }
  }
  return 0;
}
