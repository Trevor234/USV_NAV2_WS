#pragma once

#include <cmath>
#include <cstdint>

#include "usv_perception/water_cloud_filter_backend.hpp"

#ifdef __CUDACC__
#define USV_WATER_HD __host__ __device__
#else
#define USV_WATER_HD
#endif

namespace usv_perception
{
constexpr double scan_pi = 3.14159265358979323846;

struct Voxel
{
  int64_t x, y, z;

  USV_WATER_HD bool operator==(const Voxel & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

USV_WATER_HD inline uint64_t voxelHash(Voxel key)
{
  uint64_t hash = static_cast<uint64_t>(key.x) * 0x9e3779b185ebca87ULL ^
    static_cast<uint64_t>(key.y) * 0xc2b2ae3d27d4eb4fULL ^
    static_cast<uint64_t>(key.z) * 0x165667b19e3779f9ULL;
  hash ^= hash >> 33;
  hash *= 0xff51afd7ed558ccdULL;
  return hash ^ (hash >> 33);
}

USV_WATER_HD inline bool finite(Point3 p)
{
#ifdef __CUDA_ARCH__
  return isfinite(p.x) && isfinite(p.y) && isfinite(p.z);
#else
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
#endif
}

USV_WATER_HD inline bool passes(Point3 p, Point3 origin, const WaterFilterConfig & c)
{
  if (!finite(p)) {return false;}
  const double dx = static_cast<double>(p.x) - origin.x;
  const double dy = static_cast<double>(p.y) - origin.y;
  const double dz = static_cast<double>(p.z) - origin.z;
  const double range_sq = dx * dx + dy * dy + dz * dz;
  return range_sq >= c.min_range * c.min_range && range_sq <= c.max_range * c.max_range &&
         !(p.x >= c.hull_min_x && p.x <= c.hull_max_x &&
         p.y >= c.hull_min_y && p.y <= c.hull_max_y) && p.z >= c.z_min && p.z <= c.z_max;
}

USV_WATER_HD inline int64_t voxelAxis(double value, double origin, double offset, double size)
{
  return static_cast<int64_t>(floor(((value - origin) + offset) / size));
}

USV_WATER_HD inline Voxel voxelKey(
  Point3 p, Point3 origin, double ox, double oy, double oz, double size)
{
  return {voxelAxis(p.x, origin.x, ox, size), voxelAxis(p.y, origin.y, oy, size),
    voxelAxis(p.z, origin.z, oz, size)};
}

USV_WATER_HD inline double scanStep(std::size_t bins)
{
  return 2.0 * scan_pi / static_cast<double>(bins);
}

USV_WATER_HD inline float scanRange(Point3 p)
{
  const double x = p.x, y = p.y;
  return static_cast<float>(sqrt(x * x + y * y));
}

USV_WATER_HD inline std::size_t scanIndex(Point3 p, std::size_t bins, double step)
{
  const double azimuth = atan2(static_cast<double>(p.y), static_cast<double>(p.x));
  // Equivalent to rounding to the nearest beam, with a common tie-break for
  // host/device atan2 values that differ by a few floating point ulps.
  return static_cast<std::size_t>(floor((azimuth + scan_pi) / step + 0.5 + 1.e-10)) % bins;
}
}  // namespace usv_perception
