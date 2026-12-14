#include <cuda_runtime.h>
#include <math_constants.h>
#include <cub/device/device_select.cuh>

#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "usv_perception/virtual_scan.hpp"
#include "usv_perception/water_filter_math.hpp"

namespace usv_perception
{
namespace
{
constexpr int block_size = 256;

void check(cudaError_t result)
{
  if (result != cudaSuccess) {throw std::runtime_error(cudaGetErrorString(result));}
}

template<typename T>
struct Buffer
{
  T * device{};
  T * host{};
  ~Buffer()
  {
    if (device) {cudaFree(device);}
    if (host) {cudaFreeHost(host);}
  }

  void allocate(std::size_t size, bool pinned = false)
  {
    check(cudaMalloc(&device, size * sizeof(T)));
    if (pinned) {check(cudaMallocHost(&host, size * sizeof(T)));}
  }

  void download(std::size_t size, cudaStream_t stream)
  {
    check(cudaMemcpyAsync(host, device, size * sizeof(T), cudaMemcpyDeviceToHost, stream));
  }
};

struct Stream
{
  cudaStream_t handle{};
  Stream() {check(cudaStreamCreateWithFlags(&handle, cudaStreamNonBlocking));}
  ~Stream() {cudaStreamDestroy(handle);}
};

int tableCapacity(int points)
{
  int capacity = 2;
  while (capacity / 2 < points) {capacity *= 2;}
  return capacity;
}

__global__ void filterPoints(
  const Point3 * points, int count, Point3 origin, WaterFilterConfig c,
  double ox, double oy, double oz, Voxel * keys, int * slots)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) {return;}
  const auto p = points[i];
  const bool valid = passes(p, origin, c);
  slots[i] = valid ? 0 : -1;
  if (valid) {keys[i] = voxelKey(p, origin, ox, oy, oz, c.voxel_size);}
}

__global__ void countVoxels(
  const Voxel * keys, int count, int capacity, int * entries, int * counts, int * slots)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count || slots[i] < 0) {return;}
  const int mask = capacity - 1;
  const auto key = keys[i];
  int slot = static_cast<int>(voxelHash(key) & mask);
  for (;;) {
    // Entries contain point indices. Every key is computed before this
    // kernel starts, so contenders can read a winning key immediately.
    const int previous = atomicCAS(entries + slot, 0, i + 1);
    if (previous == 0 || keys[previous - 1] == key) {
      slots[i] = slot;
      atomicAdd(counts + slot, 1);
      return;
    }
    slot = (slot + 1) & mask;
  }
}

__global__ void clearScan(int bins, unsigned int * ranges)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < bins) {ranges[i] = __float_as_uint(CUDART_INF_F);}
}

__global__ void extractObstacles(
  const Point3 * points, int count, const int * slots, const int * counts,
  std::size_t min_points, std::size_t bins, double step, float min_range, float max_range,
  unsigned char * flags, unsigned int * ranges)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) {return;}
  const int slot = slots[i];
  const bool keep = slot >= 0 && static_cast<std::size_t>(counts[slot]) >= min_points;
  flags[i] = keep;
  if (keep && ranges) {
    const auto p = points[i];
    const float distance = scanRange(p);
    if (isfinite(distance) && distance >= min_range && distance <= max_range) {
      atomicMin(ranges + scanIndex(p, bins, step), __float_as_uint(distance));
    }
  }
}

class CudaWaterCloudFilter final : public WaterCloudFilterBackend
{
public:
  CudaWaterCloudFilter(WaterFilterConfig config, int max_points, int bins)
  : config_(config), capacity_(max_points), bins_(bins)
  {
    validateWaterFilterConfig(config, bins);
    const int table_size = tableCapacity(max_points);
    input_.allocate(max_points, true);
    output_.allocate(max_points, true);
    keys_.allocate(max_points);
    slots_.allocate(max_points);
    entries_.allocate(table_size);
    counts_.allocate(table_size);
    flags_.allocate(max_points);
    ranges_.allocate(bins, true);
    count_.allocate(1, true);
    check(cub::DeviceSelect::Flagged(nullptr, cub_bytes_, input_.device, flags_.device,
      output_.device, count_.device, max_points, stream_.handle));
    cub_.allocate(cub_bytes_);
  }

  const char * backend() const override {return "cuda";}

  void filter(
    const std::vector<Point3> & points, Point3 origin, std::vector<Point3> & output) override
  {
    run(points, origin, output, nullptr);
  }

  void filterAndScan(
    const std::vector<Point3> & points, Point3 origin, std::vector<Point3> & output,
    sensor_msgs::msg::LaserScan & scan) override
  {
    run(points, origin, output, &scan);
  }

private:
  void run(
    const std::vector<Point3> & points, Point3 origin, std::vector<Point3> & output,
    sensor_msgs::msg::LaserScan * scan)
  {
    if (points.size() > static_cast<std::size_t>(capacity_)) {
      throw std::length_error("Water cloud exceeds CUDA max_points capacity");
    }
    if (scan) {
      setVirtualScanGeometry(*scan, bins_, config_.min_range, config_.max_range);
      scan->ranges.resize(bins_);
    }
    if (points.empty() || !finite(origin)) {
      output.clear();
      if (scan) {
        std::fill(scan->ranges.begin(), scan->ranges.end(), std::numeric_limits<float>::infinity());
      }
      return;
    }

    const auto stream = stream_.handle;
    const int n = static_cast<int>(points.size());
    const int table_size = tableCapacity(n);
    std::copy(points.begin(), points.end(), input_.host);
    check(cudaMemcpyAsync(input_.device, input_.host, n * sizeof(Point3),
      cudaMemcpyHostToDevice, stream));
    check(cudaMemsetAsync(entries_.device, 0, table_size * sizeof(int), stream));
    check(cudaMemsetAsync(counts_.device, 0, table_size * sizeof(int), stream));
    if (scan) {
      clearScan<<<(bins_ + block_size - 1) / block_size, block_size, 0, stream>>>(
        bins_, ranges_.device);
    }
    const int blocks = (n + block_size - 1) / block_size;
    const double size = config_.voxel_size;
    filterPoints<<<blocks, block_size, 0, stream>>>(
      input_.device, n, origin, config_, std::fmod(origin.x, size), std::fmod(origin.y, size),
      std::fmod(origin.z, size), keys_.device, slots_.device);
    countVoxels<<<blocks, block_size, 0, stream>>>(
      keys_.device, n, table_size, entries_.device, counts_.device, slots_.device);
    extractObstacles<<<blocks, block_size, 0, stream>>>(
      input_.device, n, slots_.device, counts_.device, config_.min_points_per_voxel,
      bins_, scanStep(bins_), config_.min_range, config_.max_range, flags_.device,
      scan ? ranges_.device : nullptr);
    check(cudaGetLastError());
    check(cub::DeviceSelect::Flagged(cub_.device, cub_bytes_, input_.device, flags_.device,
      output_.device, count_.device, n, stream));
    // Transfer the bounded input count in one batch to avoid a second
    // synchronization just to read the selected count.
    output_.download(n, stream);
    count_.download(1, stream);
    if (scan) {ranges_.download(bins_, stream);}
    check(cudaStreamSynchronize(stream));
    output.assign(output_.host, output_.host + *count_.host);
    if (scan) {
      static_assert(sizeof(float) == sizeof(unsigned int));
      std::memcpy(scan->ranges.data(), ranges_.host, bins_ * sizeof(float));
    }
  }

  WaterFilterConfig config_;
  int capacity_, bins_;
  Stream stream_;
  Buffer<Point3> input_, output_;
  Buffer<Voxel> keys_;
  Buffer<int> entries_, counts_, slots_, count_;
  Buffer<unsigned int> ranges_;
  Buffer<unsigned char> flags_, cub_;
  std::size_t cub_bytes_{};
};
}  // namespace

bool cudaWaterDevicePresent()
{
  int count{};
  return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

std::unique_ptr<WaterCloudFilterBackend> makeCudaWaterCloudFilter(
  WaterFilterConfig config, std::size_t max_points, std::size_t bins)
{
  return std::make_unique<CudaWaterCloudFilter>(config, max_points, bins);
}
}  // namespace usv_perception
