#include <cuda_runtime.h>
#include <math_constants.h>
#include <cub/device/device_select.cuh>

#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "usv_perception/virtual_scan.hpp"
#include "usv_perception/water_filter_math.hpp"

namespace usv_perception
{
namespace
{
constexpr int block_size = 256;

void check(cudaError_t result, const char * context = nullptr)
{
  if (result != cudaSuccess) {
    std::string message = context ? std::string(context) + ": " : std::string();
    message += cudaGetErrorName(result);
    message += " (";
    message += cudaGetErrorString(result);
    message += ')';
    throw std::runtime_error(message);
  }
}

template<typename T>
struct Buffer
{
  static_assert(std::is_trivially_copyable_v<T>, "CUDA Buffer<T> requires trivially copyable T");

  T * device{};
  T * host{};
  std::size_t capacity{};

  Buffer() = default;
  ~Buffer() noexcept {reset();}

  Buffer(const Buffer &) = delete;
  Buffer & operator=(const Buffer &) = delete;
  Buffer(Buffer &&) = delete;
  Buffer & operator=(Buffer &&) = delete;

  void reset() noexcept
  {
    if (device) {
      (void)cudaFree(device);
      device = nullptr;
    }
    if (host) {
      (void)cudaFreeHost(host);
      host = nullptr;
    }
    capacity = 0;
  }

  void allocate(std::size_t size, bool pinned = false)
  {
    if (size == 0) {
      throw std::invalid_argument("CUDA buffer allocation size must be positive");
    }
    if (size > std::numeric_limits<std::size_t>::max() / sizeof(T)) {
      throw std::overflow_error("CUDA buffer allocation byte size overflow");
    }
    reset();
    const std::size_t bytes = size * sizeof(T);
    T * new_device = nullptr;
    T * new_host = nullptr;
    check(cudaMalloc(&new_device, bytes), "cudaMalloc");
    if (pinned) {
      const cudaError_t host_status = cudaMallocHost(&new_host, bytes);
      if (host_status != cudaSuccess) {
        (void)cudaFree(new_device);
        check(host_status, "cudaMallocHost");
      }
    }
    device = new_device;
    host = new_host;
    capacity = size;
  }

  void uploadFrom(const T * src, std::size_t size, cudaStream_t stream)
  {
    if (size == 0) {return;}
    if (!src || !device || !host || size > capacity) {
      throw std::out_of_range("CUDA buffer upload exceeds allocated pinned capacity");
    }
    std::copy_n(src, size, host);
    check(cudaMemcpyAsync(device, host, size * sizeof(T), cudaMemcpyHostToDevice, stream),
      "cudaMemcpyAsync(H2D)");
  }

  void download(std::size_t size, cudaStream_t stream) const
  {
    if (size == 0) {return;}
    if (!device || !host || size > capacity) {
      throw std::out_of_range("CUDA buffer download exceeds allocated pinned capacity");
    }
    check(cudaMemcpyAsync(host, device, size * sizeof(T), cudaMemcpyDeviceToHost, stream),
      "cudaMemcpyAsync(D2H)");
  }

  void zero(std::size_t size, cudaStream_t stream) const
  {
    if (size == 0) {return;}
    if (!device || size > capacity) {
      throw std::out_of_range("CUDA buffer zero exceeds allocated capacity");
    }
    check(cudaMemsetAsync(device, 0, size * sizeof(T), stream), "cudaMemsetAsync");
  }
};

struct Stream
{
  cudaStream_t handle{};

  Stream()
  {
    check(cudaStreamCreateWithFlags(&handle, cudaStreamNonBlocking), "cudaStreamCreateWithFlags");
  }

  ~Stream() noexcept {reset();}

  Stream(const Stream &) = delete;
  Stream & operator=(const Stream &) = delete;
  Stream(Stream &&) = delete;
  Stream & operator=(Stream &&) = delete;

  void synchronize() const
  {
    if (!handle) {
      throw std::logic_error("Cannot synchronize an invalid CUDA stream");
    }
    check(cudaStreamSynchronize(handle), "cudaStreamSynchronize");
  }

  void reset() noexcept
  {
    if (handle) {
      (void)cudaStreamSynchronize(handle);
      (void)cudaStreamDestroy(handle);
      handle = nullptr;
    }
  }
};

int tableCapacity(int points)
{
  if (points <= 0 || points > (1 << 29)) {
    throw std::invalid_argument("Water filter CUDA point capacity out of range");
  }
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
      output_.device, count_.device, max_points, stream_.handle), "cub::DeviceSelect::Flagged(query)");
    cub_.allocate(std::max<std::size_t>(1, cub_bytes_));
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
    input_.uploadFrom(points.data(), points.size(), stream);
    entries_.zero(table_size, stream);
    counts_.zero(table_size, stream);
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
    check(cudaGetLastError(), "water cloud filter kernel launch");
    check(cub::DeviceSelect::Flagged(cub_.device, cub_bytes_, input_.device, flags_.device,
      output_.device, count_.device, n, stream), "cub::DeviceSelect::Flagged");
    // Transfer the bounded input count in one batch to avoid a second
    // synchronization just to read the selected count.
    output_.download(n, stream);
    count_.download(1, stream);
    if (scan) {ranges_.download(bins_, stream);}
    stream_.synchronize();
    const int selected = *count_.host;
    if (selected < 0 || selected > n) {
      throw std::runtime_error("CUDA water cloud filter returned out-of-range obstacle count");
    }
    output.assign(output_.host, output_.host + selected);
    if (scan) {
      static_assert(sizeof(float) == sizeof(unsigned int));
      std::memcpy(scan->ranges.data(), ranges_.host, bins_ * sizeof(float));
    }
  }

  WaterFilterConfig config_;
  int capacity_, bins_;
  Buffer<Point3> input_, output_;
  Buffer<Voxel> keys_;
  Buffer<int> entries_, counts_, slots_, count_;
  Buffer<unsigned int> ranges_;
  Buffer<unsigned char> flags_, cub_;
  std::size_t cub_bytes_{};
  // Declared last so stream_ is synchronized and destroyed before any buffer is freed.
  Stream stream_;
};
}  // namespace

bool cudaWaterDevicePresent()
{
  int count{};
  const cudaError_t status = cudaGetDeviceCount(&count);
  if (status != cudaSuccess) {
    (void)cudaGetLastError();
    return false;
  }
  return count > 0;
}

std::unique_ptr<WaterCloudFilterBackend> makeCudaWaterCloudFilter(
  WaterFilterConfig config, std::size_t max_points, std::size_t bins)
{
  if (max_points == 0 || max_points > (1u << 29) ||
    bins > static_cast<std::size_t>(std::numeric_limits<int>::max()))
  {
    throw std::invalid_argument("Water filter CUDA dimensions out of range");
  }
  return std::make_unique<CudaWaterCloudFilter>(
    config, static_cast<int>(max_points), static_cast<int>(bins));
}
}  // namespace usv_perception
