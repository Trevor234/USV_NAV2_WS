#include <cuda_runtime.h>
#include <math_constants.h>
#include <curand_kernel.h>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "usv_mppi_cuda/mppi_math.hpp"
#include "usv_mppi_cuda/mppi_solver.hpp"

namespace usv_mppi_cuda
{
namespace
{
using RandomState = curandStatePhilox4_32_10_t;
constexpr int rollout_block = 128;
constexpr int warps = reduction_lanes / 32;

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

  void upload(std::size_t size, cudaStream_t stream) const
  {
    if (size == 0) {return;}
    if (!device || !host || size > capacity) {
      throw std::out_of_range("CUDA buffer upload exceeds allocated pinned capacity");
    }
    check(cudaMemcpyAsync(device, host, size * sizeof(T), cudaMemcpyHostToDevice, stream),
      "cudaMemcpyAsync(H2D)");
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

__global__ void initializeNoiseStates(RandomState * states, unsigned long long seed, int batch)
{
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k < batch) {curand_init(seed, k, 0, states + k);}
}

__global__ void generateNoiseKernel(Settings c, RandomState * states, Control * noise)
{
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k >= c.batch_size) {return;}
  auto random = states[k];
  const float rho = c.noise_corr_rho;
  const float innovation = sqrtf(1.0f - rho * rho);
  Control last{};
  for (int t = 0; t < c.time_steps; ++t) {
    const float gain = t ? innovation : 1.0f;
    const auto radius = curand(&random);
    const auto angle_bits = curand(&random);
    last = correlatedNoise(c, last, normalPair(radius, angle_bits), gain);
    noise[static_cast<std::size_t>(t) * c.batch_size + k] = last;
  }
  states[k] = random;
}

__global__ void fusedRolloutCostKernel(
  Settings c, const Problem * p, Control previous, const Control * nominal,
  const Control * guide, const Control * noise, SampleScore * scores)
{
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k < c.batch_size) {
    scores[k] = rollout(c, *p, previous, k, nominal, guide, noise);
  }
}

__device__ Reduction warpBest(Reduction value, int lane)
{
  for (int offset = 16; offset; offset /= 2) {
    const Reduction other{__shfl_down_sync(0xffffffff, value.cost, offset),
      __shfl_down_sync(0xffffffff, value.best, offset),
      __shfl_down_sync(0xffffffff, value.collided, offset)};
    if (lane < offset) {value = merge(value, other);}
  }
  return value;
}

__global__ void reduceCostsKernel(int batch, const SampleScore * scores, Reduction * result)
{
  __shared__ double costs[warps];
  __shared__ int best[warps], collided[warps];
  const int lane = threadIdx.x % 32, warp = threadIdx.x / 32;
  Reduction local{CUDART_INF, batch, 0};
  for (int k = threadIdx.x; k < batch; k += blockDim.x) {
    local = merge(local, {scores[k].cost, k, scores[k].collisions > 0});
  }
  local = warpBest(local, lane);
  if (lane == 0) {
    costs[warp] = local.cost;
    best[warp] = local.best;
    collided[warp] = local.collided;
  }
  __syncthreads();
  if (warp == 0) {
    const auto total = warpBest(lane < warps ?
      Reduction{costs[lane], best[lane], collided[lane]} : Reduction{CUDART_INF, batch, 0}, lane);
    if (lane == 0) {*result = total;}
  }
}

__global__ void computeWeights(
  Settings c, const SampleScore * scores, const Reduction * best, double * weights)
{
  const int k = blockIdx.x * blockDim.x + threadIdx.x;
  if (k < c.batch_size) {
    weights[k] = weight(scores[k].cost, best->cost, c.temperature);
  }
}

__device__ WeightedControl warpSum(WeightedControl value, int lane)
{
  for (int offset = 16; offset; offset /= 2) {
    const WeightedControl other{__shfl_down_sync(0xffffffff, value.a, offset),
      __shfl_down_sync(0xffffffff, value.b, offset),
      __shfl_down_sync(0xffffffff, value.weight, offset)};
    if (lane < offset) {value = sum(value, other);}
  }
  return value;
}


//MPPI 的核心更新步骤，负责按每个采样轨迹的 Softmax 权重，对所有采样控制序列做加权平均，得到每个时间步 
// 𝑡
__global__ void softmaxUpdateKernel(
  Settings c, const Problem * p, Control previous, const Control * nominal, const Control * guide,
  const Control * noise, const double * weights, Control * result)
{
  __shared__ double a[warps], b[warps], wsum[warps];
  const int t = blockIdx.x, lane = threadIdx.x % 32, warp = threadIdx.x / 32;
  WeightedControl partial{};
  for (int k = threadIdx.x; k < c.batch_size; k += blockDim.x) {
    const double w = weights[k];
    if (w == 0.0) {continue;}
    Control last = previous;
    // Replay only the rate projection; fused rollouts never store trajectories.
    for (int j = 0; j <= t; ++j) {
      last = project(c, candidate(k, j, nominal, guide, noise, c.batch_size),
        last, j ? c.model_dt : c.control_dt, p->speed_limit, p->speed_limit_override);
    }
    partial = sum(partial, {w * last.a, w * last.b, w});
  }
  partial = warpSum(partial, lane);
  if (lane == 0) {
    a[warp] = partial.a;
    b[warp] = partial.b;
    wsum[warp] = partial.weight;
  }
  __syncthreads();
  if (warp == 0) {
    const auto total = warpSum(
      lane < warps ? WeightedControl{a[lane], b[lane], wsum[lane]} : WeightedControl{}, lane);
    if (lane == 0) {result[t] = normalized(total);}
  }
}

//刚算出的 Softmax 加权平均控制序列 weighted 
// 整理成可安全执行的最终控制序列 selected，
// 并生成下一周期的热启动序列 shifted。
__global__ void smoothSequenceKernel(
  Settings c, const Problem * p, Control previous, const Reduction * best,
  const Control * nominal, const Control * guide, const Control * noise,
  const Control * weighted, Control * selected, Control * shifted)
{
  finalizeSequence(c, *p, previous, best->best, nominal, guide, noise, weighted, selected);
  shiftControlSequence(c, selected, shifted);
}

class CudaSolver final : public MppiSolver
{
public:
  CudaSolver(Settings settings, std::size_t max_map_cells)
  : MppiSolver(settings, 4096, max_map_cells)
  {
    //一次性分配全部工作区缓冲：
    // Buffer<T>::allocate(size, pinned) 会调用 cudaMalloc；
    // 当 pinned = true 时额外调用 cudaMallocHost 分配页锁定主机内存（Pinned Memory）
    // 以便在 iterate 中做真正的异步 DMA 拷贝（cudaMemcpyAsync）。
    // 需要和 CPU 交互的缓冲都开启 pinned = true：
    const auto & c = settings_;
    map_.allocate(std::max<std::size_t>(1, max_map_cells), true);
    problem_.allocate(1, true);
    nominal_device_.allocate(c.time_steps, true);
    guide_device_.allocate(c.time_steps, true);
    output_.allocate(c.time_steps, true);
    shifted_.allocate(c.time_steps, true);
    weighted_.allocate(c.time_steps);
    noise_.allocate(static_cast<std::size_t>(c.batch_size) * c.time_steps, true);
    scores_device_.allocate(c.batch_size, true);
    random_.allocate(c.batch_size);
    weights_.allocate(c.batch_size);
    best_.allocate(1);
    const int blocks = (c.batch_size + rollout_block - 1) / rollout_block;
    initializeNoiseStates<<<blocks, rollout_block, 0, stream_.handle>>>(
      random_.device, c.seed, c.batch_size);
    check(cudaGetLastError(), "initializeNoiseStates");
    stream_.synchronize();
  }

  const char * backend() const override {return "cuda";}

private:
  void iterate(const Problem & p, const Control * fixed_noise) override
  {
    const auto & c = settings_;
    const auto stream = stream_.handle;
    *problem_.host = p;
    if (p.map.cells) {
      const auto size = static_cast<std::size_t>(p.map.width) * p.map.height;
      map_.uploadFrom(p.map.cells, size, stream);
      problem_.host->map.cells = map_.device;
    }
    problem_.upload(1, stream);
    nominal_device_.uploadFrom(nominal_.data(), c.time_steps, stream);
    guide_device_.uploadFrom(guide_.data(), c.time_steps, stream);
    const int blocks = (c.batch_size + rollout_block - 1) / rollout_block;
    if (fixed_noise) {
      const auto size = static_cast<std::size_t>(c.batch_size) * c.time_steps;
      noise_.uploadFrom(fixed_noise, size, stream);
    } else {
      generateNoiseKernel<<<blocks, rollout_block, 0, stream>>>(c, random_.device, noise_.device);
    }
    fusedRolloutCostKernel<<<blocks, rollout_block, 0, stream>>>(
      c, problem_.device, previous_, nominal_device_.device, guide_device_.device,
      noise_.device, scores_device_.device);
    reduceCostsKernel<<<1, reduction_lanes, 0, stream>>>(c.batch_size, scores_device_.device,
      best_.device);
    computeWeights<<<blocks, rollout_block, 0, stream>>>(
      c, scores_device_.device, best_.device, weights_.device);
    softmaxUpdateKernel<<<c.time_steps, reduction_lanes, 0, stream>>>(
      c, problem_.device, previous_, nominal_device_.device, guide_device_.device,
      noise_.device, weights_.device, weighted_.device);
    smoothSequenceKernel<<<1, 1, 0, stream>>>(
      c, problem_.device, previous_, best_.device, nominal_device_.device, guide_device_.device,
      noise_.device, weighted_.device, output_.device, shifted_.device);
    check(cudaGetLastError(), "MPPI kernel launch");
    scores_device_.download(c.batch_size, stream);
    output_.download(c.time_steps, stream);
    shifted_.download(c.time_steps, stream);
    stream_.synchronize();
    std::copy_n(scores_device_.host, c.batch_size, scores_.begin());
    std::copy_n(output_.host, c.time_steps, selected_.begin());
    std::copy_n(shifted_.host, c.time_steps, next_nominal_.begin());
  }

  Buffer<Problem> problem_;
  Buffer<unsigned char> map_;
  Buffer<Control> nominal_device_, guide_device_, noise_, weighted_, output_, shifted_;
  Buffer<SampleScore> scores_device_;
  Buffer<double> weights_;
  Buffer<Reduction> best_;
  Buffer<RandomState> random_;
  // Declared last so stream_ is synchronized and destroyed before any buffer is freed.
  Stream stream_;
};
}  // namespace

bool cudaDevicePresent()
{
  int count{};
  const cudaError_t status = cudaGetDeviceCount(&count);
  if (status != cudaSuccess) {
    (void)cudaGetLastError();
    return false;
  }
  return count > 0;
}

std::unique_ptr<MppiSolver> makeCudaSolver(Settings settings, std::size_t max_map_cells)
{
  return std::make_unique<CudaSolver>(settings, max_map_cells);
}
}  // namespace usv_mppi_cuda
