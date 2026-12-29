// CUDA MPPI kernels and host class.
#include "gpu_mppi_controller/gpu_mppi.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <cuda_runtime.h>

namespace gpu_mppi
{

#define CUDA_CHECK(call) \
  do { \
    cudaError_t err_ = (call); \
    if (err_ != cudaSuccess) { \
      throw std::runtime_error(std::string("CUDA error at ") + __FILE__ + ":" + \
        std::to_string(__LINE__) + " - " + cudaGetErrorString(err_)); \
    } \
  } while (0)

struct DeviceRng {
    uint64_t s;
    __device__ inline DeviceRng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ULL + 0x1234567ULL) {}
    __device__ inline uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    __device__ inline float uni() {
        return ((next() >> 11) + 0.5f) * (1.0f / 9007199254740992.0f);
    }
    __device__ inline float normal() {
        // Draw u1 and u2 in a fixed order, since C++ leaves operand evaluation order unspecified.
        float u1 = uni();
        float u2 = uni();
        return sqrtf(-2.0f * logf(fmaxf(u1, 1e-7f))) * cosf(6.2831853f * u2);
    }
};

constexpr int kReduceThreads = 512;   // power of two, <= 1024
constexpr int kNoiseThreads  = 256;   // power of two
constexpr int kUpdateThreads = 128;

// Kernel 1: one thread per rollout; [t][k] noise layout gives coalesced access.
__global__ void mppiRolloutKernel(
    const State2D s0,
    const float goal_x,
    const float goal_y,
    const Command2D* __restrict__ d_U,
    const Command2D* __restrict__ d_prev_cmd,
    const uint8_t* __restrict__ d_costmap,
    CostmapMeta meta,
    MppiParamsCUDA P,
    uint64_t iter,
    float* __restrict__ d_costs,
    float* __restrict__ d_eps_v,
    float* __restrict__ d_eps_w)
{
    int k = blockDim.x * blockIdx.x + threadIdx.x;
    if (k >= P.K) return;

    DeviceRng rng(P.seed + iter * 7919ULL * (uint64_t)P.K + (uint64_t)k);
    State2D s = s0;
    Command2D pc = *d_prev_cmd;
    float total_cost = 0.0f;

    for (int t = 0; t < P.T; ++t) {
        float ev = (k == 0) ? 0.0f : P.sigma_v * rng.normal();
        float ew = (k == 0) ? 0.0f : P.sigma_w * rng.normal();

        Command2D c;
        c.v = fminf(fmaxf(d_U[t].v + ev, P.min_v), P.max_v);
        c.w = fminf(fmaxf(d_U[t].w + ew, -P.max_w), P.max_w);

        d_eps_v[static_cast<size_t>(t) * P.K + k] = c.v - d_U[t].v;
        d_eps_w[static_cast<size_t>(t) * P.K + k] = c.w - d_U[t].w;

        // Propagate kinematics
        s.x += c.v * cosf(s.yaw) * P.dt;
        s.y += c.v * sinf(s.yaw) * P.dt;
        s.yaw += c.w * P.dt;

        // 1. Costmap cost
        uint8_t cell_cost = meta.getCost(d_costmap, s.x, s.y);
        if (cell_cost >= INSCRIBED_INFLATED_OBSTACLE) {
            total_cost += P.w_collision;
        } else {
            total_cost += P.w_costmap * cell_cost;
        }

        // 2. Goal tracking
        float dx = goal_x - s.x;
        float dy = goal_y - s.y;
        total_cost += P.w_goal_dist * hypotf(dx, dy);

        float target_heading = atan2f(dy, dx);
        float head_err = remainderf(s.yaw - target_heading, 6.2831853f);
        total_cost += P.w_goal_angle * (head_err * head_err);

        // 3. Smoothness
        float dv = c.v - pc.v;
        float dw = c.w - pc.w;
        total_cost += P.w_dv * (dv * dv) + P.w_dw * (dw * dw);

        pc = c;
    }

    d_costs[k] = total_cost;
}

// Kernel 2: minimum rollout cost by tree reduction, stored in stats[0].
__global__ void minCostKernel(const float* __restrict__ costs, int K, float* __restrict__ stats)
{
    __shared__ float sh[kReduceThreads];
    float m = INFINITY;
    for (int k = threadIdx.x; k < K; k += blockDim.x) m = fminf(m, costs[k]);
    sh[threadIdx.x] = m;
    __syncthreads();
    for (int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (threadIdx.x < s) sh[threadIdx.x] = fminf(sh[threadIdx.x], sh[threadIdx.x + s]);
        __syncthreads();
    }
    if (threadIdx.x == 0) stats[0] = sh[0];
}

// Kernel 3: exponential weights and their sum, stored in stats[1].
__global__ void weightsKernel(const float* __restrict__ costs, int K, float lambda,
                              float* __restrict__ w, float* __restrict__ stats)
{
    __shared__ float sh[kReduceThreads];
    const float cmin = stats[0];
    float sum = 0.0f;
    for (int k = threadIdx.x; k < K; k += blockDim.x) {
        float wk = expf(-(costs[k] - cmin) / lambda);
        w[k] = wk;
        sum += wk;
    }
    sh[threadIdx.x] = sum;
    __syncthreads();
    for (int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (threadIdx.x < s) sh[threadIdx.x] += sh[threadIdx.x + s];
        __syncthreads();
    }
    if (threadIdx.x == 0) stats[1] = sh[0];
}

// Kernel 4: weighted noise sum per time step.
__global__ void weightedNoiseKernel(const float* __restrict__ w,
                                    const float* __restrict__ eps_v,
                                    const float* __restrict__ eps_w,
                                    int K, float* __restrict__ dU)
{
    __shared__ float shv[kNoiseThreads];
    __shared__ float shw[kNoiseThreads];
    const int t = blockIdx.x;
    const float* ev = eps_v + static_cast<size_t>(t) * K;
    const float* ew = eps_w + static_cast<size_t>(t) * K;

    float sv = 0.0f, sw = 0.0f;
    for (int k = threadIdx.x; k < K; k += blockDim.x) {
        float wk = w[k];
        sv += wk * ev[k];
        sw += wk * ew[k];
    }
    shv[threadIdx.x] = sv;
    shw[threadIdx.x] = sw;
    __syncthreads();
    for (int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (threadIdx.x < s) {
            shv[threadIdx.x] += shv[threadIdx.x + s];
            shw[threadIdx.x] += shw[threadIdx.x + s];
        }
        __syncthreads();
    }
    if (threadIdx.x == 0) {
        dU[2 * t]     = shv[0];
        dU[2 * t + 1] = shw[0];
    }
}

// Kernel 5: update, clamp, smooth, emit the command and shift the horizon.
__global__ void updateControlsKernel(Command2D* __restrict__ U,
                                     Command2D* __restrict__ U_nominal,   // smoothed, pre-shift (for viz)
                                     Command2D* __restrict__ prev_cmd,
                                     Command2D* __restrict__ out_cmd,
                                     const float* __restrict__ dU,
                                     const float* __restrict__ stats,
                                     MppiParamsCUDA P)
{
    extern __shared__ float sh_raw[];
    Command2D* su = reinterpret_cast<Command2D*>(sh_raw);   // updated + clamped
    Command2D* sm = su + P.T;                               // smoothed

    const float eta = stats[1];
    const float inv_eta = (eta > 1e-6f) ? (1.0f / eta) : 0.0f;

    for (int t = threadIdx.x; t < P.T; t += blockDim.x) {
        su[t].v = fminf(fmaxf(U[t].v + dU[2 * t] * inv_eta, P.min_v), P.max_v);
        su[t].w = fminf(fmaxf(U[t].w + dU[2 * t + 1] * inv_eta, -P.max_w), P.max_w);
    }
    __syncthreads();

    const int h = P.smooth_window / 2;
    for (int t = threadIdx.x; t < P.T; t += blockDim.x) {
        if (h <= 0) {
            sm[t] = su[t];
        } else {
            float sv = 0.0f, sw = 0.0f;
            int n = 0;
            for (int j = max(0, t - h); j <= min(P.T - 1, t + h); ++j) {
                sv += su[j].v;
                sw += su[j].w;
                ++n;
            }
            sm[t].v = sv / n;
            sm[t].w = sw / n;
        }
    }
    __syncthreads();

    for (int t = threadIdx.x; t < P.T; t += blockDim.x) {
        U_nominal[t] = sm[t];
        if (t + 1 < P.T) {
            U[t] = sm[t + 1];
        } else {
            U[t].v = 0.3f;
            U[t].w = 0.0f;
        }
    }
    if (threadIdx.x == 0) {
        *out_cmd = sm[0];
        *prev_cmd = sm[0];
    }
}

// Visualisation: re-propagate a subset of rollouts; run before U is shifted.
__global__ void sampleTrajectoriesKernel(
    const State2D s0,
    const Command2D* __restrict__ d_U,
    const float* __restrict__ d_eps_v,
    const float* __restrict__ d_eps_w,
    const float* __restrict__ d_costs,
    MppiParamsCUDA P,
    int n, int k_stride, int t_stride, int pts,
    float* __restrict__ out_xy,
    float* __restrict__ out_cost)
{
    int i = blockDim.x * blockIdx.x + threadIdx.x;
    if (i >= n) return;
    const int k = i * k_stride;

    State2D s = s0;
    float* o = out_xy + static_cast<size_t>(i) * pts * 2;
    o[0] = s.x;
    o[1] = s.y;
    int p = 1;
    for (int t = 0; t < P.T; ++t) {
        const float v = d_U[t].v + d_eps_v[static_cast<size_t>(t) * P.K + k];
        const float w = d_U[t].w + d_eps_w[static_cast<size_t>(t) * P.K + k];
        s.x += v * cosf(s.yaw) * P.dt;
        s.y += v * sinf(s.yaw) * P.dt;
        s.yaw += w * P.dt;
        if (((t + 1) % t_stride == 0 || t == P.T - 1) && p < pts) {
            o[2 * p] = s.x;
            o[2 * p + 1] = s.y;
            ++p;
        }
    }
    out_cost[i] = d_costs[k];
}


GpuMppi::GpuMppi(const MppiParamsCUDA & params)
: P_(params)
{
  P_.smooth_window = std::max(1, P_.smooth_window | 1);
  if (P_.K < 1 || P_.T < 1) {throw std::invalid_argument("GpuMppi: K and T must be >= 1");}
  // Shared memory holds 2*T commands (48 KB default limit).
  if (2 * P_.T * sizeof(Command2D) > 48 * 1024) {
    throw std::invalid_argument("GpuMppi: time_steps too large for shared memory");
  }

  CUDA_CHECK(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking));
  CUDA_CHECK(cudaMallocHost(&h_out_, sizeof(Command2D)));

  const size_t noise = static_cast<size_t>(P_.K) * P_.T;
  CUDA_CHECK(cudaMalloc(&d_U_, P_.T * sizeof(Command2D)));
  CUDA_CHECK(cudaMalloc(&d_U_nominal_, P_.T * sizeof(Command2D)));
  CUDA_CHECK(cudaMalloc(&d_prev_cmd_, sizeof(Command2D)));
  CUDA_CHECK(cudaMalloc(&d_out_cmd_, sizeof(Command2D)));
  CUDA_CHECK(cudaMalloc(&d_costs_, P_.K * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_weights_, P_.K * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_eps_v_, noise * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_eps_w_, noise * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_dU_, P_.T * 2 * sizeof(float)));
  CUDA_CHECK(cudaMalloc(&d_stats_, 2 * sizeof(float)));
  reset();
}

GpuMppi::~GpuMppi()
{
  cudaStreamSynchronize(stream_);
  cudaFree(d_owned_costmap_);
  cudaFree(d_U_); cudaFree(d_U_nominal_); cudaFree(d_prev_cmd_); cudaFree(d_out_cmd_);
  cudaFree(d_costs_); cudaFree(d_weights_); cudaFree(d_eps_v_); cudaFree(d_eps_w_);
  cudaFree(d_dU_); cudaFree(d_stats_);
  cudaFree(d_viz_xy_); cudaFree(d_viz_cost_);
  cudaFreeHost(h_viz_xy_); cudaFreeHost(h_viz_cost_);
  cudaFreeHost(h_out_);
  cudaStreamDestroy(stream_);
}

void GpuMppi::reset()
{
  std::vector<Command2D> U0(P_.T, Command2D{0.25f, 0.0f});
  CUDA_CHECK(cudaMemcpyAsync(d_U_, U0.data(), P_.T * sizeof(Command2D),
    cudaMemcpyHostToDevice, stream_));
  CUDA_CHECK(cudaMemsetAsync(d_prev_cmd_, 0, sizeof(Command2D), stream_));
  CUDA_CHECK(cudaMemsetAsync(d_out_cmd_, 0, sizeof(Command2D), stream_));
  CUDA_CHECK(cudaMemsetAsync(d_U_nominal_, 0, P_.T * sizeof(Command2D), stream_));
  CUDA_CHECK(cudaStreamSynchronize(stream_));   // U0 is a stack vector
}

void GpuMppi::setVelocityLimits(float max_v, float min_v, float max_w)
{
  P_.max_v = max_v;
  P_.min_v = std::min(min_v, max_v);
  P_.max_w = max_w;
}

void GpuMppi::setExternalCostmap(const uint8_t * d_costmap, const CostmapMeta & meta,
  cudaEvent_t ready)
{
  d_costmap_ = d_costmap;
  meta_ = meta;
  ready_event_ = ready;
}

void GpuMppi::uploadCostmap(const uint8_t * h_costmap, const CostmapMeta & meta)
{
  const size_t bytes = static_cast<size_t>(meta.width) * meta.height;
  if (bytes > owned_bytes_) {
    CUDA_CHECK(cudaStreamSynchronize(stream_));
    cudaFree(d_owned_costmap_);
    CUDA_CHECK(cudaMalloc(&d_owned_costmap_, bytes));
    owned_bytes_ = bytes;
  }
  // Synchronous, because the host costmap may change after return.
  CUDA_CHECK(cudaMemcpyAsync(d_owned_costmap_, h_costmap, bytes, cudaMemcpyHostToDevice, stream_));
  CUDA_CHECK(cudaStreamSynchronize(stream_));
  d_costmap_ = d_owned_costmap_;
  meta_ = meta;
  ready_event_ = nullptr;
}

Command2D GpuMppi::step(const State2D & s0, float gx, float gy)
{
  if (!d_costmap_) {throw std::runtime_error("GpuMppi::step: no costmap set");}
  last_s0_ = s0;
  if (ready_event_) {CUDA_CHECK(cudaStreamWaitEvent(stream_, ready_event_, 0));}

  const int grid = (P_.K + 127) / 128;
  mppiRolloutKernel<<<grid, 128, 0, stream_>>>(
    s0, gx, gy, d_U_, d_prev_cmd_, d_costmap_, meta_, P_, iter_,
    d_costs_, d_eps_v_, d_eps_w_);
  const int viz_n = viz_n_;
  if (viz_n > 0) {
    sampleTrajectoriesKernel<<<(viz_n + 127) / 128, 128, 0, stream_>>>(
      s0, d_U_, d_eps_v_, d_eps_w_, d_costs_, P_, viz_n, std::max(1, P_.K / viz_n),
      viz_stride_, viz_pts_, d_viz_xy_, d_viz_cost_);
  }
  minCostKernel<<<1, kReduceThreads, 0, stream_>>>(d_costs_, P_.K, d_stats_);
  weightsKernel<<<1, kReduceThreads, 0, stream_>>>(d_costs_, P_.K, P_.lambda, d_weights_, d_stats_);
  weightedNoiseKernel<<<P_.T, kNoiseThreads, 0, stream_>>>(d_weights_, d_eps_v_, d_eps_w_, P_.K, d_dU_);
  updateControlsKernel<<<1, kUpdateThreads, 2 * P_.T * sizeof(Command2D), stream_>>>(
    d_U_, d_U_nominal_, d_prev_cmd_, d_out_cmd_, d_dU_, d_stats_, P_);
  CUDA_CHECK(cudaGetLastError());

  CUDA_CHECK(cudaMemcpyAsync(h_out_, d_out_cmd_, sizeof(Command2D), cudaMemcpyDeviceToHost, stream_));
  if (viz_n > 0) {
    CUDA_CHECK(cudaMemcpyAsync(h_viz_xy_, d_viz_xy_,
      static_cast<size_t>(viz_n) * viz_pts_ * 2 * sizeof(float), cudaMemcpyDeviceToHost, stream_));
    CUDA_CHECK(cudaMemcpyAsync(h_viz_cost_, d_viz_cost_, viz_n * sizeof(float),
      cudaMemcpyDeviceToHost, stream_));
  }
  viz_last_n_ = viz_n;
  // After this sync the costmap view is no longer in use.
  CUDA_CHECK(cudaStreamSynchronize(stream_));
  ++iter_;
  return *h_out_;
}

std::vector<State2D> GpuMppi::getBestTrajectory()
{
  std::vector<Command2D> U(P_.T);
  CUDA_CHECK(cudaMemcpyAsync(U.data(), d_U_nominal_, P_.T * sizeof(Command2D),
    cudaMemcpyDeviceToHost, stream_));
  CUDA_CHECK(cudaStreamSynchronize(stream_));
  std::vector<State2D> traj(P_.T + 1);
  traj[0] = last_s0_;
  State2D s = last_s0_;
  for (int t = 0; t < P_.T; ++t) {
    s.x += U[t].v * std::cos(s.yaw) * P_.dt;
    s.y += U[t].v * std::sin(s.yaw) * P_.dt;
    s.yaw += U[t].w * P_.dt;
    traj[t + 1] = s;
  }
  return traj;
}

void GpuMppi::setSampleCapture(int n, int time_stride)
{
  n = std::max(0, std::min(n, P_.K));
  viz_stride_ = std::max(1, time_stride);
  // Points: start, every stride-th step and the last step.
  viz_pts_ = 1 + (P_.T + viz_stride_ - 1) / viz_stride_;
  const size_t floats = static_cast<size_t>(n) * viz_pts_ * 2;
  if (n > 0 && (floats > viz_cap_floats_ || n > viz_cap_n_)) {
    CUDA_CHECK(cudaStreamSynchronize(stream_));
    cudaFree(d_viz_xy_); cudaFree(d_viz_cost_);
    cudaFreeHost(h_viz_xy_); cudaFreeHost(h_viz_cost_);
    d_viz_xy_ = d_viz_cost_ = h_viz_xy_ = h_viz_cost_ = nullptr;
    viz_cap_floats_ = 0; viz_cap_n_ = 0;
    CUDA_CHECK(cudaMalloc(&d_viz_xy_, floats * sizeof(float)));
    CUDA_CHECK(cudaMalloc(&d_viz_cost_, n * sizeof(float)));
    CUDA_CHECK(cudaMallocHost(&h_viz_xy_, floats * sizeof(float)));
    CUDA_CHECK(cudaMallocHost(&h_viz_cost_, n * sizeof(float)));
    viz_cap_floats_ = floats;
    viz_cap_n_ = n;
  }
  viz_n_ = n;
}

GpuMppi::Samples GpuMppi::getSamples() const
{
  Samples s;
  if (viz_last_n_ <= 0 || !h_viz_xy_) {return s;}
  s.n = viz_last_n_;
  s.pts = viz_pts_;
  s.xy.assign(h_viz_xy_, h_viz_xy_ + static_cast<size_t>(s.n) * s.pts * 2);
  s.cost.assign(h_viz_cost_, h_viz_cost_ + s.n);
  return s;
}

}  // namespace gpu_mppi
