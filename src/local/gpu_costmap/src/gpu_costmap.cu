// CUDA costmap builder: obstacle marking, jump flooding and inflation.
#include "gpu_costmap/gpu_costmap.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <cuda_runtime.h>

namespace gpu_costmap
{

#define CUDA_CHECK(call) \
  do { \
    cudaError_t err_ = (call); \
    if (err_ != cudaSuccess) { \
      throw std::runtime_error(std::string("CUDA error at ") + __FILE__ + ":" + \
        std::to_string(__LINE__) + " - " + cudaGetErrorString(err_)); \
    } \
  } while (0)

__global__ void generateCostmapMatrixKernel(
    uint8_t* __restrict__ costmap,
    int2* __restrict__ nearest_obstacle,
    const float* __restrict__ ranges,
    int num_beams,
    float angle_min,
    float angle_increment,
    float range_min,
    float range_max,
    int grid_w,
    int grid_h,
    float resolution,
    float origin_x,
    float origin_y,
    float sensor_x,
    float sensor_y,
    float sensor_yaw)
{
    int mx = blockIdx.x * blockDim.x + threadIdx.x;
    int my = blockIdx.y * blockDim.y + threadIdx.y;

    if (mx >= grid_w || my >= grid_h) return;

    int idx = my * grid_w + mx;

    float wx = origin_x + (static_cast<float>(mx) + 0.5f) * resolution;
    float wy = origin_y + (static_cast<float>(my) + 0.5f) * resolution;

    float dx = wx - sensor_x;
    float dy = wy - sensor_y;

    float cell_range = hypotf(dx, dy);
    float global_angle = atan2f(dy, dx);

    float rel_angle = global_angle - sensor_yaw;
    const float PI = 3.14159265358979323846f;
    const float TWO_PI = 2.0f * PI;

    rel_angle = fmodf(rel_angle + PI, TWO_PI);
    if (rel_angle < 0.0f) rel_angle += TWO_PI;
    rel_angle -= PI;

    float beam_coord = (rel_angle - angle_min) / angle_increment;
    beam_coord = fmodf(fmodf(beam_coord, static_cast<float>(num_beams)) + static_cast<float>(num_beams), static_cast<float>(num_beams));
    int beam_idx = __float2int_rn(beam_coord) % num_beams;

    float measured_r = ranges[beam_idx];
    bool is_valid = isfinite(measured_r) && (measured_r >= range_min) && (measured_r <= range_max);

    float bandwidth = resolution * 0.7071f;
    uint8_t cost = FREE_SPACE;
    int2 seed = make_int2(-1, -1);

    if (is_valid && fabsf(cell_range - measured_r) <= bandwidth) {
        cost = LETHAL_OBSTACLE;
        seed = make_int2(mx, my);
    }

    costmap[idx] = cost;
    nearest_obstacle[idx] = seed;
}

__global__ void jumpFloodingStepKernel(
    const int2* __restrict__ jfa_in,
    int2* __restrict__ jfa_out,
    int step_size,
    int grid_w,
    int grid_h)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x >= grid_w || y >= grid_h) return;

    int idx = y * grid_w + x;
    int2 best_seed = jfa_in[idx];
    float min_dist_sq = 1e10f;

    if (best_seed.x >= 0) {
        float dx = static_cast<float>(x - best_seed.x);
        float dy = static_cast<float>(y - best_seed.y);
        min_dist_sq = dx * dx + dy * dy;
    }

    for (int dy = -step_size; dy <= step_size; dy += step_size) {
        for (int dx = -step_size; dx <= step_size; dx += step_size) {
            if (dx == 0 && dy == 0) continue;

            int nx = x + dx;
            int ny = y + dy;

            if (nx >= 0 && nx < grid_w && ny >= 0 && ny < grid_h) {
                int2 candidate = jfa_in[ny * grid_w + nx];
                if (candidate.x >= 0) {
                    float cdx = static_cast<float>(x - candidate.x);
                    float cdy = static_cast<float>(y - candidate.y);
                    float dist_sq = cdx * cdx + cdy * cdy;
                    if (dist_sq < min_dist_sq) {
                        min_dist_sq = dist_sq;
                        best_seed = candidate;
                    }
                }
            }
        }
    }

    jfa_out[idx] = best_seed;
}

__global__ void applyInflationKernel(
    uint8_t* __restrict__ costmap,
    const int2* __restrict__ nearest_obstacle,
    int grid_w,
    int grid_h,
    float resolution,
    float robot_radius,
    float inflation_radius,
    float cost_scaling_factor)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x >= grid_w || y >= grid_h) return;

    int idx = y * grid_w + x;
    if (costmap[idx] == LETHAL_OBSTACLE) return;

    int2 seed = nearest_obstacle[idx];
    if (seed.x < 0) return;

    float dist_cells = hypotf(static_cast<float>(x - seed.x), static_cast<float>(y - seed.y));
    float dist_meters = dist_cells * resolution;

    if (dist_meters <= robot_radius) {
        costmap[idx] = INSCRIBED_INFLATED_OBSTACLE;
    } else if (dist_meters <= inflation_radius) {
        float factor = expf(-cost_scaling_factor * (dist_meters - robot_radius));
        float cost = floorf(252.0f * factor);
        costmap[idx] = static_cast<uint8_t>(fmaxf(1.0f, fminf(252.0f, cost)));
    }
}

GpuCostmap::GpuCostmap(int width, int height, float resolution, int max_beams,
  const InflationParams & ip)
: w_(width), h_(height), res_(resolution), max_beams_(max_beams), ip_(ip)
{
  const size_t cells = static_cast<size_t>(w_) * h_;
  CUDA_CHECK(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking));
  CUDA_CHECK(cudaMalloc(&d_ranges_, max_beams_ * sizeof(float)));
  CUDA_CHECK(cudaMallocHost(&h_ranges_, max_beams_ * sizeof(float)));
  CUDA_CHECK(cudaMallocHost(&h_cost_, cells));
  CUDA_CHECK(cudaEventCreateWithFlags(&scan_uploaded_, cudaEventDisableTiming));
  for (int i = 0; i < kBuffers; ++i) {
    CUDA_CHECK(cudaMalloc(&d_cost_[i], cells));
    CUDA_CHECK(cudaMemsetAsync(d_cost_[i], 0, cells, stream_));
    CUDA_CHECK(cudaEventCreateWithFlags(&ready_[i], cudaEventDisableTiming));
  }
  CUDA_CHECK(cudaMalloc(&d_jfa_[0], cells * sizeof(int2)));
  CUDA_CHECK(cudaMalloc(&d_jfa_[1], cells * sizeof(int2)));
  CUDA_CHECK(cudaStreamSynchronize(stream_));
}

GpuCostmap::~GpuCostmap()
{
  cudaStreamSynchronize(stream_);
  for (int i = 0; i < kBuffers; ++i) {cudaFree(d_cost_[i]); cudaEventDestroy(ready_[i]);}
  cudaFree(d_jfa_[0]); cudaFree(d_jfa_[1]);
  cudaFree(d_ranges_); cudaFreeHost(h_ranges_); cudaFreeHost(h_cost_);
  cudaEventDestroy(scan_uploaded_);
  cudaStreamDestroy(stream_);
}

void GpuCostmap::update(
  const float * ranges, int num_beams,
  float angle_min, float angle_increment, float range_min, float range_max,
  float origin_x, float origin_y, float sx, float sy, float syaw)
{
  if (num_beams > max_beams_) {
    throw std::runtime_error("GpuCostmap::update: " + std::to_string(num_beams) +
            " beams > max " + std::to_string(max_beams_));
  }
  // Wait for the previous upload before reusing the pinned buffer.
  CUDA_CHECK(cudaEventSynchronize(scan_uploaded_));
  std::copy(ranges, ranges + num_beams, h_ranges_);
  CUDA_CHECK(cudaMemcpyAsync(d_ranges_, h_ranges_, num_beams * sizeof(float),
    cudaMemcpyHostToDevice, stream_));
  CUDA_CHECK(cudaEventRecord(scan_uploaded_, stream_));

  const int b = next_;
  dim3 threads(16, 16);
  dim3 blocks((w_ + 15) / 16, (h_ + 15) / 16);
  int2 * jfa0 = static_cast<int2 *>(d_jfa_[0]);
  int2 * jfa1 = static_cast<int2 *>(d_jfa_[1]);

  generateCostmapMatrixKernel<<<blocks, threads, 0, stream_>>>(
    d_cost_[b], jfa0, d_ranges_, num_beams,
    angle_min, angle_increment, range_min, range_max,
    w_, h_, res_, origin_x, origin_y, sx, sy, syaw);

  int step = 1;
  while (step * 2 < std::max(w_, h_)) {step *= 2;}
  int2 * cur_in = jfa0;
  int2 * cur_out = jfa1;
  for (; step >= 1; step /= 2) {
    jumpFloodingStepKernel<<<blocks, threads, 0, stream_>>>(cur_in, cur_out, step, w_, h_);
    std::swap(cur_in, cur_out);
  }

  applyInflationKernel<<<blocks, threads, 0, stream_>>>(
    d_cost_[b], cur_in, w_, h_, res_,
    ip_.robot_radius, ip_.inflation_radius, ip_.cost_scaling_factor);
  CUDA_CHECK(cudaGetLastError());
  CUDA_CHECK(cudaEventRecord(ready_[b], stream_));

  CostmapView v;
  v.d_data = d_cost_[b];
  v.width = w_; v.height = h_; v.resolution = res_;
  v.origin_x = origin_x; v.origin_y = origin_y;
  v.ready = ready_[b];
  views_[b] = v;
  front_.store(b, std::memory_order_release);   // publish
  next_ = (b + 1) % kBuffers;
}

CostmapView GpuCostmap::view() const
{
  const int b = front_.load(std::memory_order_acquire);
  return b < 0 ? CostmapView{} : views_[b];
}

void GpuCostmap::copyToHost(uint8_t * dst)
{
  const CostmapView v = view();
  if (!v.d_data) {return;}
  const size_t cells = static_cast<size_t>(w_) * h_;
  CUDA_CHECK(cudaMemcpyAsync(h_cost_, v.d_data, cells, cudaMemcpyDeviceToHost, stream_));
  CUDA_CHECK(cudaStreamSynchronize(stream_));
  std::copy(h_cost_, h_cost_ + cells, dst);
}

}  // namespace gpu_costmap
