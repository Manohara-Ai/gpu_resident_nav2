// CUDA MPPI core interface, independent of ROS.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>
#include <cuda_runtime_api.h>

#ifdef __CUDACC__
#define GPU_MPPI_HD __host__ __device__
#else
#define GPU_MPPI_HD
#endif

namespace gpu_mppi
{

constexpr uint8_t INSCRIBED_INFLATED_OBSTACLE = 253;
constexpr uint8_t LETHAL_OBSTACLE = 254;

struct State2D
{
  float x = 0.0f;
  float y = 0.0f;
  float yaw = 0.0f;
};

struct Command2D
{
  float v = 0.0f;
  float w = 0.0f;
};

struct CostmapMeta
{
  int width = 60;
  int height = 60;
  float resolution = 0.05f;
  float origin_x = 0.0f;
  float origin_y = 0.0f;

  GPU_MPPI_HD inline bool worldToGrid(float wx, float wy, int & gx, int & gy) const
  {
    gx = static_cast<int>(floorf((wx - origin_x) / resolution));
    gy = static_cast<int>(floorf((wy - origin_y) / resolution));
    return gx >= 0 && gx < width && gy >= 0 && gy < height;
  }

  GPU_MPPI_HD inline uint8_t getCost(const uint8_t * map, float wx, float wy) const
  {
    int gx, gy;
    if (!worldToGrid(wx, wy, gx, gy)) {
      return LETHAL_OBSTACLE;
    }
    return map[gy * width + gx];
  }
};

struct MppiParamsCUDA
{
  int K = 1536;             // Rollouts (threads)
  int T = 40;               // Horizon steps
  float dt = 0.05f;
  float lambda = 4.0f;
  float sigma_v = 0.35f;
  float sigma_w = 0.65f;
  int smooth_window = 3;

  float max_v = 1.0f;
  float min_v = 0.0f;
  float max_w = 1.2f;

  float w_goal_dist = 45.0f;
  float w_goal_angle = 8.0f;
  float w_costmap = 1.5f;
  float w_collision = 10000.0f;
  float w_dv = 0.2f;
  float w_dw = 0.2f;

  uint64_t seed = 42;
};

// GPU-resident MPPI with buffers allocated at construction.
class GpuMppi
{
public:
  explicit GpuMppi(const MppiParamsCUDA & params);
  ~GpuMppi();
  GpuMppi(const GpuMppi &) = delete;
  GpuMppi & operator=(const GpuMppi &) = delete;

  // Zero-copy path: use a GPU costmap; `ready` is awaited on the GPU.
  void setExternalCostmap(const uint8_t * d_costmap, const CostmapMeta & meta,
    cudaEvent_t ready = nullptr);

  // Fallback path: upload a host costmap to an owned buffer.
  void uploadCostmap(const uint8_t * h_costmap, const CostmapMeta & meta);

  // Run one MPPI iteration; blocks until the command reaches the host.
  Command2D step(const State2D & s0, float gx, float gy);

  // Reset the warm start (new goal or cancel).
  void reset();

  // Apply a speed limit from the next step.
  void setVelocityLimits(float max_v, float min_v, float max_w);

  // Copy the last nominal trajectory for visualisation.
  std::vector<State2D> getBestTrajectory();

  // Capture n sampled rollouts per step for visualisation (0 disables).
  void setSampleCapture(int n, int time_stride);
  struct Samples
  {
    int n = 0;                 // trajectories
    int pts = 0;               // points per trajectory
    std::vector<float> xy;     // [n][pts][2]
    std::vector<float> cost;   // [n]
  };
  // Samples from the last step().
  Samples getSamples() const;

  const MppiParamsCUDA & params() const {return P_;}
  cudaStream_t stream() const {return stream_;}

private:
  MppiParamsCUDA P_;
  CostmapMeta meta_;
  State2D last_s0_;
  uint64_t iter_ = 0;
  cudaStream_t stream_ = nullptr;
  cudaEvent_t ready_event_ = nullptr;
  Command2D * h_out_ = nullptr;                 // pinned

  uint8_t * d_owned_costmap_ = nullptr;
  size_t owned_bytes_ = 0;
  const uint8_t * d_costmap_ = nullptr;         // owned copy or external buffer
  Command2D * d_U_ = nullptr;
  Command2D * d_U_nominal_ = nullptr;
  Command2D * d_prev_cmd_ = nullptr;
  Command2D * d_out_cmd_ = nullptr;
  float * d_costs_ = nullptr;
  float * d_weights_ = nullptr;
  float * d_eps_v_ = nullptr;
  float * d_eps_w_ = nullptr;
  float * d_dU_ = nullptr;
  float * d_stats_ = nullptr;                   // [0] = min cost, [1] = sum of weights

  // Sample capture (visualisation only)
  int viz_n_ = 0;                               // requested trajectories (0 = off)
  int viz_stride_ = 3;
  int viz_pts_ = 0;
  int viz_last_n_ = 0;                          // captured by the last step
  size_t viz_cap_floats_ = 0;                   // allocated xy floats
  int viz_cap_n_ = 0;                           // allocated cost entries
  float * d_viz_xy_ = nullptr;
  float * d_viz_cost_ = nullptr;
  float * h_viz_xy_ = nullptr;                  // pinned
  float * h_viz_cost_ = nullptr;                // pinned
};

}  // namespace gpu_mppi
