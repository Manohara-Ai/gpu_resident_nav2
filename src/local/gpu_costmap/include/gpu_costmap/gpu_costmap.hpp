// GPU costmap builder interface; free of ROS and device code.
#pragma once

#include <atomic>
#include <cstdint>
#include <cuda_runtime_api.h>

namespace gpu_costmap
{

constexpr uint8_t FREE_SPACE = 0;
constexpr uint8_t INSCRIBED_INFLATED_OBSTACLE = 253;
constexpr uint8_t LETHAL_OBSTACLE = 254;

struct InflationParams
{
  float robot_radius = 0.105f;       // Nav2: inscribed radius of the footprint
  float inflation_radius = 0.7f;
  float cost_scaling_factor = 3.0f;
};

// Read-only view of a completed costmap on the GPU.
struct CostmapView
{
  const uint8_t * d_data = nullptr;
  int width = 0, height = 0;
  float resolution = 0.f, origin_x = 0.f, origin_y = 0.f;
  cudaEvent_t ready = nullptr;       // recorded after the last kernel that writes d_data
};

// update() is asynchronous; finish using a view before kBuffers-1 further updates overwrite it.
class GpuCostmap
{
public:
  static constexpr int kBuffers = 3;

  GpuCostmap(int width, int height, float resolution, int max_beams, const InflationParams & ip);
  ~GpuCostmap();
  GpuCostmap(const GpuCostmap &) = delete;
  GpuCostmap & operator=(const GpuCostmap &) = delete;

  // origin: world position of the cell (0,0) corner; (sx, sy, syaw): lidar pose.
  void update(
    const float * ranges, int num_beams,
    float angle_min, float angle_increment, float range_min, float range_max,
    float origin_x, float origin_y, float sx, float sy, float syaw);

  // Latest published costmap, null before the first update(); thread-safe.
  CostmapView view() const;

  // Blocking copy of the latest costmap to host memory (width*height bytes).
  void copyToHost(uint8_t * dst);

  void setInflation(const InflationParams & ip) {ip_ = ip;}

  int width() const {return w_;}
  int height() const {return h_;}
  float resolution() const {return res_;}
  int maxBeams() const {return max_beams_;}
  cudaStream_t stream() const {return stream_;}

private:
  int w_, h_;
  float res_;
  int max_beams_;
  InflationParams ip_;

  cudaStream_t stream_ = nullptr;
  float * d_ranges_ = nullptr;
  float * h_ranges_ = nullptr;        // pinned
  uint8_t * h_cost_ = nullptr;        // pinned, for copyToHost
  cudaEvent_t scan_uploaded_ = nullptr;
  uint8_t * d_cost_[kBuffers] = {};
  cudaEvent_t ready_[kBuffers] = {};
  CostmapView views_[kBuffers];
  void * d_jfa_[2] = {};              // int2 buffers (kept opaque so this header is device-free)
  int next_ = 0;
  std::atomic<int> front_{-1};
};

}  // namespace gpu_costmap
