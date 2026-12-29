// GPU costmap layer built from the latest LaserScan; intended as the only local costmap layer.
#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "gpu_costmap/gpu_costmap.hpp"

namespace gpu_costmap
{

class GpuCostmapLayer : public nav2_costmap_2d::Layer
{
public:
  GpuCostmapLayer() = default;
  ~GpuCostmapLayer() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return false;}
  void onFootprintChanged() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

private:
  void scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  InflationParams currentInflation() const;
  void ensureGpuBuffers(const nav2_costmap_2d::Costmap2D & master, int num_beams);

  // params
  std::string scan_topic_;
  double inflation_radius_{0.7};
  double cost_scaling_factor_{3.0};
  double robot_radius_override_{-1.0};   // <0: use the footprint's inscribed radius
  bool mirror_to_cpu_{true};
  double max_scan_age_{0.5};             // s; older scans mark the layer not current
  double transform_tolerance_{0.3};      // s
  int min_beam_capacity_{1024};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;

  std::shared_ptr<GpuCostmap> gpu_;
  std::string global_frame_;
};

}  // namespace gpu_costmap
