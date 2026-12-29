// Nav2 controller plugin for CUDA MPPI: tracks a carrot on the plan, using the GPU costmap when available.
#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "gpu_costmap/gpu_costmap.hpp"
#include "gpu_mppi_controller/gpu_mppi.hpp"

namespace gpu_mppi_controller
{

class GpuMPPI : public nav2_core::Controller
{
public:
  GpuMPPI() = default;
  ~GpuMPPI() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void reset() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  // Plan in the costmap frame, pruned from the closest point; false if empty.
  bool selectCarrot(
    const geometry_msgs::msg::PoseStamped & robot,
    geometry_msgs::msg::PoseStamped & carrot, geometry_msgs::msg::PoseStamped & goal);
  void bindCostmap();
  void publishTrajectory(const std::string & frame);
  void publishSamples(const std::string & frame, const builtin_interfaces::msg::Time & stamp);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("GpuMPPI")};

  std::mutex mutex_;                         // plan / speed limit vs control loop
  std::unique_ptr<gpu_mppi::GpuMppi> mppi_;
  std::shared_ptr<gpu_costmap::GpuCostmap> held_source_;
  gpu_mppi::MppiParamsCUDA params_;
  float base_max_v_{0.5f};

  nav_msgs::msg::Path global_plan_;
  size_t closest_idx_{0};

  double lookahead_dist_{1.0};
  double transform_tolerance_{0.1};
  bool rotate_to_goal_heading_{true};
  double rotate_max_wz_{1.0};
  double rotate_gain_{2.0};
  bool publish_trajectory_{true};
  int viz_samples_{0};                       // sampled rollouts drawn in RViz (0 = off)
  int viz_time_step_{3};
  bool using_gpu_costmap_{false};

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr carrot_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr samples_pub_;
};

}  // namespace gpu_mppi_controller
