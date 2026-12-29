#include "gpu_costmap/gpu_costmap_layer.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"   // getYaw(geometry_msgs Quaternion)
#include "tf2_ros/buffer.h"

#include "gpu_costmap/registry.hpp"

namespace gpu_costmap
{

GpuCostmapLayer::~GpuCostmapLayer()
{
  removeSource(layered_costmap_);
}

void GpuCostmapLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GpuCostmapLayer: unable to lock node");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("scan_topic", rclcpp::ParameterValue(std::string("/scan")));
  declareParameter("inflation_radius", rclcpp::ParameterValue(0.7));
  declareParameter("cost_scaling_factor", rclcpp::ParameterValue(3.0));
  declareParameter("robot_radius", rclcpp::ParameterValue(-1.0));
  declareParameter("mirror_to_cpu", rclcpp::ParameterValue(true));
  declareParameter("max_scan_age", rclcpp::ParameterValue(0.5));
  declareParameter("transform_tolerance", rclcpp::ParameterValue(0.3));
  declareParameter("min_beam_capacity", rclcpp::ParameterValue(1024));

  node->get_parameter(getFullName("enabled"), enabled_);
  node->get_parameter(getFullName("scan_topic"), scan_topic_);
  node->get_parameter(getFullName("inflation_radius"), inflation_radius_);
  node->get_parameter(getFullName("cost_scaling_factor"), cost_scaling_factor_);
  node->get_parameter(getFullName("robot_radius"), robot_radius_override_);
  node->get_parameter(getFullName("mirror_to_cpu"), mirror_to_cpu_);
  node->get_parameter(getFullName("max_scan_age"), max_scan_age_);
  node->get_parameter(getFullName("transform_tolerance"), transform_tolerance_);
  node->get_parameter(getFullName("min_beam_capacity"), min_beam_capacity_);

  global_frame_ = layered_costmap_->getGlobalFrameID();
  current_ = false;

  rclcpp::SubscriptionOptions opts;
  opts.callback_group = callback_group_;   // may be null -> node's default group
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&GpuCostmapLayer::scanCallback, this, std::placeholders::_1), opts);

  RCLCPP_INFO(logger_, "GpuCostmapLayer '%s': scan=%s frame=%s mirror_to_cpu=%s",
    name_.c_str(), scan_topic_.c_str(), global_frame_.c_str(), mirror_to_cpu_ ? "true" : "false");
}

void GpuCostmapLayer::activate() {}
void GpuCostmapLayer::deactivate() {}

void GpuCostmapLayer::reset()
{
  std::lock_guard<std::mutex> lk(scan_mutex_);
  latest_scan_.reset();
  current_ = false;
}

void GpuCostmapLayer::onFootprintChanged()
{
  if (gpu_) {gpu_->setInflation(currentInflation());}
}

void GpuCostmapLayer::scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lk(scan_mutex_);
  latest_scan_ = std::move(msg);
}

InflationParams GpuCostmapLayer::currentInflation() const
{
  InflationParams ip;
  ip.robot_radius = static_cast<float>(
    robot_radius_override_ >= 0.0 ? robot_radius_override_ :
    layered_costmap_->getInscribedRadius());
  ip.inflation_radius = static_cast<float>(inflation_radius_);
  ip.cost_scaling_factor = static_cast<float>(cost_scaling_factor_);
  return ip;
}

void GpuCostmapLayer::ensureGpuBuffers(const nav2_costmap_2d::Costmap2D & master, int num_beams)
{
  const int w = static_cast<int>(master.getSizeInCellsX());
  const int h = static_cast<int>(master.getSizeInCellsY());
  const float res = static_cast<float>(master.getResolution());
  if (gpu_ && gpu_->width() == w && gpu_->height() == h &&
    gpu_->resolution() == res && gpu_->maxBeams() >= num_beams)
  {
    return;
  }
  const int cap = std::max(min_beam_capacity_, num_beams);
  // Publish a new object; holders of the old shared_ptr keep it alive.
  gpu_ = std::make_shared<GpuCostmap>(w, h, res, cap, currentInflation());
  publishSource(layered_costmap_, gpu_);
  RCLCPP_INFO(logger_, "GpuCostmapLayer: allocated %dx%d @ %.3f m, %d beams on GPU",
    w, h, res, cap);
}

void GpuCostmapLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {return;}
  // Each update rebuilds the full window.
  const auto * cm = layered_costmap_->getCostmap();
  const double ox = cm->getOriginX(), oy = cm->getOriginY();
  *min_x = std::min(*min_x, ox);
  *min_y = std::min(*min_y, oy);
  *max_x = std::max(*max_x, ox + cm->getSizeInMetersX());
  *max_y = std::max(*max_y, oy + cm->getSizeInMetersY());
}

void GpuCostmapLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int, int, int, int)
{
  if (!enabled_) {return;}

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lk(scan_mutex_);
    scan = latest_scan_;
  }
  if (!scan) {
    current_ = false;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "GpuCostmapLayer: no scan on %s yet",
      scan_topic_.c_str());
    return;
  }

  const double age = (clock_->now() - rclcpp::Time(scan->header.stamp)).seconds();
  const bool fresh = age <= max_scan_age_;
  if (!fresh) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "GpuCostmapLayer: scan is %.2f s old", age);
  }

  // Lidar pose in the costmap frame at scan time.
  float sx, sy, syaw;
  try {
    auto t = tf_->lookupTransform(
      global_frame_, scan->header.frame_id, tf2_ros::fromMsg(scan->header.stamp),
      tf2::durationFromSec(transform_tolerance_));
    sx = static_cast<float>(t.transform.translation.x);
    sy = static_cast<float>(t.transform.translation.y);
    syaw = static_cast<float>(tf2::getYaw(t.transform.rotation));
  } catch (const tf2::TransformException & ex) {
    current_ = false;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "GpuCostmapLayer: TF %s->%s failed: %s",
      scan->header.frame_id.c_str(), global_frame_.c_str(), ex.what());
    if (mirror_to_cpu_ && gpu_ &&
      gpu_->width() == static_cast<int>(master_grid.getSizeInCellsX()) &&
      gpu_->height() == static_cast<int>(master_grid.getSizeInCellsY()))
    {
      gpu_->copyToHost(master_grid.getCharMap());   // keep the last map instead of blank
    }
    return;
  }

  const int n = static_cast<int>(scan->ranges.size());
  ensureGpuBuffers(master_grid, n);

  gpu_->update(
    scan->ranges.data(), n,
    scan->angle_min, scan->angle_increment, scan->range_min, scan->range_max,
    static_cast<float>(master_grid.getOriginX()), static_cast<float>(master_grid.getOriginY()),
    sx, sy, syaw);

  if (mirror_to_cpu_) {
    gpu_->copyToHost(master_grid.getCharMap());   // ~3.6 kB for 3x3 m @ 5 cm
  }
  current_ = fresh;
}

}  // namespace gpu_costmap

PLUGINLIB_EXPORT_CLASS(gpu_costmap::GpuCostmapLayer, nav2_costmap_2d::Layer)
