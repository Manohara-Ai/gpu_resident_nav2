#include "gpu_mppi_controller/gpu_mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "angles/angles.h"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "gpu_costmap/registry.hpp"

namespace gpu_mppi_controller
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

void GpuMPPI::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {throw nav2_core::ControllerException("GpuMPPI: unable to lock node");}
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  auto & P = params_;
  const std::string p = name_ + ".";
  // Parameter names shared with nav2_mppi_controller for benchmark sweeps.
  declare_parameter_if_not_declared(node, p + "batch_size", ParameterValue(P.K));
  declare_parameter_if_not_declared(node, p + "time_steps", ParameterValue(P.T));
  declare_parameter_if_not_declared(node, p + "model_dt", ParameterValue(double(P.dt)));
  declare_parameter_if_not_declared(node, p + "vx_max", ParameterValue(double(P.max_v)));
  declare_parameter_if_not_declared(node, p + "wz_max", ParameterValue(double(P.max_w)));
  declare_parameter_if_not_declared(node, p + "transform_tolerance", ParameterValue(0.1));
  // GPU-specific names avoid inheriting stock MPPI values.
  declare_parameter_if_not_declared(node, p + "min_v", ParameterValue(double(P.min_v)));
  declare_parameter_if_not_declared(node, p + "sigma_v", ParameterValue(double(P.sigma_v)));
  declare_parameter_if_not_declared(node, p + "sigma_w", ParameterValue(double(P.sigma_w)));
  declare_parameter_if_not_declared(node, p + "lambda", ParameterValue(double(P.lambda)));
  declare_parameter_if_not_declared(node, p + "smooth_window", ParameterValue(P.smooth_window));
  declare_parameter_if_not_declared(node, p + "w_goal_dist", ParameterValue(double(P.w_goal_dist)));
  declare_parameter_if_not_declared(node, p + "w_goal_angle", ParameterValue(double(P.w_goal_angle)));
  declare_parameter_if_not_declared(node, p + "w_costmap", ParameterValue(double(P.w_costmap)));
  declare_parameter_if_not_declared(node, p + "w_collision", ParameterValue(double(P.w_collision)));
  declare_parameter_if_not_declared(node, p + "w_dv", ParameterValue(double(P.w_dv)));
  declare_parameter_if_not_declared(node, p + "w_dw", ParameterValue(double(P.w_dw)));
  declare_parameter_if_not_declared(node, p + "seed", ParameterValue(int64_t(P.seed)));
  declare_parameter_if_not_declared(node, p + "lookahead_dist", ParameterValue(1.0));
  declare_parameter_if_not_declared(node, p + "rotate_to_goal_heading", ParameterValue(true));
  declare_parameter_if_not_declared(node, p + "rotate_max_wz", ParameterValue(1.0));
  declare_parameter_if_not_declared(node, p + "rotate_gain", ParameterValue(2.0));
  declare_parameter_if_not_declared(node, p + "publish_trajectory", ParameterValue(true));
  declare_parameter_if_not_declared(node, p + "viz_samples", ParameterValue(0));
  declare_parameter_if_not_declared(node, p + "viz_time_step", ParameterValue(3));

  auto getf = [&](const std::string & n) {return static_cast<float>(node->get_parameter(p + n).as_double());};
  P.K = node->get_parameter(p + "batch_size").as_int();
  P.T = node->get_parameter(p + "time_steps").as_int();
  P.dt = getf("model_dt");
  P.max_v = getf("vx_max");
  P.max_w = getf("wz_max");
  P.min_v = getf("min_v");
  P.sigma_v = getf("sigma_v");
  P.sigma_w = getf("sigma_w");
  P.lambda = getf("lambda");
  P.smooth_window = node->get_parameter(p + "smooth_window").as_int();
  P.w_goal_dist = getf("w_goal_dist");
  P.w_goal_angle = getf("w_goal_angle");
  P.w_costmap = getf("w_costmap");
  P.w_collision = getf("w_collision");
  P.w_dv = getf("w_dv");
  P.w_dw = getf("w_dw");
  P.seed = static_cast<uint64_t>(node->get_parameter(p + "seed").as_int());
  base_max_v_ = P.max_v;

  lookahead_dist_ = node->get_parameter(p + "lookahead_dist").as_double();
  transform_tolerance_ = node->get_parameter(p + "transform_tolerance").as_double();
  rotate_to_goal_heading_ = node->get_parameter(p + "rotate_to_goal_heading").as_bool();
  rotate_max_wz_ = node->get_parameter(p + "rotate_max_wz").as_double();
  rotate_gain_ = node->get_parameter(p + "rotate_gain").as_double();
  publish_trajectory_ = node->get_parameter(p + "publish_trajectory").as_bool();
  viz_samples_ = static_cast<int>(node->get_parameter(p + "viz_samples").as_int());
  viz_time_step_ = static_cast<int>(node->get_parameter(p + "viz_time_step").as_int());

  // Allocate GPU memory once.
  try {
    mppi_ = std::make_unique<gpu_mppi::GpuMppi>(P);
  } catch (const std::exception & e) {
    throw nav2_core::ControllerException(std::string("GpuMPPI: GPU init failed: ") + e.what());
  }

  double ctrl_freq = 20.0;
  node->get_parameter("controller_frequency", ctrl_freq);
  if (std::abs(P.dt * ctrl_freq - 1.0) > 0.05) {
    RCLCPP_WARN(logger_, "GpuMPPI: model_dt (%.3f) != 1/controller_frequency (%.3f). The warm "
      "start shifts one step per cycle, so they should match.", P.dt, 1.0 / ctrl_freq);
  }

  traj_pub_ = node->create_publisher<nav_msgs::msg::Path>("~/gpu_mppi/trajectory", 1);
  carrot_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("~/gpu_mppi/carrot", 1);
  samples_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "~/gpu_mppi/samples", 1);

  RCLCPP_INFO(logger_, "GpuMPPI '%s' configured: K=%d T=%d dt=%.3f lookahead=%.2f viz_samples=%d",
    name_.c_str(), P.K, P.T, P.dt, lookahead_dist_, viz_samples_);
}

void GpuMPPI::cleanup()
{
  std::lock_guard<std::mutex> lk(mutex_);
  mppi_.reset();
  held_source_.reset();
  traj_pub_.reset();
  carrot_pub_.reset();
  samples_pub_.reset();
}

void GpuMPPI::activate()
{
  traj_pub_->on_activate();
  carrot_pub_->on_activate();
  samples_pub_->on_activate();
}

void GpuMPPI::deactivate()
{
  traj_pub_->on_deactivate();
  carrot_pub_->on_deactivate();
  samples_pub_->on_deactivate();
}

void GpuMPPI::reset()
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (mppi_) {mppi_->reset();}
}

void GpuMPPI::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lk(mutex_);
  const bool new_goal = global_plan_.poses.empty() || path.poses.empty() ||
    std::hypot(
    global_plan_.poses.back().pose.position.x - path.poses.back().pose.position.x,
    global_plan_.poses.back().pose.position.y - path.poses.back().pose.position.y) > 1e-3;
  global_plan_ = path;
  closest_idx_ = 0;
  if (new_goal && mppi_) {mppi_->reset();}
}

void GpuMPPI::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (!mppi_) {return;}
  float v = base_max_v_;
  if (speed_limit > 0.0) {   // 0.0 == nav2_costmap_2d::NO_SPEED_LIMIT
    v = percentage ? static_cast<float>(base_max_v_ * speed_limit / 100.0) :
      std::min(base_max_v_, static_cast<float>(speed_limit));
  }
  mppi_->setVelocityLimits(v, params_.min_v, params_.max_w);
}

bool GpuMPPI::selectCarrot(
  const geometry_msgs::msg::PoseStamped & robot,
  geometry_msgs::msg::PoseStamped & carrot, geometry_msgs::msg::PoseStamped & goal)
{
  if (global_plan_.poses.empty()) {return false;}

  geometry_msgs::msg::TransformStamped plan_to_cm;
  try {
    plan_to_cm = tf_->lookupTransform(
      robot.header.frame_id, global_plan_.header.frame_id, tf2::TimePointZero,
      tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::ControllerTFError(std::string("GpuMPPI: plan transform failed: ") + ex.what());
  }
  auto to_cm = [&](const geometry_msgs::msg::PoseStamped & in) {
      geometry_msgs::msg::PoseStamped out;
      tf2::doTransform(in, out, plan_to_cm);
      return out;
    };

  const double rx = robot.pose.position.x, ry = robot.pose.position.y;
  const auto & poses = global_plan_.poses;

  // Search forward for the closest point, bounded to avoid skipping across path loops.
  double best = std::numeric_limits<double>::max();
  size_t best_i = closest_idx_;
  double arc = 0.0;
  for (size_t i = closest_idx_; i < poses.size(); ++i) {
    const auto pc = to_cm(poses[i]);
    const double d = std::hypot(pc.pose.position.x - rx, pc.pose.position.y - ry);
    if (d < best) {best = d; best_i = i;}
    if (i > closest_idx_) {
      arc += std::hypot(
        poses[i].pose.position.x - poses[i - 1].pose.position.x,
        poses[i].pose.position.y - poses[i - 1].pose.position.y);
      if (arc > 2.0 * lookahead_dist_ + 1.0) {break;}
    }
  }
  closest_idx_ = best_i;

  // Carrot: first point at least lookahead_dist away, otherwise the goal.
  goal = to_cm(poses.back());
  carrot = goal;
  for (size_t i = closest_idx_; i < poses.size(); ++i) {
    const auto pc = to_cm(poses[i]);
    if (std::hypot(pc.pose.position.x - rx, pc.pose.position.y - ry) >= lookahead_dist_) {
      carrot = pc;
      break;
    }
  }
  carrot.header.frame_id = goal.header.frame_id = robot.header.frame_id;
  return true;
}

void GpuMPPI::bindCostmap()
{
  // Zero-copy path; the member view keeps the buffer alive if the layer reallocates.
  held_source_ = gpu_costmap::findSource(costmap_ros_->getLayeredCostmap());
  const auto & src = held_source_;
  if (src) {
    const gpu_costmap::CostmapView v = src->view();
    if (v.d_data) {
      gpu_mppi::CostmapMeta m;
      m.width = v.width; m.height = v.height; m.resolution = v.resolution;
      m.origin_x = v.origin_x; m.origin_y = v.origin_y;
      mppi_->setExternalCostmap(v.d_data, m, v.ready);
      if (!using_gpu_costmap_) {
        RCLCPP_INFO(logger_, "GpuMPPI: reading the GPU costmap layer directly (zero copy)");
        using_gpu_costmap_ = true;
      }
      return;
    }
  }
  // Fallback: upload the CPU costmap.
  if (using_gpu_costmap_ || src) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "GpuMPPI: GPU costmap not ready, uploading the CPU costmap");
  }
  using_gpu_costmap_ = false;
  auto * cm = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*cm->getMutex());
  gpu_mppi::CostmapMeta m;
  m.width = static_cast<int>(cm->getSizeInCellsX());
  m.height = static_cast<int>(cm->getSizeInCellsY());
  m.resolution = static_cast<float>(cm->getResolution());
  m.origin_x = static_cast<float>(cm->getOriginX());
  m.origin_y = static_cast<float>(cm->getOriginY());
  mppi_->uploadCostmap(cm->getCharMap(), m);
}

geometry_msgs::msg::TwistStamped GpuMPPI::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * goal_checker)
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (!mppi_) {throw nav2_core::ControllerException("GpuMPPI: not configured");}

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd.header.stamp = clock_->now();

  geometry_msgs::msg::PoseStamped carrot, goal;
  if (!selectCarrot(pose, carrot, goal)) {
    throw nav2_core::InvalidPath("GpuMPPI: received an empty plan");
  }
  const double robot_yaw = tf2::getYaw(pose.pose.orientation);

  // Within the xy tolerance, rotate in place to the goal heading.
  if (rotate_to_goal_heading_ && goal_checker) {
    geometry_msgs::msg::Pose pose_tol;
    geometry_msgs::msg::Twist vel_tol;
    if (goal_checker->getTolerances(pose_tol, vel_tol)) {
      const double d = std::hypot(goal.pose.position.x - pose.pose.position.x,
          goal.pose.position.y - pose.pose.position.y);
      if (d <= pose_tol.position.x) {
        const double err = angles::shortest_angular_distance(
          robot_yaw, tf2::getYaw(goal.pose.orientation));
        cmd.twist.angular.z = std::clamp(rotate_gain_ * err, -rotate_max_wz_, rotate_max_wz_);
        return cmd;
      }
    }
  }

  // Capture sampled rollouts only when subscribed.
  const bool want_samples = viz_samples_ > 0 && samples_pub_->is_activated() &&
    samples_pub_->get_subscription_count() > 0;

  gpu_mppi::Command2D u;
  try {
    mppi_->setSampleCapture(want_samples ? viz_samples_ : 0, viz_time_step_);
    bindCostmap();
    gpu_mppi::State2D s0;
    s0.x = static_cast<float>(pose.pose.position.x);
    s0.y = static_cast<float>(pose.pose.position.y);
    s0.yaw = static_cast<float>(robot_yaw);
    u = mppi_->step(s0, static_cast<float>(carrot.pose.position.x),
        static_cast<float>(carrot.pose.position.y));
  } catch (const std::runtime_error & e) {
    throw nav2_core::NoValidControl(std::string("GpuMPPI: ") + e.what());
  }

  cmd.twist.linear.x = u.v;
  cmd.twist.angular.z = u.w;

  if (publish_trajectory_) {
    carrot.header.stamp = cmd.header.stamp;
    if (carrot_pub_->is_activated()) {carrot_pub_->publish(carrot);}
    publishTrajectory(pose.header.frame_id);
  }
  if (want_samples) {publishSamples(pose.header.frame_id, cmd.header.stamp);}
  return cmd;
}

void GpuMPPI::publishTrajectory(const std::string & frame)
{
  if (!traj_pub_->is_activated() || traj_pub_->get_subscription_count() == 0) {return;}
  nav_msgs::msg::Path path;
  path.header.frame_id = frame;
  path.header.stamp = clock_->now();
  for (const auto & s : mppi_->getBestTrajectory()) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = s.x;
    ps.pose.position.y = s.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, s.yaw);
    ps.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(ps);
  }
  traj_pub_->publish(path);
}

// Draw all samples as one LINE_LIST, coloured by log cost (green low, red high).
void GpuMPPI::publishSamples(
  const std::string & frame, const builtin_interfaces::msg::Time & stamp)
{
  const auto s = mppi_->getSamples();
  if (s.n == 0 || s.pts < 2) {return;}

  const float cmin = *std::min_element(s.cost.begin(), s.cost.end());
  const float cmax = *std::max_element(s.cost.begin(), s.cost.end());
  const float span = std::log1p(std::max(0.0f, cmax - cmin));

  visualization_msgs::msg::Marker m;
  m.header.frame_id = frame;
  m.header.stamp = stamp;
  m.ns = "gpu_mppi_samples";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::LINE_LIST;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.006;
  const size_t nverts = static_cast<size_t>(s.n) * (s.pts - 1) * 2;
  m.points.reserve(nverts);
  m.colors.reserve(nverts);

  for (int i = 0; i < s.n; ++i) {
    const float a = span > 0.0f ? std::log1p(s.cost[i] - cmin) / span : 0.0f;
    std_msgs::msg::ColorRGBA c;
    c.r = a;
    c.g = 1.0f - a;
    c.b = 0.2f;
    c.a = 0.45f;
    const float * xy = s.xy.data() + static_cast<size_t>(i) * s.pts * 2;
    for (int j = 0; j + 1 < s.pts; ++j) {
      geometry_msgs::msg::Point p0, p1;
      p0.x = xy[2 * j];     p0.y = xy[2 * j + 1];     p0.z = 0.02;
      p1.x = xy[2 * j + 2]; p1.y = xy[2 * j + 3];     p1.z = 0.02;
      m.points.push_back(p0);
      m.points.push_back(p1);
      m.colors.push_back(c);
      m.colors.push_back(c);
    }
  }
  visualization_msgs::msg::MarkerArray arr;
  arr.markers.push_back(std::move(m));
  samples_pub_->publish(arr);
}

}  // namespace gpu_mppi_controller

PLUGINLIB_EXPORT_CLASS(gpu_mppi_controller::GpuMPPI, nav2_core::Controller)
