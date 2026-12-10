// Copyright (c) 2021, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include <string>
#include <memory>
#include <vector>
#include <algorithm>
#include <cinttypes>
#include <limits>

#include "Eigen/Core"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "window_collision.hpp"

// #define BENCHMARK_TESTING

namespace nav2_smac_planner
{

using namespace std::chrono;  // NOLINT
using rcl_interfaces::msg::ParameterType;

SmacPlannerLattice::SmacPlannerLattice()
: _a_star(nullptr),
  _collision_checker(nullptr, 1, nullptr),
  _smoother(nullptr),
  _costmap(nullptr)
{
}

SmacPlannerLattice::~SmacPlannerLattice()
{
  RCLCPP_INFO(
    _logger, "Destroying plugin %s of type SmacPlannerLattice",
    _name.c_str());
}

void SmacPlannerLattice::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>/*tf*/,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  _node = parent;
  auto node = parent.lock();
  _logger = node->get_logger();
  _clock = node->get_clock();
  _costmap = costmap_ros->getCostmap();
  _costmap_ros = costmap_ros;
  _name = name;
  _global_frame = costmap_ros->getGlobalFrameID();
  _raw_plan_publisher = node->create_publisher<nav_msgs::msg::Path>("unsmoothed_plan", 1);
  nav2_util::declare_parameter_if_not_declared(node, name + ".agv_window_topic", rclcpp::ParameterValue(""));
  node->get_parameter(name + ".agv_window_topic", _window_topic);
  if (!_window_topic.empty()) {
    _window_ack = node->create_publisher<std_msgs::msg::Header>(
      _window_topic + "/applied", rclcpp::QoS(1).reliable().transient_local());
    _blocked_start_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      _window_topic + "/blocked_start", rclcpp::QoS(1).reliable());
  }

  RCLCPP_INFO(_logger, "Configuring %s of type SmacPlannerLattice", name.c_str());

  // General planner params
  double analytic_expansion_max_length_m;
  bool smooth_path;

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".tolerance", rclcpp::ParameterValue(0.25));
  _tolerance = static_cast<float>(node->get_parameter(name + ".tolerance").as_double());
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".allow_unknown", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".allow_unknown", _allow_unknown);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_iterations", rclcpp::ParameterValue(1000000));
  node->get_parameter(name + ".max_iterations", _max_iterations);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_on_approach_iterations", rclcpp::ParameterValue(1000));
  node->get_parameter(name + ".max_on_approach_iterations", _max_on_approach_iterations);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".smooth_path", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".smooth_path", smooth_path);

  // Default to a well rounded model: 16 bin, 0.4m turning radius, ackermann model
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lattice_filepath", rclcpp::ParameterValue(
      ament_index_cpp::get_package_share_directory("nav2_smac_planner") +
      "/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann/output.json"));
  node->get_parameter(name + ".lattice_filepath", _search_info.lattice_filepath);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cache_obstacle_heuristic", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".cache_obstacle_heuristic", _search_info.cache_obstacle_heuristic);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".reverse_penalty", rclcpp::ParameterValue(2.0));
  node->get_parameter(name + ".reverse_penalty", _search_info.reverse_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".change_penalty", rclcpp::ParameterValue(0.05));
  node->get_parameter(name + ".change_penalty", _search_info.change_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".non_straight_penalty", rclcpp::ParameterValue(1.05));
  node->get_parameter(name + ".non_straight_penalty", _search_info.non_straight_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cost_penalty", rclcpp::ParameterValue(2.0));
  node->get_parameter(name + ".cost_penalty", _search_info.cost_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".retrospective_penalty", rclcpp::ParameterValue(0.015));
  node->get_parameter(name + ".retrospective_penalty", _search_info.retrospective_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".rotation_penalty", rclcpp::ParameterValue(5.0));
  node->get_parameter(name + ".rotation_penalty", _search_info.rotation_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".analytic_expansion_ratio", rclcpp::ParameterValue(3.5));
  node->get_parameter(name + ".analytic_expansion_ratio", _search_info.analytic_expansion_ratio);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".analytic_expansion_max_length", rclcpp::ParameterValue(3.0));
  node->get_parameter(name + ".analytic_expansion_max_length", analytic_expansion_max_length_m);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_planning_time", rclcpp::ParameterValue(5.0));
  node->get_parameter(name + ".max_planning_time", _max_planning_time);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookup_table_size", rclcpp::ParameterValue(20.0));
  node->get_parameter(name + ".lookup_table_size", _lookup_table_size);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".allow_reverse_expansion", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".allow_reverse_expansion", _search_info.allow_reverse_expansion);

  _metadata = LatticeMotionTable::getLatticeMetadata(_search_info.lattice_filepath);
  _search_info.analytic_expansion_max_length = analytic_expansion_max_length_m / planningResolution();
  _search_info.minimum_turning_radius = _metadata.min_turning_radius / planningResolution();
  if (!_window_topic.empty()) {
    _allow_unknown = false;
    _search_info.cache_obstacle_heuristic = false;
  }
  _motion_model = MotionModel::STATE_LATTICE;

  if (_max_on_approach_iterations <= 0) {
    RCLCPP_INFO(
      _logger, "On approach iteration selected as <= 0, "
      "disabling tolerance and on approach iterations.");
    _max_on_approach_iterations = std::numeric_limits<int>::max();
  }

  if (_max_iterations <= 0) {
    RCLCPP_INFO(
      _logger, "maximum iteration selected as <= 0, "
      "disabling maximum iterations.");
    _max_iterations = std::numeric_limits<int>::max();
  }

  float lookup_table_dim =
    static_cast<float>(_lookup_table_size) /
    static_cast<float>(planningResolution());

  // Make sure its a whole number
  lookup_table_dim = static_cast<float>(static_cast<int>(lookup_table_dim));

  // Make sure its an odd number
  if (static_cast<int>(lookup_table_dim) % 2 == 0) {
    RCLCPP_INFO(
      _logger,
      "Even sized heuristic lookup table size set %f, increasing size by 1 to make odd",
      lookup_table_dim);
    lookup_table_dim += 1.0;
  }

  // Initialize collision checker using 72 evenly sized bins instead of the lattice
  // heading angles. This is done so that we have precomputed angles every 5 degrees.
  // If we used the sparse lattice headings (usually 16), then when we attempt to collision
  // check for intermediary points of the primitives, we're forced to round to one of the 16
  // increments causing "wobbly" checks that could cause larger robots to virtually show collisions
  // in valid configurations. This approximation helps to bound orientation error for all checks
  // in exchange for slight inaccuracies in the collision headings in terminal search states.
  _collision_checker = GridCollisionChecker(_costmap, 72u, node);
  _collision_checker.setFootprint(
    costmap_ros->getRobotFootprint(),
    costmap_ros->getUseRadius(),
    findCircumscribedCost(costmap_ros));

  // Initialize A* template
  _a_star = std::make_unique<AStarAlgorithm<NodeLattice>>(_motion_model, _search_info);
  _a_star->initialize(
    _allow_unknown,
    _max_iterations,
    _max_on_approach_iterations,
    _max_planning_time,
    lookup_table_dim,
    _metadata.number_of_headings);

  // Initialize path smoother
  if (smooth_path) {
    SmootherParams params;
    params.get(node, name);
    _smoother = std::make_unique<Smoother>(params);
    _smoother->initialize(_metadata.min_turning_radius);
  }

  RCLCPP_INFO(
    _logger, "Configured plugin %s of type SmacPlannerLattice with "
    "maximum iterations %i, max on approach iterations %i, "
    "and %s. Tolerance %.2f. Using motion model: %s. State lattice file: %s.",
    _name.c_str(), _max_iterations, _max_on_approach_iterations,
    _allow_unknown ? "allowing unknown traversal" : "not allowing unknown traversal",
    _tolerance, toString(_motion_model).c_str(), _search_info.lattice_filepath.c_str());
}

void SmacPlannerLattice::activate()
{
  RCLCPP_INFO(
    _logger, "Activating plugin %s of type SmacPlannerLattice",
    _name.c_str());
  _raw_plan_publisher->on_activate();
  auto node = _node.lock();
  if (_window_ack) {
    _window_ack->on_activate();
    _blocked_start_pub->on_activate();
    clearBlockedStart();
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    _window_sub = node->create_subscription<nav2_msgs::msg::Costmap>(
      _window_topic, qos, [this](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {
        const auto & meta = msg->metadata;
        const auto & origin = meta.origin;
        const auto & q = origin.orientation;
        const auto cells = static_cast<uint64_t>(meta.size_x) * meta.size_y;
        if (msg->header.frame_id != _global_frame || msg->header.stamp.sec <= 0 ||
          msg->header.stamp.nanosec >= 1000000000U || !cells || cells > 4000000 ||
          cells != msg->data.size() || !std::isfinite(meta.resolution) || meta.resolution <= 0.f ||
          meta.update_time.sec < 0 || meta.update_time.nanosec >= 1000000000U ||
          meta.update_time == builtin_interfaces::msg::Time{} || origin.position.z != 0.0 ||
          !std::isfinite(origin.position.x) || !std::isfinite(origin.position.y) ||
          q.x != 0.0 || q.y != 0.0 || !std::isfinite(q.z) || !std::isfinite(q.w) ||
          std::abs(q.z * q.z + q.w * q.w - 1.0) > 1e-6)
        {
          return;
        }
        std::lock_guard<std::mutex> lock(_window_mutex);
        if (_window && rclcpp::Time(msg->header.stamp) <= rclcpp::Time(_window->header.stamp)) {return;}
        _window = std::move(msg);
        acknowledgeWindow();
      });
    _window_body_sub = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      "/global_costmap/agv_bypass_footprint", qos, [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
        if (msg->header.frame_id != _costmap_ros->getBaseFrameID() || msg->header.stamp.sec <= 0 ||
          msg->header.stamp.nanosec >= 1000000000U || msg->polygon.points.size() != 4 ||
          !std::all_of(msg->polygon.points.begin(), msg->polygon.points.end(), [](const auto & p) {
            return std::isfinite(p.x) && std::isfinite(p.y) && p.x != 0 && p.y != 0;
          }))
        {
          return;
        }
        std::lock_guard<std::mutex> lock(_window_mutex);
        if (_window_body && rclcpp::Time(msg->header.stamp) <= rclcpp::Time(_window_body->header.stamp)) {return;}
        _window_body = std::move(msg);
        acknowledgeWindow();
      });
    _window_front_stop_sub = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      _window_topic + "/front_stop", qos, [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
        const auto & p = msg->polygon.points;
        if (msg->header.frame_id != _costmap_ros->getBaseFrameID() || msg->header.stamp.sec <= 0 ||
          msg->header.stamp.nanosec >= 1000000000U || (!p.empty() && (p.size() != 4 ||
          !std::all_of(p.begin(), p.end(), [](const auto & v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && v.z == 0.0f;
          }) || p[0].x < 0.0f || p[1].x <= p[0].x || p[0].y >= 0.0f ||
          p[0].x != p[3].x || p[1].x != p[2].x || p[0].y != p[1].y ||
          p[2].y != p[3].y || p[2].y != -p[0].y)))
        {
          return;
        }
        std::lock_guard<std::mutex> lock(_window_mutex);
        if (_window_front_stop &&
          rclcpp::Time(msg->header.stamp) <= rclcpp::Time(_window_front_stop->header.stamp)) {return;}
        _window_front_stop = std::move(msg);
        acknowledgeWindow();
      });
  }
  // Add callback for dynamic parameters
  _dyn_params_handler = node->add_on_set_parameters_callback(
    std::bind(&SmacPlannerLattice::dynamicParametersCallback, this, std::placeholders::_1));
}

void SmacPlannerLattice::deactivate()
{
  RCLCPP_INFO(
    _logger, "Deactivating plugin %s of type SmacPlannerLattice",
    _name.c_str());
  _raw_plan_publisher->on_deactivate();
  _dyn_params_handler.reset();
  if (_window_ack) {
    _window_sub.reset();
    _window_body_sub.reset();
    _window_front_stop_sub.reset();
    std::lock_guard<std::mutex> lock(_window_mutex);
    _window_ack->on_deactivate();
    _blocked_start_pub->on_deactivate();
    _window.reset();
    _window_body.reset();
    _window_front_stop.reset();
  }
}

void SmacPlannerLattice::cleanup()
{
  RCLCPP_INFO(
    _logger, "Cleaning up plugin %s of type SmacPlannerLattice",
    _name.c_str());
  _a_star.reset();
  _smoother.reset();
  _raw_plan_publisher.reset();
  _window_ack.reset();
  _blocked_start_pub.reset();
}

double SmacPlannerLattice::planningResolution() const
{
  return _window_topic.empty() ? _costmap->getResolution() : _metadata.grid_resolution;
}

void SmacPlannerLattice::acknowledgeWindow()
{
  if (_window && _window_body && _window_front_stop &&
    _window->header.stamp == _window_body->header.stamp && _window->header.stamp == _window_front_stop->header.stamp &&
    _window_ack && _window_ack->is_activated())
  {
    const auto accepted_ns = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    RCLCPP_INFO(_logger, "Planning window ready: revision=%" PRId64 " accepted_ns=%" PRId64 " grid_ns=%" PRId64,
      rclcpp::Time(_window->header.stamp).nanoseconds(), static_cast<int64_t>(accepted_ns),
      rclcpp::Time(_window->metadata.update_time).nanoseconds());
    _window_ack->publish(_window->header);
  }
}

void SmacPlannerLattice::clearBlockedStart()
{
  if (_blocked_start_pub && _blocked_start_pub->is_activated()) {
    geometry_msgs::msg::PoseStamped clear;
    clear.header.frame_id = _global_frame;
    _blocked_start_pub->publish(clear);
  }
}

nav_msgs::msg::Path SmacPlannerLattice::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  std::lock_guard<std::mutex> lock_reinit(_mutex);
  if (!_window_topic.empty()) {
    nav2_msgs::msg::Costmap::ConstSharedPtr window;
    geometry_msgs::msg::PolygonStamped::ConstSharedPtr body;
    geometry_msgs::msg::PolygonStamped::ConstSharedPtr front;
    {
      std::lock_guard<std::mutex> lock(_window_mutex);
      window = _window;
      body = _window_body;
      front = _window_front_stop;
    }
    if (!window || !body || !front || window->header.stamp != start.header.stamp ||
      body->header.stamp != start.header.stamp || front->header.stamp != start.header.stamp ||
      std::abs(window->metadata.resolution - planningResolution()) > 1e-6)
    {
      return nav_msgs::msg::Path{};
    }
    const auto & meta = window->metadata;
    if (_window_costmap.getSizeInCellsX() != meta.size_x ||
      _window_costmap.getSizeInCellsY() != meta.size_y ||
      _window_costmap.getResolution() != planningResolution())
    {
      _window_costmap.resizeMap(meta.size_x, meta.size_y, planningResolution(), 0.0, 0.0);
    }
    std::copy(window->data.begin(), window->data.end(), _window_costmap.getCharMap());
    agv_nav_core::avoidance::Footprint box;
    for (const auto & p : body->polygon.points) {
      box.head_m = std::max(box.head_m, static_cast<double>(p.x));
      box.tail_m = std::max(box.tail_m, -static_cast<double>(p.x));
      box.half_width_m = std::max(box.half_width_m, std::abs(static_cast<double>(p.y)));
    }
    if (box.head_m <= 0.0 || box.tail_m <= 0.0 || box.half_width_m <= 0.0) {
      return nav_msgs::msg::Path{};
    }
    std::optional<WindowFootprintCollision::FrontStop> front_stop;
    const auto & p = front->polygon.points;
    if (!p.empty()) {
      if (p[0].x != box.head_m) {return nav_msgs::msg::Path{};}
      front_stop = WindowFootprintCollision::FrontStop{static_cast<double>(p[1].x) - p[0].x,
        2.0 * p[2].y};
    }
    const WindowFootprintCollision collision(_window_costmap, window->data, box, front_stop);
    // createPlan 已持有规划器锁，绑定只活过本次请求，包括 A*、解析接头和平滑后的检验。
    const struct ResetWindow {
      GridCollisionChecker & checker;
      ~ResetWindow() {checker.setWindowCollision(nullptr);}
    } reset{_collision_checker};
    _collision_checker.setWindowCollision(&collision);
    auto plan = planOnCostmap(start, goal, &_window_costmap, &meta.origin);
    if (front_stop) {
      RCLCPP_INFO(_logger, "Planning window front stop: revision=%" PRId64
        " depth_m=%.3f width_m=%.3f rejected=%zu result_poses=%zu",
        rclcpp::Time(window->header.stamp).nanoseconds(), front_stop->depth_m, front_stop->width_m,
        collision.frontStopRejections(), plan.poses.size());
    }
    return plan;
  }

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(_costmap->getMutex()));
  _collision_checker.setFootprint(
    _costmap_ros->getRobotFootprint(),
    _costmap_ros->getUseRadius(),
    findCircumscribedCost(_costmap_ros));
  return planOnCostmap(start, goal, _costmap);
}

nav_msgs::msg::Path SmacPlannerLattice::planOnCostmap(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  nav2_costmap_2d::Costmap2D * costmap,
  const geometry_msgs::msg::Pose * map_from_grid)
{
  const auto a = steady_clock::now();
  _collision_checker.setCostmap(costmap);
  _a_star->setCollisionChecker(&_collision_checker);
  auto grid_start = start.pose, grid_goal = goal.pose;
  tf2::Transform output_transform;
  if (map_from_grid) {
    // T_map_grid 保持原有格角和朝向。Smac 在原生格中搜索，返回位姿再转回 map。
    tf2::fromMsg(*map_from_grid, output_transform);
    const auto inverse = output_transform.inverse();
    tf2::Transform grid_pose;
    tf2::fromMsg(start.pose, grid_pose);
    tf2::toMsg(inverse * grid_pose, grid_start);
    tf2::fromMsg(goal.pose, grid_pose);
    tf2::toMsg(inverse * grid_pose, grid_goal);
  }
  const auto toMap = [&](nav_msgs::msg::Path & path) {
    if (map_from_grid) {
      for (auto & pose : path.poses) {
        tf2::Transform grid_pose;
        tf2::fromMsg(pose.pose, grid_pose);
        tf2::toMsg(output_transform * grid_pose, pose.pose);
      }
    }
  };
  const auto publishRaw = [&](const nav_msgs::msg::Path & path) {
    if (_raw_plan_publisher->get_subscription_count() == 0) {return;}
    if (map_from_grid) {
      auto raw = path;
      toMap(raw);
      _raw_plan_publisher->publish(raw);
    } else {
      _raw_plan_publisher->publish(path);
    }
  };
  const auto * window = _collision_checker.windowCollision();
  const auto clearWindowPath = [&](const nav_msgs::msg::Path & path) {
    if (!window) {return true;}
    if (path.poses.empty()) {return false;}
    const double res = costmap->getResolution();
    GridPose previous{};
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto & p = path.poses[i].pose;
      unsigned int col, row;
      if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
        !costmap->worldToMap(p.position.x, p.position.y, col, row) ||
        costmap->getCost(col, row) >= INSCRIBED)
      {
        return false;
      }
      const GridPose at{(p.position.x - costmap->getOriginX()) / res - 0.5,
        (p.position.y - costmap->getOriginY()) / res - 0.5, tf2::getYaw(p.orientation)};
      if (i == 0 ? window->blocked(at) : window->blocked(previous, at)) {return false;}
      previous = at;
    }
    return true;
  };

  // Set starting point, in A* bin search coordinates
  unsigned int mx_start, my_start, mx_goal, my_goal;
  if (!std::isfinite(grid_start.position.x) || !std::isfinite(grid_start.position.y) ||
    !std::isfinite(grid_goal.position.x) || !std::isfinite(grid_goal.position.y) ||
    !costmap->worldToMap(grid_start.position.x, grid_start.position.y, mx_start, my_start) ||
    !costmap->worldToMap(grid_goal.position.x, grid_goal.position.y, mx_goal, my_goal))
  {
    return nav_msgs::msg::Path{};
  }
  unsigned int start_bin =
    NodeLattice::motion_table.getClosestAngularBin(tf2::getYaw(grid_start.orientation));
  _a_star->setStart(
    mx_start, my_start, start_bin);

  // Set goal point, in A* bin search coordinates
  unsigned int goal_bin =
    NodeLattice::motion_table.getClosestAngularBin(tf2::getYaw(grid_goal.orientation));
  _a_star->setGoal(
    mx_goal, my_goal, goal_bin);

  // Setup message
  nav_msgs::msg::Path plan;
  plan.header.stamp = _clock->now();
  plan.header.frame_id = _global_frame;
  geometry_msgs::msg::PoseStamped pose;
  pose.header = plan.header;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = 0.0;
  pose.pose.orientation.w = 1.0;

  // Corner case of start and goal being on the same cell
  if (std::floor(mx_start) == std::floor(mx_goal) &&
    std::floor(my_start) == std::floor(my_goal) &&
    start_bin == goal_bin)
  {
    pose.pose = grid_start;
    pose.pose.orientation = grid_goal.orientation;
    plan.poses.push_back(pose);
    if (!clearWindowPath(plan)) {plan.poses.clear();}

    // Publish raw path for debug
    publishRaw(plan);
    toMap(plan);

    return plan;
  }

  // Compute plan
  NodeLattice::CoordinateVector path;
  int num_iterations = 0;
  std::string error;
  try {
    if (!_a_star->createPath(
        path, num_iterations, _tolerance / static_cast<float>(costmap->getResolution())))
    {
      if (num_iterations < _a_star->getMaxIterations()) {
        error = std::string("no valid path found");
      } else {
        error = std::string("exceeded maximum iterations");
      }
    }
  } catch (const StartOccupied & e) {
    // Humble 的 ComputePathToPose 无分类结果，回执沿用请求的窗口版本和未取整的 map 系起点。
    if (map_from_grid && _blocked_start_pub) {_blocked_start_pub->publish(start);}
    error = e.what();
  } catch (const std::runtime_error & e) {
    error = "invalid use: ";
    error += e.what();
  }

  if (!error.empty()) {
    RCLCPP_WARN(
      _logger,
      "%s: failed to create plan, %s.",
      _name.c_str(), error.c_str());
    return plan;
  }

  // Convert to world coordinates
  plan.poses.reserve(path.size());
  geometry_msgs::msg::PoseStamped last_pose = pose;
  for (int i = path.size() - 1; i >= 0; --i) {
    pose.pose = getWorldCoords(path[i].x, path[i].y, costmap);
    pose.pose.orientation = getWorldOrientation(path[i].theta);
    if (fabs(pose.pose.position.x - last_pose.pose.position.x) < 1e-4 &&
      fabs(pose.pose.position.y - last_pose.pose.position.y) < 1e-4 &&
      fabs(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(last_pose.pose.orientation)) < 1e-4)
    {
      RCLCPP_DEBUG(
        _logger,
        "Removed a path from the path due to replication. "
        "Make sure your minimum control set does not contain duplicate values!");
      continue;
    }
    last_pose = pose;
    plan.poses.push_back(pose);
  }

  // Publish raw path for debug
  publishRaw(plan);
  if (!clearWindowPath(plan)) {
    RCLCPP_WARN_THROTTLE(_logger, *_clock, 1000, "%s: returned lattice intervals are blocked in the planning window", _name.c_str());
    plan.poses.clear();
    return plan;
  }

  // Find how much time we have left to do smoothing
  steady_clock::time_point b = steady_clock::now();
  duration<double> time_span = duration_cast<duration<double>>(b - a);
  double time_remaining = _max_planning_time - static_cast<double>(time_span.count());

#ifdef BENCHMARK_TESTING
  std::cout << "It took " << time_span.count() * 1000 <<
    " milliseconds with " << num_iterations << " iterations." << std::endl;
#endif

  // Smooth plan
  if (_smoother && num_iterations > 1) {
    if (window) {
      // 平滑改变曲线几何。只有重新通过同窗检查才使用平滑结果，否则交付已核验的原基元点列。
      auto smoothed = plan;
      if (_smoother->smooth(smoothed, costmap, time_remaining) && clearWindowPath(smoothed)) {
        plan = std::move(smoothed);
      }
    } else {
      _smoother->smooth(plan, costmap, time_remaining);
    }
  }

#ifdef BENCHMARK_TESTING
  steady_clock::time_point c = steady_clock::now();
  duration<double> time_span2 = duration_cast<duration<double>>(c - b);
  std::cout << "It took " << time_span2.count() * 1000 <<
    " milliseconds to smooth path." << std::endl;
#endif

  toMap(plan);
  return plan;
}

rcl_interfaces::msg::SetParametersResult
SmacPlannerLattice::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  std::lock_guard<std::mutex> lock_reinit(_mutex);

  bool reinit_a_star = false;
  bool reinit_smoother = false;

  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (name == _name + ".agv_window_topic" ||
      (!_window_topic.empty() && (name == _name + ".allow_unknown" || name == _name + ".cache_obstacle_heuristic") &&
      parameter.get_type() == ParameterType::PARAMETER_BOOL && parameter.as_bool()))
    {
      result.successful = false;
      result.reason = "Planning window topic is fixed while active and window searches require fresh known-space costs";
      return result;
    }
  }

  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == _name + ".max_planning_time") {
        reinit_a_star = true;
        _max_planning_time = parameter.as_double();
      } else if (name == _name + ".tolerance") {
        _tolerance = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".lookup_table_size") {
        reinit_a_star = true;
        _lookup_table_size = parameter.as_double();
      } else if (name == _name + ".reverse_penalty") {
        reinit_a_star = true;
        _search_info.reverse_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".change_penalty") {
        reinit_a_star = true;
        _search_info.change_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".non_straight_penalty") {
        reinit_a_star = true;
        _search_info.non_straight_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".cost_penalty") {
        reinit_a_star = true;
        _search_info.cost_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".rotation_penalty") {
        reinit_a_star = true;
        _search_info.rotation_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".analytic_expansion_ratio") {
        reinit_a_star = true;
        _search_info.analytic_expansion_ratio = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".analytic_expansion_max_length") {
        reinit_a_star = true;
        _search_info.analytic_expansion_max_length =
          static_cast<float>(parameter.as_double()) / planningResolution();
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == _name + ".allow_unknown") {
        reinit_a_star = true;
        _allow_unknown = parameter.as_bool();
      } else if (name == _name + ".cache_obstacle_heuristic") {
        reinit_a_star = true;
        _search_info.cache_obstacle_heuristic = parameter.as_bool();
      } else if (name == _name + ".allow_reverse_expansion") {
        reinit_a_star = true;
        _search_info.allow_reverse_expansion = parameter.as_bool();
      } else if (name == _name + ".smooth_path") {
        if (parameter.as_bool()) {
          reinit_smoother = true;
        } else {
          _smoother.reset();
        }
      }
    } else if (type == ParameterType::PARAMETER_INTEGER) {
      if (name == _name + ".max_iterations") {
        reinit_a_star = true;
        _max_iterations = parameter.as_int();
        if (_max_iterations <= 0) {
          RCLCPP_INFO(
            _logger, "maximum iteration selected as <= 0, "
            "disabling maximum iterations.");
          _max_iterations = std::numeric_limits<int>::max();
        }
      }
    } else if (name == _name + ".max_on_approach_iterations") {
      reinit_a_star = true;
      _max_on_approach_iterations = parameter.as_int();
      if (_max_on_approach_iterations <= 0) {
        RCLCPP_INFO(
          _logger, "On approach iteration selected as <= 0, "
          "disabling tolerance and on approach iterations.");
        _max_on_approach_iterations = std::numeric_limits<int>::max();
      }
    } else if (type == ParameterType::PARAMETER_STRING) {
      if (name == _name + ".lattice_filepath") {
        clearBlockedStart();
        reinit_a_star = true;
        if (_smoother) {
          reinit_smoother = true;
        }
        _search_info.lattice_filepath = parameter.as_string();
        _metadata = LatticeMotionTable::getLatticeMetadata(_search_info.lattice_filepath);
        _search_info.minimum_turning_radius =
          _metadata.min_turning_radius / planningResolution();
      }
    }
  }

  // Re-init if needed with mutex lock (to avoid re-init while creating a plan)
  if (reinit_a_star || reinit_smoother) {
    // convert to grid coordinates
    _search_info.minimum_turning_radius =
      _metadata.min_turning_radius / planningResolution();
    float lookup_table_dim =
      static_cast<float>(_lookup_table_size) /
      static_cast<float>(planningResolution());

    // Make sure its a whole number
    lookup_table_dim = static_cast<float>(static_cast<int>(lookup_table_dim));

    // Make sure its an odd number
    if (static_cast<int>(lookup_table_dim) % 2 == 0) {
      RCLCPP_INFO(
        _logger,
        "Even sized heuristic lookup table size set %f, increasing size by 1 to make odd",
        lookup_table_dim);
      lookup_table_dim += 1.0;
    }

    // Re-Initialize smoother
    if (reinit_smoother) {
      auto node = _node.lock();
      SmootherParams params;
      params.get(node, _name);
      _smoother = std::make_unique<Smoother>(params);
      _smoother->initialize(_metadata.min_turning_radius);
    }

    // Re-Initialize A* template
    if (reinit_a_star) {
      _a_star = std::make_unique<AStarAlgorithm<NodeLattice>>(_motion_model, _search_info);
      _a_star->initialize(
        _allow_unknown,
        _max_iterations,
        _max_on_approach_iterations,
        _max_planning_time,
        lookup_table_dim,
        _metadata.number_of_headings);
    }
  }

  result.successful = true;
  return result;
}

}  // namespace nav2_smac_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_smac_planner::SmacPlannerLattice, nav2_core::GlobalPlanner)
