// Copyright (c) 2021 Samsung Research America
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

#include <math.h>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_smac_planner/node_hybrid.hpp"
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "../src/window_collision.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

TEST(SmacWindowCollision, RejectsCornerContactBetweenClearOrientations)
{
  constexpr double resolution_m = 0.05;
  nav2_costmap_2d::Costmap2D map(60, 60, resolution_m, 0.0, 0.0, 0);
  std::vector<uint8_t> costs(60 * 60, 0);
  const agv_nav_core::avoidance::Footprint body{0.33, 0.33, 0.25};
  costs[20 * 60 + 20] = nav2_smac_planner::OCCUPIED;
  const nav2_smac_planner::WindowFootprintCollision check(map, costs, body);
  const double padded_head_m = 0.38, padded_width_m = 0.30;
  const double yaw = std::atan2(padded_width_m, padded_head_m);
  const double centre_x_m = 1.0 - std::hypot(padded_head_m, padded_width_m) + 1e-5;
  const nav2_smac_planner::GridPose a{centre_x_m / resolution_m - 0.5, 20.0, yaw - 0.0125};
  const nav2_smac_planner::GridPose b{a.x_cells, a.y_cells, yaw + 0.0125};
  ASSERT_FALSE(check.blocked(a));
  ASSERT_FALSE(check.blocked(b));
  EXPECT_TRUE(check.blocked(a, b));
  EXPECT_TRUE(check.blocked(b, a));
  auto away_start = a, away_end = b;
  away_start.y_cells += 0.60 / resolution_m;
  away_end.y_cells = away_start.y_cells;
  EXPECT_FALSE(check.blocked(away_start, away_end));
}

TEST(SmacWindowCollision, RejectsUnknownAndKeepsInscribedCostOutOfBodyGeometry)
{
  nav2_costmap_2d::Costmap2D map(60, 60, 0.05, 0.0, 0.0, 0);
  std::vector<uint8_t> costs(60 * 60, 0);
  const agv_nav_core::avoidance::Footprint body{0.38, 0.28, 0.22};
  const nav2_smac_planner::GridPose start{29., 30., 0.}, end{30., 30., 0.};
  costs[30 * 60 + 37] = nav2_smac_planner::INSCRIBED;
  const nav2_smac_planner::WindowFootprintCollision inscribed(map, costs, body);
  EXPECT_FALSE(inscribed.blocked(start, end));
  costs[30 * 60 + 37] = nav2_smac_planner::UNKNOWN;
  const nav2_smac_planner::WindowFootprintCollision unknown(map, costs, body);
  EXPECT_TRUE(unknown.blocked(start, end));
  EXPECT_TRUE(unknown.blocked({0., 0., 0.}));
}

TEST(SmacWindowCollision, ChecksKnownFrontStopOnlyOnForwardMotion)
{
  using nav2_smac_planner::GridPose;
  using nav2_smac_planner::WindowFootprintCollision;
  nav2_costmap_2d::Costmap2D map(60, 60, 0.05, 0.0, 0.0, 0);
  std::vector<uint8_t> costs(60 * 60, 0);
  const agv_nav_core::avoidance::Footprint body{0.38, 0.28, 0.22};
  const WindowFootprintCollision::FrontStop stop{0.50, 0.64};
  const GridPose a{24., 30., 0.}, b{26., 30., 0.};
  costs[30 * 60 + 40] = nav2_smac_planner::OCCUPIED;
  const WindowFootprintCollision projected(map, costs, body, stop);
  EXPECT_FALSE(projected.blocked(a));
  EXPECT_TRUE(projected.blocked(a, b));
  EXPECT_EQ(projected.frontStopRejections(), 1u);
  EXPECT_FALSE(projected.blocked(b, a));
  EXPECT_FALSE(projected.blocked(a, {a.x_cells, a.y_cells, 0.1}));
  EXPECT_FALSE(projected.blocked(a, {a.x_cells, a.y_cells + 2.0, a.yaw_rad}));
  const WindowFootprintCollision no_receipt(map, costs, body);
  EXPECT_FALSE(no_receipt.blocked(a, b));
  costs[30 * 60 + 40] = nav2_smac_planner::UNKNOWN;
  const WindowFootprintCollision unknown(map, costs, body, stop);
  EXPECT_FALSE(unknown.blocked(a, b));
}

// Simple wrapper to be able to call a private member
class LatticeWrap : public nav2_smac_planner::SmacPlannerLattice
{
public:
  void callDynamicParams(std::vector<rclcpp::Parameter> parameters)
  {
    dynamicParametersCallback(parameters);
  }
};

// SMAC smoke tests for plugin-level issues rather than algorithms
// (covered by more extensively testing in other files)
// System tests in nav2_system_tests will actually plan with this work

TEST(SmacTest, test_smac_lattice)
{
  rclcpp_lifecycle::LifecycleNode::SharedPtr nodeLattice =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("SmacLatticeTest");

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros =
    std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  costmap_ros->on_configure(rclcpp_lifecycle::State());

  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.position.x = 0.0;
  start.pose.position.y = 0.0;
  start.pose.orientation.w = 1.0;
  goal.pose.position.x = 1.0;
  goal.pose.position.y = 1.0;
  goal.pose.orientation.w = 1.0;
  auto planner = std::make_unique<nav2_smac_planner::SmacPlannerLattice>();
  try {
    // Expect to throw due to invalid prims file in param
    planner->configure(nodeLattice, "test", nullptr, costmap_ros);
  } catch (...) {
  }
  planner->activate();

  try {
    planner->createPlan(start, goal);
  } catch (...) {
  }

  planner->deactivate();
  planner->cleanup();

  planner.reset();
  costmap_ros->on_cleanup(rclcpp_lifecycle::State());
  costmap_ros.reset();
  nodeLattice.reset();
}

TEST(SmacTest, test_smac_lattice_reconfigure)
{
  rclcpp_lifecycle::LifecycleNode::SharedPtr nodeLattice =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("SmacLatticeTest");

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros =
    std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  costmap_ros->on_configure(rclcpp_lifecycle::State());

  auto planner = std::make_unique<LatticeWrap>();
  try {
    // Expect to throw due to invalid prims file in param
    planner->configure(nodeLattice, "test", nullptr, costmap_ros);
  } catch (...) {
  }
  planner->activate();

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    nodeLattice->get_node_base_interface(), nodeLattice->get_node_topics_interface(),
    nodeLattice->get_node_graph_interface(),
    nodeLattice->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("test.allow_unknown", false),
      rclcpp::Parameter("test.max_iterations", -1),
      rclcpp::Parameter("test.cache_obstacle_heuristic", true),
      rclcpp::Parameter("test.reverse_penalty", 5.0),
      rclcpp::Parameter("test.change_penalty", 1.0),
      rclcpp::Parameter("test.non_straight_penalty", 2.0),
      rclcpp::Parameter("test.cost_penalty", 2.0),
      rclcpp::Parameter("test.retrospective_penalty", 0.2),
      rclcpp::Parameter("test.analytic_expansion_ratio", 4.0),
      rclcpp::Parameter("test.max_planning_time", 10.0),
      rclcpp::Parameter("test.lookup_table_size", 30.0),
      rclcpp::Parameter("test.smooth_path", false),
      rclcpp::Parameter("test.analytic_expansion_max_length", 42.0),
      rclcpp::Parameter("test.tolerance", 42.0),
      rclcpp::Parameter("test.rotation_penalty", 42.0),
      rclcpp::Parameter("test.max_on_approach_iterations", 42),
      rclcpp::Parameter("test.allow_reverse_expansion", true)});

  try {
    // All of these params will re-init A* which will involve loading the control set file
    // which will cause an exception because the file does not exist. This will cause an
    // expected failure preventing parameter updates from being successfully processed
    rclcpp::spin_until_future_complete(
      nodeLattice->get_node_base_interface(),
      results);
  } catch (...) {
  }

  // So instead, lets call manually on a change
  std::vector<rclcpp::Parameter> parameters;
  parameters.push_back(rclcpp::Parameter("test.lattice_filepath", std::string("HI")));
  EXPECT_THROW(planner->callDynamicParams(parameters), std::runtime_error);
}
