// Copyright (c) 2026, AGV Navigation Team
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
// limitations under the License.

#ifndef NAV2_SMAC_PLANNER__WINDOW_GUIDANCE_HPP_
#define NAV2_SMAC_PLANNER__WINDOW_GUIDANCE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/node_lattice.hpp"

namespace nav2_smac_planner
{

struct WindowGuidanceRequest
{
  bool allow_unknown{false};
  int max_iterations{200000};
  int max_on_approach_iterations{1000};
  double max_planning_time_s{0.8};
  float lookup_table_dim{401.0f};
  unsigned int num_headings{16u};
  float tolerance_cells{2.0f};
  double half_length_m{0.0};
  double half_width_m{0.0};
  unsigned int start_x{0u};
  unsigned int start_y{0u};
  unsigned int start_bin{0u};
  unsigned int goal_x{0u};
  unsigned int goal_y{0u};
  unsigned int goal_bin{0u};
};

// 从物理障碍/未知格（>=254）生成软边界代价或中心引导图，保留原图外廓与走廊 253 掩码。
inline void applyClearanceMap(
  const unsigned char * raw_cells,
  unsigned char * out_cells,
  int width,
  int height,
  int radius,
  int guide = 0)
{
  const std::size_t total = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::copy(raw_cells, raw_cells + total, out_cells);
  if (radius <= 0 || width <= 0 || height <= 0) {
    return;
  }

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (raw_cells[y * width + x] < 254u) {
        continue;
      }
      // 8 邻域全为致命/未知的内部障碍格不会成为任何自由格的最近障碍，跳过可保持逐格等价并大幅提速。
      bool interior = true;
      for (int ny = std::max(0, y - 1); ny <= std::min(height - 1, y + 1) && interior; ++ny) {
        for (int nx = std::max(0, x - 1); nx <= std::min(width - 1, x + 1); ++nx) {
          if (raw_cells[ny * width + nx] < 254u) {
            interior = false;
            break;
          }
        }
      }
      if (interior) {
        continue;
      }

      const int j_min = std::max(-y, -radius);
      const int j_max = std::min(height - 1 - y, radius);
      const int i_min = std::max(-x, -radius);
      const int i_max = std::min(width - 1 - x, radius);
      for (int j = j_min; j <= j_max; ++j) {
        for (int i = i_min; i <= i_max; ++i) {
          if (guide > 0 && i * i + j * j > radius * radius) {
            continue;
          }
          const int d = std::max(std::abs(i), std::abs(j));
          if (d == 0) {
            continue;
          }
          const int c = guide > 0 ?
            (i * i + j * j <= guide * guide ? 253 : 252) :
            (252 * (radius + 1 - d) / radius);
          unsigned char & target = out_cells[(y + j) * width + (x + i)];
          if (target < static_cast<unsigned char>(c)) {
            target = static_cast<unsigned char>(c);
          }
        }
      }
    }
  }
}

// 8 连通点机器人连通性检查（<253），用于原图快速拒止和判断中心引导图是否连通。
inline bool gridConnected(
  const unsigned char * cells,
  int width,
  int height,
  int start_idx,
  int goal_idx)
{
  const int total = width * height;
  if (width <= 0 || height <= 0 || start_idx < 0 || start_idx >= total ||
    goal_idx < 0 || goal_idx >= total)
  {
    return false;
  }
  if (cells[start_idx] >= 253u || cells[goal_idx] >= 253u) {
    return false;
  }
  std::vector<unsigned char> seen(static_cast<std::size_t>(total), 0u);
  std::vector<int> queue;
  queue.reserve(static_cast<std::size_t>(total / 4 + 16));
  queue.push_back(start_idx);
  seen[static_cast<std::size_t>(start_idx)] = 1u;
  for (std::size_t head = 0; head < queue.size(); ++head) {
    const int p = queue[head];
    if (p == goal_idx) {
      return true;
    }
    const int x = p % width;
    const int y = p / width;
    for (int j = std::max(0, y - 1); j <= std::min(height - 1, y + 1); ++j) {
      for (int k = std::max(0, x - 1); k <= std::min(width - 1, x + 1); ++k) {
        const int n = j * width + k;
        if (!seen[static_cast<std::size_t>(n)] && cells[n] < 253u) {
          seen[static_cast<std::size_t>(n)] = 1u;
          queue.push_back(n);
        }
      }
    }
  }
  return false;
}

// 在既有总迭代与总时间预算内执行两阶段净空引导搜索：
// Pass 0：2 格软边界代价（<=252）快搜，避免贴角且不损失任何合法窄缝；
// Pass 1：若未收敛则改用 S4.1 中心引导启发式（setGoal 建障碍启发，扩展前恢复 2 格软代价），
//         窄道不连通时退回角度量化带软代价。退出前始终恢复原始 costmap 与规划器预算。
inline bool searchWindowWithGuidance(
  AStarAlgorithm<NodeLattice> & planner,
  GridCollisionChecker & checker,
  nav2_costmap_2d::Costmap2D & costmap,
  const WindowGuidanceRequest & req,
  NodeLattice::CoordinateVector & path,
  int & total_iterations)
{
  total_iterations = 0;
  path.clear();

  const int width = static_cast<int>(costmap.getSizeInCellsX());
  const int height = static_cast<int>(costmap.getSizeInCellsY());
  const std::size_t total = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (width <= 0 || height <= 0 || !(req.max_planning_time_s > 0.0) || req.max_iterations <= 0) {
    return false;
  }

  const std::vector<unsigned char> raw(costmap.getCharMap(), costmap.getCharMap() + total);
  struct RestoreGuard
  {
    AStarAlgorithm<NodeLattice> & planner;
    nav2_costmap_2d::Costmap2D & costmap;
    const std::vector<unsigned char> & raw;
    const WindowGuidanceRequest & req;
    ~RestoreGuard()
    {
      std::copy(raw.begin(), raw.end(), costmap.getCharMap());
      int max_iters = req.max_iterations;
      planner.initialize(
        req.allow_unknown, max_iters, req.max_on_approach_iterations,
        req.max_planning_time_s, req.lookup_table_dim, req.num_headings);
    }
  } guard{planner, costmap, raw, req};

  const int start_idx = static_cast<int>(costmap.getIndex(req.start_x, req.start_y));
  const int goal_idx = static_cast<int>(costmap.getIndex(req.goal_x, req.goal_y));
  if (!gridConnected(raw.data(), width, height, start_idx, goal_idx)) {
    return false;
  }

  const auto t0 = std::chrono::steady_clock::now();
  const auto elapsed_s = [&t0]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };

  const int boundary_cells = static_cast<int>(std::ceil(std::sqrt(2.0)));
  constexpr int kFirstPassMaxIterations = 5000;

  // Pass 0：2 格软边界代价（<=252）快搜 5000 步。
  int pass0_budget = std::min(req.max_iterations, kFirstPassMaxIterations);
  applyClearanceMap(raw.data(), costmap.getCharMap(), width, height, boundary_cells, 0);
  planner.initialize(
    req.allow_unknown, pass0_budget, req.max_on_approach_iterations,
    req.max_planning_time_s, req.lookup_table_dim, req.num_headings);
  planner.setCollisionChecker(&checker);
  planner.setStart(req.start_x, req.start_y, req.start_bin);
  planner.setGoal(req.goal_x, req.goal_y, req.goal_bin);

  int iter0 = 0;
  if (planner.createPath(path, iter0, req.tolerance_cells)) {
    total_iterations = iter0;
    return true;
  }
  total_iterations = iter0;

  const double remaining_s = req.max_planning_time_s - elapsed_s();
  int remaining_iters = req.max_iterations - iter0;
  if (!(remaining_s > 0.0) || remaining_iters <= 0) {
    return false;
  }

  // Pass 1：中心引导启发式（外接矩形半长/半宽 + 栅格对角）或窄道带状软代价。
  const double d = costmap.getResolution();
  const double l = std::max(0.0, req.half_length_m);
  const double w = std::max(0.0, req.half_width_m);
  const double r = std::hypot(l, w);
  const int guide = static_cast<int>(std::ceil(std::max(l, w) / d + std::sqrt(2.0)));
  const int range = std::max(guide, static_cast<int>(std::ceil(r / d + std::sqrt(0.5))));

  applyClearanceMap(raw.data(), costmap.getCharMap(), width, height, range, guide);
  const bool use_guided = gridConnected(costmap.getCharMap(), width, height, start_idx, goal_idx);
  if (!use_guided) {
    const int band = static_cast<int>(
      std::ceil(std::sqrt(2.0) + 2.0 * r * std::sin(M_PI / 72.0) / d));
    applyClearanceMap(raw.data(), costmap.getCharMap(), width, height, band, 0);
  }

  planner.initialize(
    req.allow_unknown, remaining_iters, req.max_on_approach_iterations,
    remaining_s, req.lookup_table_dim, req.num_headings);
  planner.setCollisionChecker(&checker);
  planner.setStart(req.start_x, req.start_y, req.start_bin);
  planner.setGoal(req.goal_x, req.goal_y, req.goal_bin);
  // setGoal 已完成中心引导图的障碍启发下采样；扩展前恢复 2 格软代价，避免双重膨胀。
  if (use_guided) {
    applyClearanceMap(raw.data(), costmap.getCharMap(), width, height, boundary_cells, 0);
  }

  path.clear();
  int iter1 = 0;
  const bool ok = planner.createPath(path, iter1, req.tolerance_cells);
  total_iterations = iter0 + iter1;
  return ok;
}

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__WINDOW_GUIDANCE_HPP_
