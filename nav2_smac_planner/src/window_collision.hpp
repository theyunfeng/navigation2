// SPDX-License-Identifier: Apache-2.0
#ifndef NAV2_SMAC_PLANNER__WINDOW_COLLISION_HPP_
#define NAV2_SMAC_PLANNER__WINDOW_COLLISION_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "agv_nav_core/avoidance/cost_grid.hpp"
#include "agv_nav_core/motion/route_follower.hpp"
#include "nav2_smac_planner/collision_checker.hpp"

namespace nav2_smac_planner
{

/// 只在 Bypass 请求内使用。窗口原点是格角；执行验收与搜索复用同一套矩形求交和区间扫掠。
class WindowFootprintCollision final : public WindowCollision
{
public:
  struct FrontStop
  {
    double depth_m;
    double width_m;
  };

  WindowFootprintCollision(const nav2_costmap_2d::Costmap2D & map,
    const std::vector<uint8_t> & cells, const agv_nav_core::avoidance::Footprint & body,
    std::optional<FrontStop> front_stop = std::nullopt)
  : body_(body), front_stop_(front_stop), long_extent_m_(std::max(body.head_m, body.tail_m) + kMarginM),
    half_width_m_(body.half_width_m + kMarginM), radius_m_(std::hypot(long_extent_m_, half_width_m_))
  {
    grid_.width = static_cast<int>(map.getSizeInCellsX());
    grid_.height = static_cast<int>(map.getSizeInCellsY());
    grid_.resolution_m = map.getResolution();
    grid_.cost = cells;
    stride_ = grid_.width + 1;
    prefix_.resize(static_cast<std::size_t>(stride_) * (grid_.height + 1));
    for (int row = 0; row < grid_.height; ++row) {
      uint32_t count = 0;
      for (int col = 0; col < grid_.width; ++col) {
        count += cells[static_cast<std::size_t>(row) * grid_.width + col] >=
          agv_nav_core::avoidance::kCostLethal;
        const auto index = static_cast<std::size_t>(row + 1) * stride_ + col + 1;
        prefix_[index] = prefix_[index - stride_] + count;
      }
    }
  }

  bool blocked(const GridPose & state) const override
  {
    const auto at = inMetres(state);
    return !emptyCover(at, 0.0, 0.0) &&
      grid_.footprintCost(at, body_, kMarginM) >= agv_nav_core::avoidance::kCostLethal;
  }

  bool blocked(const GridPose & start, const GridPose & finish) const override
  {
    using namespace agv_nav_core::avoidance;
    const auto from = inMetres(start), to = inMetres(finish);
    const double turn = agv_nav_core::angleDiff(to.yaw, from.yaw);
    const agv_nav_core::Pose2D midpoint{
      0.5 * (from.x + to.x), 0.5 * (from.y + to.y), from.yaw + 0.5 * turn};
    // 以中点刚体为基准，包住半段平移及最远车角的弦长。无硬格才能跳过细验。
    const double corner_motion_m = 2.0 * radius_m_ * std::sin(0.25 * std::abs(turn));
    std::size_t poses = 128, cells = 131072;
    if (!emptyCover(midpoint, 0.5 * std::abs(to.x - from.x) + corner_motion_m,
        0.5 * std::abs(to.y - from.y) + corner_motion_m) &&
      grid_.checkInterpolatedSweep(from, to, turn, body_, kMarginM, kCostLethal,
      poses, nullptr, &cells) != SweepResult::kClear)
    {
      return true;
    }
    return front_stop_ && frontBlocked(from, to, midpoint.yaw, turn);
  }

  std::size_t frontStopRejections() const {return front_stop_rejections_;}

private:
  static constexpr double kMarginM = agv_nav_core::motion::PathPermit::kPoseMarginM;

  bool frontBlocked(const agv_nav_core::Pose2D & from, const agv_nav_core::Pose2D & to,
    double midpoint_yaw, double turn) const
  {
    const double dx = to.x - from.x, dy = to.y - from.y;
    // 防区跟随切向前进基元。原地转动、倒退和侧移仍按各自的整车检查处理。
    if (dx * std::cos(midpoint_yaw) + dy * std::sin(midpoint_yaw) <= 1e-6) {return false;}
    const auto & zone = *front_stop_;
    const double radius_m = std::hypot(body_.head_m + zone.depth_m, zone.width_m / 2.0);
    const double step_m = std::min(agv_nav_core::motion::PathPermit::kSweepStepM, grid_.resolution_m / 2.0);
    const double intervals = std::max(1.0, std::ceil((std::hypot(dx, dy) + radius_m * std::abs(turn)) / step_m));
    if (!std::isfinite(intervals) || intervals >= 128) {return true;}
    const auto count = static_cast<std::size_t>(intervals);
    std::size_t cells = 131072;
    for (std::size_t i = 0; i <= count; ++i) {
      const double u = static_cast<double>(i) / count;
      if (grid_.frontStopOccupied({from.x + u * dx, from.y + u * dy, from.yaw + u * turn},
          body_.head_m, zone.depth_m, zone.width_m, cells)) {
        ++front_stop_rejections_;
        return true;
      }
      if (cells == 0) {return true;}
    }
    return false;
  }

  agv_nav_core::Pose2D inMetres(const GridPose & p) const
  {
    return {(p.x_cells + 0.5) * grid_.resolution_m, (p.y_cells + 0.5) * grid_.resolution_m, p.yaw_rad};
  }

  bool emptyCover(const agv_nav_core::Pose2D & centre, double extra_x_m, double extra_y_m) const
  {
    const double c = std::abs(std::cos(centre.yaw)), s = std::abs(std::sin(centre.yaw));
    const double ex = c * long_extent_m_ + s * half_width_m_ + extra_x_m;
    const double ey = s * long_extent_m_ + c * half_width_m_ + extra_y_m;
    const double res = grid_.resolution_m;
    const double x0 = (centre.x - ex) / res, y0 = (centre.y - ey) / res;
    const double x1 = (centre.x + ex) / res, y1 = (centre.y + ey) / res;
    if (!(x0 >= 1.0 && y0 >= 1.0 && x1 < grid_.width && y1 < grid_.height)) {return false;}
    // 多查一列/行，避免浮点舍入在正好接触格边时把该格排除在快证之外。
    const int left = static_cast<int>(x0) - 1, right = static_cast<int>(x1) + 1;
    const auto bottom = static_cast<std::size_t>(static_cast<int>(y0) - 1) * stride_;
    const auto top = static_cast<std::size_t>(static_cast<int>(y1) + 1) * stride_;
    return prefix_[top + right] - prefix_[top + left] == prefix_[bottom + right] - prefix_[bottom + left];
  }

  const agv_nav_core::avoidance::Footprint body_;
  const std::optional<FrontStop> front_stop_;
  const double long_extent_m_, half_width_m_, radius_m_;
  agv_nav_core::avoidance::CostGrid grid_;
  int stride_{0};
  std::vector<uint32_t> prefix_;
  mutable std::size_t front_stop_rejections_ = 0; ///< 同步搜索内的诊断计数。
};

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__WINDOW_COLLISION_HPP_
