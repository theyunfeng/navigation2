// Copyright 2026
// SPDX-License-Identifier: Apache-2.0
#ifndef NAV2_COSTMAP_2D__VERSIONED_KEEPOUT_HPP_
#define NAV2_COSTMAP_2D__VERSIONED_KEEPOUT_HPP_

#include <chrono>
#include <cstdint>

#include "builtin_interfaces/msg/time.hpp"

namespace nav2_costmap_2d
{

// 同机跨进程比较耗时用单调钟；消息 stamp 标识约束版本，可能来自仿真时钟。
inline int64_t constraintSteadyNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// AGV fork：可选的掩码/外廓同步能力；不修改 Humble Layer 的虚表。
class VersionedKeepout
{
public:
  virtual ~VersionedKeepout() = default;
  virtual void enableVersioning() = 0;
  virtual bool versioningEnabled() const = 0;
  // 在 master grid 锁内调用；掩码和外廓必须属于同一版本。
  virtual bool applyMask(const builtin_interfaces::msg::Time & revision) = 0;
  virtual bool maskApplied(const builtin_interfaces::msg::Time & revision) = 0;
};

}  // namespace nav2_costmap_2d

#endif  // NAV2_COSTMAP_2D__VERSIONED_KEEPOUT_HPP_
