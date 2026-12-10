#pragma once

#include <capnp_gen/rpp_interfaces/common/constants.capnp.h>
#include <rpp_schema/rpp_interfaces/Costmap2D.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rpp_control
{

struct PlanarCostmapMotion
{
  double x, y, yaw;
  double forward, lateral, yaw_rate;
};

inline std::uint8_t check_costmap_motion(
  const rpp_schema::rpp_interfaces::Costmap2D::Const & grid, const PlanarCostmapMotion & motion,
  double radius_m, double horizon_sec)
{
  using namespace schema::rpp_interfaces;
  constexpr std::size_t max_steps = 256;
  std::size_t remaining_cells = 65536;
  const auto width = grid.width();
  const auto height = grid.height();
  const auto cells = grid.cells();
  const double resolution = grid.resolutionM();
  const double origin_x = grid.originX();
  const double origin_y = grid.originY();
  if (!std::isfinite(resolution) || resolution <= 0.0 || !std::isfinite(origin_x) ||
    !std::isfinite(origin_y) || width == 0 || height == 0 ||
    static_cast<std::uint64_t>(width) * height != cells.size())
  {
    return CODE_INVALID_INPUT;
  }
  const double travel = std::hypot(motion.forward, motion.lateral) * horizon_sec;
  const double steps_needed = std::ceil(travel / resolution);
  if (!std::isfinite(steps_needed) || steps_needed > max_steps) {return CODE_BUDGET_EXCEEDED;}
  const auto steps = static_cast<std::size_t>(std::max(steps_needed, 1.0));
  // Every point between sample centers is within half a step of a checked disk.
  const double radius = (radius_m + 0.5 * travel / steps) / resolution;
  const double radius_squared = radius * radius;
  for (std::size_t step = 0; step <= steps; ++step) {
    const double time = horizon_sec * step / steps;
    const double half_turn = 0.5 * motion.yaw_rate * time;
    const double scale = time * (std::abs(half_turn) < 1e-8 ? 1.0 :
      std::sin(half_turn) / half_turn);
    const double heading = motion.yaw + half_turn;
    const double cosine = std::cos(heading);
    const double sine = std::sin(heading);
    const double x = (motion.x - origin_x +
      scale * (motion.forward * cosine - motion.lateral * sine)) / resolution;
    const double y = (motion.y - origin_y +
      scale * (motion.forward * sine + motion.lateral * cosine)) / resolution;
    if (!std::isfinite(x) || !std::isfinite(y) || x - radius < 0 || y - radius < 0 ||
      x + radius >= width || y + radius >= height)
    {
      return CODE_INFEASIBLE;
    }

    const auto min_x = static_cast<std::uint32_t>(std::max(0.0, std::ceil(x - radius) - 1.0));
    const auto max_x = static_cast<std::uint32_t>(std::floor(x + radius));
    const auto min_y = static_cast<std::uint32_t>(std::max(0.0, std::ceil(y - radius) - 1.0));
    const auto max_y = static_cast<std::uint32_t>(std::floor(y + radius));
    const auto area = static_cast<std::uint64_t>(max_x - min_x + 1) * (max_y - min_y + 1);
    if (area > remaining_cells) {return CODE_BUDGET_EXCEEDED;}
    remaining_cells -= area;
    for (auto row = min_y; row <= max_y; ++row) {
      for (auto column = min_x; column <= max_x; ++column) {
        const auto index = static_cast<std::size_t>(row) * width + column;
        // Check the disk against lethal and unknown cells. The disk itself
        // accounts for the footprint, so inflated costs do not expand it again.
        if (cells[index] < 254) {continue;}
        const double dx = x - std::clamp(x, static_cast<double>(column), column + 1.0);
        const double dy = y - std::clamp(y, static_cast<double>(row), row + 1.0);
        if (dx * dx + dy * dy <= radius_squared) {return CODE_INFEASIBLE;}
      }
    }
  }
  return CODE_OK;
}

}  // namespace rpp_control
