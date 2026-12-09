#include <rpp_control/ros/control_script_time.hpp>
#include <rpp_control/runtime_metrics.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <string>

namespace
{
namespace timing = rpp_control::time_helpers;
using namespace std::chrono_literals;

builtin_interfaces::msg::Time stamp(std::int32_t seconds, std::uint32_t nanoseconds = 0)
{
  builtin_interfaces::msg::Time result;
  result.sec = seconds;
  result.nanosec = nanoseconds;
  return result;
}

TEST(NavigationDeadline, timeout_starts_at_the_command_stamp)
{
  const rclcpp::Time received_at(10, 0, RCL_ROS_TIME);
  const auto deadline = timing::navigation_deadline(stamp(9, 750000000), received_at, 500ms);
  ASSERT_TRUE(deadline);
  EXPECT_EQ(*deadline, 10250000000ULL);
  EXPECT_FALSE(timing::deadline_expired(*deadline, 10249999999ULL));
  EXPECT_TRUE(timing::deadline_expired(*deadline, 10250000000ULL));
}

TEST(NavigationDeadline, reception_stamp_gives_a_full_timeout)
{
  const rclcpp::Time received_at(10, 0, RCL_ROS_TIME);
  const auto reception_stamp = static_cast<builtin_interfaces::msg::Time>(received_at);
  const auto deadline = timing::navigation_deadline(reception_stamp, received_at, 500ms);
  ASSERT_TRUE(deadline);
  EXPECT_EQ(*deadline, 10500000000ULL);
}

TEST(NavigationDeadline, expired_commands_are_rejected_at_the_deadline)
{
  const rclcpp::Time received_at(10, 0, RCL_ROS_TIME);
  EXPECT_FALSE(timing::navigation_deadline(stamp(9, 500000000), received_at, 500ms));
  EXPECT_FALSE(timing::navigation_deadline(stamp(9, 499999999), received_at, 500ms));
  EXPECT_TRUE(timing::navigation_deadline(stamp(9, 500000001), received_at, 500ms));
}

TEST(NavigationDeadline, future_and_malformed_stamps_are_rejected)
{
  const rclcpp::Time received_at(10, 0, RCL_ROS_TIME);
  EXPECT_FALSE(timing::navigation_deadline(stamp(10, 1), received_at, 500ms));
  EXPECT_FALSE(timing::navigation_deadline(stamp(-1), received_at, 500ms));
  EXPECT_FALSE(timing::navigation_deadline(stamp(9, 1000000000), received_at, 500ms));
}

TEST(ControlRuntimeMetrics, separates_tick_budget_overruns_from_scheduling_delay)
{
  rpp_control::RuntimeMetrics metrics;
  const auto deadline = rpp_control::RuntimeMetrics::Clock::time_point{} + 1s;
  metrics.record_tick(deadline, deadline + 7ms, deadline + 12ms, 10ms, false);
  metrics.record_tick(deadline + 10ms, deadline + 12ms, deadline + 24ms, 10ms, true);

  const auto names = metrics.field_names();
  const auto values = metrics.values(10ms);
  ASSERT_EQ(names.size(), values.size());
  std::map<std::string, double> fields;
  for (std::size_t index = 0; index < names.size(); ++index) {
    ASSERT_TRUE(fields.emplace(names[index], values[index]).second);
  }
  EXPECT_DOUBLE_EQ(fields.at("tick.count"), 2.0);
  EXPECT_DOUBLE_EQ(fields.at("tick.mean_ms"), 8.5);
  EXPECT_DOUBLE_EQ(fields.at("tick.p99_upper_ms"), 12.0);
  EXPECT_DOUBLE_EQ(fields.at("tick.max_ms"), 12.0);
  EXPECT_DOUBLE_EQ(fields.at("tick_interval.count"), 1.0);
  EXPECT_DOUBLE_EQ(fields.at("tick_budget_overruns"), 1.0);
  EXPECT_DOUBLE_EQ(fields.at("deadline_misses"), 2.0);
  EXPECT_DOUBLE_EQ(fields.at("fault_ticks"), 1.0);
  EXPECT_DOUBLE_EQ(fields.at("control_step.count"), 0.0);
}
}  // namespace
