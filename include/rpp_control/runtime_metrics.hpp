#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <string>
#include <string_view>
#include <vector>

namespace rpp_control
{
// One control worker owns these counters. The executor receives scalar snapshots.
class RuntimeMetrics
{
public:
  using Clock = std::chrono::steady_clock;
  enum class Operation : std::size_t
  {
    Tick, TickInterval, SchedulingDelay, ControlStep, Reference, Compute, Map, Write,
    ControlStepCpu, Count
  };

private:
  static constexpr std::array<std::string_view, 4> counters_{
    "tick_budget_ms", "tick_budget_overruns", "deadline_misses", "fault_ticks"};
  static constexpr std::array<std::string_view, static_cast<std::size_t>(Operation::Count)>
  operations_{"tick", "tick_interval", "scheduling_delay", "control_step",
    "reference", "compute", "map", "write", "control_step_cpu"};
  static constexpr std::array<std::string_view, 4> statistics_{
    "count", "mean_ms", "p99_upper_ms", "max_ms"};

public:
  using Values = std::array<double, counters_.size() + operations_.size() * statistics_.size()>;

  static std::vector<std::string> field_names()
  {
    std::vector<std::string> names(counters_.begin(), counters_.end());
    names.reserve(Values{}.size());
    for (const auto operation : operations_) {
      for (const auto statistic : statistics_) {
        names.push_back(std::string(operation) + "." + std::string(statistic));
      }
    }
    return names;
  }

  void record_tick(
    Clock::time_point deadline, Clock::time_point start, Clock::time_point finish,
    std::chrono::nanoseconds budget, bool fault) noexcept
  {
    record(Operation::Tick, finish - start);
    record(Operation::SchedulingDelay, start - deadline);
    if (previous_tick_ != Clock::time_point{}) {
      record(Operation::TickInterval, start - previous_tick_);
    }
    previous_tick_ = start;
    if (finish - start > budget) {++overruns_;}
    if (finish - deadline > budget) {++deadline_misses_;}
    if (fault) {++fault_ticks_;}
  }

  Values values(std::chrono::nanoseconds budget) const noexcept
  {
    Values output{
      std::chrono::duration<double, std::milli>(budget).count(),
      static_cast<double>(overruns_), static_cast<double>(deadline_misses_),
      static_cast<double>(fault_ticks_)};
    auto next = output.begin() + counters_.size();
    for (const auto & sample : samples_) {
      *next++ = static_cast<double>(sample.count);
      *next++ = sample.count ? sample.total_ns / static_cast<double>(sample.count) * 1e-6 : 0.0;
      *next++ = sample.p99_ns() * 1e-6;
      *next++ = static_cast<double>(sample.max_ns) * 1e-6;
    }
    return output;
  }

  // A null collector skips all clock reads for the numeric stages.
  class StepTimer
  {
public:
    explicit StepTimer(RuntimeMetrics * metrics) noexcept
    : metrics_(metrics), cpu_start_(metrics ? thread_cpu_ns() : -1),
      started_(metrics ? Clock::now() : Clock::time_point{}), stage_(started_)
    {}

    void finish(Operation operation) noexcept
    {
      if (!metrics_) {return;}
      const auto now = Clock::now();
      if (operation == Operation::Write) {
        const auto cpu_end = thread_cpu_ns();
        if (cpu_start_ >= 0 && cpu_end >= cpu_start_) {
          metrics_->samples_[static_cast<std::size_t>(Operation::ControlStepCpu)].add(
            static_cast<std::uint64_t>(cpu_end - cpu_start_));
        }
        metrics_->record(Operation::ControlStep, now - started_);
      }
      metrics_->record(operation, now - stage_);
      stage_ = now;
    }

private:
    RuntimeMetrics * metrics_;
    std::int64_t cpu_start_;
    Clock::time_point started_, stage_;
  };

private:
  static std::int64_t thread_cpu_ns() noexcept
  {
#if defined(CLOCK_THREAD_CPUTIME_ID)
    timespec stamp{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &stamp) == 0) {
      return static_cast<std::int64_t>(stamp.tv_sec) * 1'000'000'000 + stamp.tv_nsec;
    }
#endif
    return -1;
  }

  struct Samples
  {
    // Eight buckets per power of two, plus a separate zero bucket.
    static constexpr int bins_per_exponent = 8;
    static constexpr int maximum_exponent = 64;
    std::array<std::uint64_t, 1 + bins_per_exponent * maximum_exponent> bins{};
    std::uint64_t count = 0, max_ns = 0;
    double total_ns = 0;

    void add(std::uint64_t ns) noexcept
    {
      ++count;
      total_ns += static_cast<double>(ns);
      max_ns = std::max(max_ns, ns);
      if (ns == 0) {
        ++bins[0];
        return;
      }

      int exponent;
      const auto fraction = std::frexp(static_cast<double>(ns), &exponent);
      const auto part = static_cast<int>((fraction - 0.5) * (2 * bins_per_exponent));
      ++bins[1 + (exponent - 1) * bins_per_exponent + part];
    }

    double p99_ns() const noexcept
    {
      const auto rank = count - count / 100;
      if (rank <= bins[0]) {return 0.0;}
      auto cumulative = bins[0];
      for (std::size_t index = 1; index < bins.size(); ++index) {
        cumulative += bins[index];
        if (cumulative >= rank) {
          const auto exponent = static_cast<int>((index - 1) / bins_per_exponent) + 1;
          const auto part = (index - 1) % bins_per_exponent;
          const auto upper = std::ldexp(0.5 + (part + 1) / (2.0 * bins_per_exponent), exponent);
          return std::min(static_cast<double>(max_ns), upper);
        }
      }
      return 0.0;
    }
  };

  void record(Operation operation, Clock::duration elapsed) noexcept
  {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
    samples_[static_cast<std::size_t>(operation)].add(
      static_cast<std::uint64_t>(std::max<std::chrono::nanoseconds::rep>(0, ns)));
  }

  Clock::time_point previous_tick_{};
  std::array<Samples, operations_.size()> samples_{};
  std::uint64_t overruns_ = 0, deadline_misses_ = 0, fault_ticks_ = 0;
};
}  // namespace rpp_control
