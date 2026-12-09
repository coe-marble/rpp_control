#pragma once

#include <rpp_interfaces/signal_router.hpp>

#include <cstddef>
#include <initializer_list>
#include <stdexcept>
#include <vector>

namespace rpp_control::detail
{
// Binding may allocate; gather() only copies the prepared scalar routes.
class SignalSinkInput
{
  struct ValueRoute
  {
    rpp_interfaces::SignalRouter::SignalId signal;
    std::size_t index;
  };
  std::vector<ValueRoute> route_;
  rpp::List<double> values_;

public:
  void prepare(
    const rpp_interfaces::SignalRouter & router,
    std::initializer_list<rpp_interfaces::SignalRouter::SignalId> sources,
    const rpp_interfaces::FieldLayout & requested)
  {
    if (requested.size() == 0) {throw std::invalid_argument("A signal sink needs input fields");}
    route_.clear();
    route_.reserve(requested.size());
    values_.resize(requested.size());
    for (std::size_t field = 0; field < requested.fields().size(); ++field) {
      const auto & input = requested.fields()[field];
      bool found = false;
      for (const auto signal : sources) {
        const auto & available = router.layout(signal);
        const auto source = rpp_interfaces::find_field(available, input.name);
        if (!source) {continue;}
        if (found) {
          throw std::invalid_argument("Ambiguous signal sink field '" + input.name + "'");
        }
        if (!rpp_interfaces::same_field(available, *source, requested, field)) {
          throw std::invalid_argument("Incompatible signal sink field '" + input.name + "'");
        }
        const auto & range = available.ranges()[*source];
        for (std::size_t scalar = 0; scalar < range.size; ++scalar) {
          route_.push_back({signal, range.offset + scalar});
        }
        found = true;
      }
      if (!found) {throw std::invalid_argument("Missing signal sink field '" + input.name + "'");}
    }
  }

  template<class Visitor>
  void visit_routes(Visitor && visitor) const
  {
    for (std::size_t index = 0; index < route_.size(); ++index) {
      visitor(index, route_[index].signal, route_[index].index);
    }
  }

  rpp::ListConst<double> gather(const rpp_interfaces::SignalRouter & router)
  {
    for (std::size_t index = 0; index < route_.size(); ++index) {
      const auto & source = route_[index];
      values_[index] = router.signal_values(source.signal)[source.index];
    }
    return values_;
  }
};
}  // namespace rpp_control::detail
