#pragma once

#include <rpp_cpp/adapter_bases.hpp>
#include <rpp_cpp/plugin.hpp>
#include <rpp_plugin_types/rpp_interfaces/ControlLaw.hpp>
#include <rpp_plugin_types/rpp_interfaces/CostmapReader_Capability.hpp>
#include <rpp_control/auxiliary_state.hpp>
#include <rpp_control/control_plugin_contract.hpp>
#include <rpp_control/numeric_output_pool.hpp>
#include <rpp_control/planar_costmap_collision.hpp>
#include <rpp_control/regulated_pure_pursuit.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>

class RegulatedPurePursuitController2D final : public rpp_interfaces::ControlLaw
{
public:
  using ParameterDescription = rpp::params::ParameterDescription;
  using Result = std::tuple<rpp::ListConst<double>, std::uint8_t>;

  explicit RegulatedPurePursuitController2D(bool validate_compute = true)
  : validate_compute_(validate_compute) {}

  RPP_PARAMETERS(
    ParameterDescription::create<std::string>("resource"),
    ParameterDescription::create<std::string>("frame_id", "map"),
    ParameterDescription::create<std::string>("child_frame_id", "base_link"),
    ParameterDescription::create<std::int64_t>("path_capacity", 256),
    ParameterDescription::create<double>("desired_linear_vel", 1.0, false),
    ParameterDescription::create<double>("lookahead_dist", 1.0, false),
    ParameterDescription::create<double>("min_lookahead_dist", 0.3, false),
    ParameterDescription::create<double>("max_lookahead_dist", 2.0, false),
    ParameterDescription::create<double>("lookahead_time", 1.5, false),
    ParameterDescription::create<bool>("use_velocity_scaled_lookahead_dist", true, false),
    ParameterDescription::create<bool>("use_fixed_curvature_lookahead", false, false),
    ParameterDescription::create<double>("curvature_lookahead_dist", 1.0, false),
    ParameterDescription::create<bool>("interpolate_curvature_after_goal", false, false),
    ParameterDescription::create<double>("regulated_linear_scaling_min_radius", 1.0, false),
    ParameterDescription::create<double>("regulated_linear_scaling_min_speed", 0.1, false),
    ParameterDescription::create<double>("approach_velocity_scaling_dist", 1.0, false),
    ParameterDescription::create<double>("min_approach_linear_velocity", 0.05, false),
    ParameterDescription::create<double>("max_linear_accel", 1.0),
    ParameterDescription::create<double>("max_linear_decel", 1.0),
    ParameterDescription::create<double>("max_angular_vel", 1.0),
    ParameterDescription::create<double>("max_angular_accel", 2.0),
    ParameterDescription::create<double>("max_angular_decel", 2.0),
    ParameterDescription::create<bool>("use_rotate_to_heading", true, false),
    ParameterDescription::create<double>("rotate_to_heading_min_angle", 0.7853981633974483, false),
    ParameterDescription::create<double>("rotate_to_heading_angular_vel", 1.0, false),
    ParameterDescription::create<double>("goal_position_distance", 0.05, false),
    ParameterDescription::create<double>("heading_deadband", 0.05, false),
    // A positive footprint radius in metres enables the planar costmap.
    ParameterDescription::create<double>("collision_footprint_radius", 0.0),
    ParameterDescription::create<double>("collision_check_horizon_sec", 2.0),
    ParameterDescription::create<double>("costmap_max_age_sec", 1.5),
    ParameterDescription::create<std::string>("costmap_frame_id", "")
  )

  rpp::CallbackResult on_configure(const rpp::ComponentContext & context) override
  {
    if (active_) {
      return rpp::CallbackResult::failure("Deactivate pure pursuit before configuring");
    }
    const auto resource = context.get_parameter<std::string>("resource");
    const auto frame = context.get_parameter<std::string>("frame_id");
    const auto child = context.get_parameter<std::string>("child_frame_id");
    const auto capacity = context.get_parameter<std::int64_t>("path_capacity");
    const auto radius = context.get_parameter<double>("collision_footprint_radius");
    const auto horizon = context.get_parameter<double>("collision_check_horizon_sec");
    const auto map_age = context.get_parameter<double>("costmap_max_age_sec");
    auto map_frame = context.get_parameter<std::string>("costmap_frame_id");
    if (resource.empty() || frame.empty() || child.empty() || capacity < 2 ||
      capacity > static_cast<std::int64_t>(rpp_control::PlanarPathLayout::max_capacity))
    {
      return rpp::CallbackResult::failure(
        "Provide nonempty resource/frames and path_capacity in [2,512]");
    }
    if (!std::isfinite(radius) || radius < 0.0 || !std::isfinite(horizon) || horizon <= 0.0 ||
      !std::isfinite(map_age) || map_age <= 0.0)
    {
      return rpp::CallbackResult::failure(
        "Collision radius must be nonnegative and collision horizon and map age must be positive");
    }
    const auto read = [&](const char * name, auto & value) {
        value = context.get_parameter<std::remove_reference_t<decltype(value)>>(name);
      };
    const auto parameters = read_parameters({}, read);
    try {
      parameters.validate();
    } catch (const std::invalid_argument & error) {
      return rpp::CallbackResult::failure(error.what());
    }
    const rpp_control::PlanarPathLayout layout(static_cast<std::size_t>(capacity));
    auto fields = layout.fields(resource, frame, child);
    rpp_interfaces::FieldLayout references(layout.command_fields(resource, frame, child));
    fields.resize(2);
    fields.push_back({resource + ".linearVelocity", rpp_interfaces::contract::COORDINATE_EUCLIDEAN,
        rpp_interfaces::contract::QUANTITY_LINEAR_VELOCITY, 2, child, child, resource});
    fields.push_back({resource + ".angularVelocity", rpp_interfaces::contract::COORDINATE_EUCLIDEAN,
        rpp_interfaces::contract::QUANTITY_ANGULAR_VELOCITY, 1, child, child, resource});
    rpp_interfaces::FieldLayout state(fields);
    fields.erase(fields.begin(), fields.begin() + 2);
    for (auto & field : fields) {
      field.name = rpp_control::command_field_name(std::move(field.name));
    }
    rpp_interfaces::FieldLayout commands(std::move(fields));
    outputs_.prepare(3);
    layout_ = layout;
    state_ = std::move(state);
    references_ = std::move(references);
    commands_ = std::move(commands);
    pursuit_ = rpp_control::RegulatedPurePursuit(parameters);
    collision_radius_ = radius;
    collision_horizon_ = horizon;
    costmap_max_age_ = map_age;
    costmap_frame_ = map_frame.empty() ? frame : std::move(map_frame);
    costmap_.reset();
    reset();
    configured_ = true;
    return {};
  }

  rpp::CallbackResult on_override_parameters(const rpp::params::Parameters & changes) override
  {
    const auto candidate = read_parameters(
      pursuit_.parameters(), [&](const char * name, auto & value) {
        if (changes.contains(name)) {
          value = changes.get<std::remove_reference_t<decltype(value)>>(name);
        }
      });
    try {
      pursuit_ = rpp_control::RegulatedPurePursuit(candidate);
    } catch (const std::invalid_argument & error) {
      return rpp::CallbackResult::failure(error.what());
    }
    return {};
  }

  ControlLawDesc::Const getDesc() override
  {
    if (!configured_) {throw std::logic_error("Configure pure pursuit first");}
    return rpp_control::control_description(state_, references_, commands_,
      collision_radius_ > 0.0 ? rpp_interfaces::contract::COSTMAP_PLANAR :
      rpp_interfaces::contract::COSTMAP_NONE);
  }

  std::uint8_t bindCostmap(std::shared_ptr<rpp_interfaces::CostmapReader> reader) override
  {
    using namespace rpp_interfaces::contract;
    if (!configured_ || active_) {return CODE_NOT_READY;}
    if (collision_radius_ == 0.0) {return CODE_UNSUPPORTED;}
    if (!reader || dynamic_cast<rpp::ClientAdapter *>(reader.get()) ||
      dynamic_cast<rpp_interfaces::hidden::CostmapReader_CapabilityProxy *>(reader.get()) ||
      reader->getDesc().features() != COSTMAP_PLANAR)
    {
      return CODE_INVALID_INPUT;
    }
    costmap_ = std::move(reader);
    return CODE_OK;
  }

  Result compute(
    rpp::ListConst<double> state, rpp::ListConst<double> reference,
    rpp::ListConst<bool> enabled_axes, rpp::ListConst<bool> input_valid,
    rpp::ListConst<double> previous_control, bool previous_control_valid,
    std::uint64_t time_ns, std::uint64_t dt_ns) override
  {
    if (validate_compute_) {
      if (!active_) {return failure(rpp_interfaces::contract::CODE_NOT_READY);}
      if (dt_ns == 0 || state.size() != state_.size() || reference.size() != references_.size() ||
        (!enabled_axes.empty() && enabled_axes.size() != 3) ||
        (!input_valid.empty() && input_valid.size() != reference.size()) ||
        !state_.valid_row(state) || !references_.valid_row(reference) ||
        (previous_control_valid &&
        (previous_control.size() != 3 || !commands_.valid_row(previous_control))))
      {
        return failure(rpp_interfaces::contract::CODE_INVALID_INPUT);
      }
      if (has_time_ && time_ns < last_time_ns_) {
        return failure(rpp_interfaces::contract::CODE_STALE_INPUT);
      }
    }
    const auto buffer = outputs_.acquire();
    if (buffer == rpp_control::NumericOutputPool::unavailable) {
      return failure(rpp_interfaces::contract::CODE_NOT_READY);
    }
    bool available = enabled_axes.empty() || (enabled_axes[0] && enabled_axes[2]);
    for (std::size_t scalar = 0; scalar < input_valid.size(); ++scalar) {
      if (!input_valid[scalar]) {available = false; break;}
    }
    rpp_control::RegulatedPurePursuit::Command result;
    if (available) {
      const double previous_linear = previous_control_valid ? previous_control[0] : state[3];
      const double previous_angular = previous_control_valid ? previous_control[2] : state[5];
      result = pursuit_.compute(state, reference, layout_, previous_linear, previous_angular,
        static_cast<double>(dt_ns) * 1e-9);
      if (!rpp_control::control_success(result.status)) {return failure(result.status);}
      if (!std::isfinite(result.linear) || !std::isfinite(result.angular)) {
        return failure(rpp_interfaces::contract::CODE_INVALID_INPUT);
      }
      if (collision_radius_ > 0.0) {
        const auto status = check_collision(state, result, time_ns);
        if (status == rpp_interfaces::contract::CODE_INFEASIBLE) {
          result = {0.0, 0.0, rpp_interfaces::contract::CODE_LIMITED};
        } else if (status != rpp_interfaces::contract::CODE_OK) {
          return failure(status);
        }
      }
    }
    // Missing references and disabled coupled axes stop immediately, with no ramp tail.
    auto & values = outputs_.values(buffer);
    values[0] = result.linear;
    values[1] = 0.0;
    values[2] = result.angular;
    last_time_ns_ = time_ns;
    has_time_ = true;
    return {outputs_.view(buffer), result.status};
  }

  rpp_control::AuxiliaryState::Snapshot::Const getAuxiliaryState() override
  {return rpp_control::AuxiliaryState{}.snapshot();}

  rpp::CallbackResult on_activate(const std::optional<HandoverState::Const> &) override
  {
    if (!configured_) {return rpp::CallbackResult::failure("Configure pure pursuit first");}
    if (collision_radius_ > 0.0 && !costmap_) {
      return rpp::CallbackResult::failure(
        "Bind a native 2D costmap before activating pure pursuit");
    }
    reset();
    active_ = true;
    return {};
  }
  rpp::CallbackResult on_deactivate() override {active_ = false; reset(); return {};}
  rpp::CallbackResult on_cleanup() override
  {
    active_ = configured_ = false;
    costmap_.reset();
    reset();
    outputs_.clear();
    state_ = {};
    references_ = {};
    commands_ = {};
    return {};
  }
  void reset() override {has_time_ = false;}

private:
  std::uint8_t check_collision(
    const rpp::ListConst<double> & state,
    const rpp_control::RegulatedPurePursuit::Command & command, std::uint64_t time_ns) const
  {
    using namespace rpp_interfaces::contract;
    if (!costmap_) {return CODE_NOT_READY;}
    auto [snapshot, status] = costmap_->getMap();
    if (status != CODE_OK) {return status;}
    if (snapshot.features() != COSTMAP_PLANAR) {return CODE_INVALID_INPUT;}

    // Keep the owning snapshot alive while borrowing the wrapper and its cells.
    const auto grid = snapshot.planar();
    if (grid.frameIdView() != costmap_frame_) {
      return CODE_INVALID_INPUT;
    }
    const auto stamp = grid.timeNs();
    if ((grid.currentKnown() && !grid.current()) || stamp > time_ns ||
      static_cast<double>(time_ns - stamp) * 1e-9 > costmap_max_age_)
    {
      return CODE_STALE_INPUT;
    }
    const rpp_control::PlanarCostmapMotion measured = {
      state[0], state[1], state[2], state[3], state[4], state[5]};
    const auto measured_status = rpp_control::check_costmap_motion(
      grid, measured, collision_radius_, collision_horizon_);
    if (measured_status != CODE_OK) {return measured_status;}
    const rpp_control::PlanarCostmapMotion requested = {
      measured.x, measured.y, measured.yaw, command.linear, 0.0, command.angular};
    return rpp_control::check_costmap_motion(grid, requested, collision_radius_,
      collision_horizon_);
  }

  template<class Read>
  static rpp_control::PurePursuitParameters read_parameters(
    rpp_control::PurePursuitParameters parameters, const Read & read)
  {
    read("desired_linear_vel", parameters.desired_linear_vel);
    read("lookahead_dist", parameters.lookahead_dist);
    read("min_lookahead_dist", parameters.min_lookahead_dist);
    read("max_lookahead_dist", parameters.max_lookahead_dist);
    read("lookahead_time", parameters.lookahead_time);
    read("use_velocity_scaled_lookahead_dist", parameters.use_velocity_scaled_lookahead_dist);
    read("use_fixed_curvature_lookahead", parameters.use_fixed_curvature_lookahead);
    read("curvature_lookahead_dist", parameters.curvature_lookahead_dist);
    read("interpolate_curvature_after_goal", parameters.interpolate_curvature_after_goal);
    read("regulated_linear_scaling_min_radius", parameters.regulated_linear_scaling_min_radius);
    read("regulated_linear_scaling_min_speed", parameters.regulated_linear_scaling_min_speed);
    read("approach_velocity_scaling_dist", parameters.approach_velocity_scaling_dist);
    read("min_approach_linear_velocity", parameters.min_approach_linear_velocity);
    read("max_linear_accel", parameters.max_linear_accel);
    read("max_linear_decel", parameters.max_linear_decel);
    read("max_angular_vel", parameters.max_angular_vel);
    read("max_angular_accel", parameters.max_angular_accel);
    read("max_angular_decel", parameters.max_angular_decel);
    read("use_rotate_to_heading", parameters.use_rotate_to_heading);
    read("rotate_to_heading_min_angle", parameters.rotate_to_heading_min_angle);
    read("rotate_to_heading_angular_vel", parameters.rotate_to_heading_angular_vel);
    read("goal_position_distance", parameters.goal_position_distance);
    read("heading_deadband", parameters.heading_deadband);
    return parameters;
  }

  Result failure(std::uint8_t status) const {return {outputs_.empty(), status};}

  const bool validate_compute_;
  rpp_control::PlanarPathLayout layout_{256};
  rpp_control::RegulatedPurePursuit pursuit_;
  rpp_interfaces::FieldLayout state_, references_, commands_;
  rpp_control::NumericOutputPool outputs_;
  std::shared_ptr<rpp_interfaces::CostmapReader> costmap_;
  std::string costmap_frame_;
  double collision_radius_ = 0.0, collision_horizon_ = 2.0, costmap_max_age_ = 1.5;
  std::uint64_t last_time_ns_ = 0;
  bool configured_ = false, active_ = false, has_time_ = false;
};
