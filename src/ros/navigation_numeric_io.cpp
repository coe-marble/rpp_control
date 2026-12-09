#include <rpp_control/ros/control_script_node.hpp>
#include <rpp_control/ros/navigation_interface.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace rpp_control
{
namespace
{
using Field = rpp_ros_interfaces::msg::NumericField;

Field numeric_field(
  const std::string & resource, const std::string & name, std::uint8_t quantity,
  std::uint32_t width, const std::string & frame, const std::string & body_frame,
  std::uint8_t kind = Field::COORDINATE_EUCLIDEAN)
{
  Field field;
  field.name = name;
  field.resource = resource;
  field.quantity = quantity;
  field.width = width;
  field.frame_id = frame;
  field.child_frame_id = body_frame;
  field.coordinate_kind = kind;
  return field;
}
}  // namespace

NavigationInterface::~NavigationInterface()
{
  actuator_watchdog_.request_stop();
  if (actuator_output_) {actuator_output_->stop();}
  if (actuator_shutdown_) {
    node_.get_node_base_interface()->get_context()->remove_pre_shutdown_callback(
        *actuator_shutdown_);
  }
}

bool NavigationInterface::ActuatorOutput::fresh(std::optional<std::uint64_t> stamp) const
{
  const auto now = time_helpers::timestamp_ns(clock->now());
  return stamp && now && *stamp <= *now && *now - *stamp < time_helpers::nanoseconds(timeout);
}

void NavigationInterface::ActuatorOutput::publish(
  const ActuatorArray & command, std::optional<std::uint64_t> stamp)
{
  std::lock_guard<std::mutex> lock(mutex);
  if (stopped) {return;}
  if (!fresh(stamp) || (last_stamp && *stamp < *last_stamp)) {
    last_stamp.reset();
    publisher->publish(zero);
    return;
  }
  publisher->publish(command);
  last_stamp = stamp;
}

void NavigationInterface::ActuatorOutput::check_timeout()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (!stopped && !fresh(last_stamp)) {
    last_stamp.reset();
    publisher->publish(zero);
  }
}

void NavigationInterface::ActuatorOutput::stop() noexcept
{
  std::lock_guard<std::mutex> lock(mutex);
  if (stopped) {return;}
  stopped = true;
  try {
    publisher->publish(zero);
  } catch (const std::exception & error) {
    RCLCPP_WARN(rclcpp::get_logger("navigation_numeric_io"),
      "Could not publish zero actuator command during shutdown: %s", error.what());
  }
}

void NavigationInterface::configure_numeric_io()
{
  using node_helpers::declare_startup_parameter;
  const auto odometry_topic = declare_startup_parameter<std::string>(
    node_, "navigation_io.odometry_topic", "", "Planar odometry input. Empty disables it.");
  const auto actuator_topic = declare_startup_parameter<std::string>(
    node_, "navigation_io.actuator_topic", "",
      "Normalized actuator array output. Empty disables it.");
  if (odometry_topic.empty() && actuator_topic.empty()) {return;}

  const auto layout_world = declare_startup_parameter<std::string>(
    node_, "navigation_io.layout_world_frame", "map", "World frame in the RPP layout.");
  const auto layout_body = declare_startup_parameter<std::string>(
    node_, "navigation_io.layout_body_frame", "base_link", "Body frame in the RPP layout.");
  if (layout_world.empty() || layout_body.empty()) {
    throw std::invalid_argument("Navigation I/O layout frames must be nonempty.");
  }
  if (!odometry_topic.empty()) {
    const auto resource = declare_startup_parameter<std::string>(
      node_, "navigation_io.state_resource", "base", "RPP resource receiving planar odometry.");
    if (resource.empty()) {throw std::invalid_argument("Navigation I/O state resource is empty.");}
    world_frame_ = frame_prefix_ + layout_world;
    body_frame_ = frame_prefix_ + layout_body;
    odometry_fields_ = {
      numeric_field(resource, resource + ".position", Field::QUANTITY_LINEAR_POSITION,
        2, layout_world, layout_body),
      numeric_field(resource, resource + ".orientation", Field::QUANTITY_ANGULAR_POSITION,
        1, layout_world, layout_body, Field::COORDINATE_CONTINUOUS_ANGLE),
      numeric_field(resource, resource + ".linearVelocity", Field::QUANTITY_LINEAR_VELOCITY,
        2, layout_body, layout_body),
      numeric_field(resource, resource + ".angularVelocity", Field::QUANTITY_ANGULAR_VELOCITY,
        1, layout_body, layout_body),
    };
    odometry_subscription_ = node_.create_subscription<Odometry>(
      odometry_topic, rclcpp::SensorDataQoS(),
      [this](const Odometry & odometry) {receive_odometry(odometry);});
  }
  if (actuator_topic.empty()) {return;}

  const auto fields = declare_startup_parameter<std::vector<std::string>>(
    node_, "navigation_io.actuator_fields", {}, "RPP field names in actuator array order.");
  actuator_limits_ = declare_startup_parameter<std::vector<double>>(
    node_, "navigation_io.actuator_limits", {}, "Normalized absolute limit for each field.");
  const auto timeout = node_helpers::declare_duration(node_, "navigation_io.actuator_timeout_sec",
      0.25);
  const std::set<std::string> unique_fields(fields.begin(), fields.end());
  if (fields.empty() || fields.size() != unique_fields.size() ||
    fields.size() != actuator_limits_.size() ||
    !std::all_of(actuator_limits_.begin(), actuator_limits_.end(),
    [](double limit) {return limit > 0.0 && limit <= 1.0;}))
  {
    throw std::invalid_argument(
        "Navigation I/O requires unique actuator fields and one limit in (0, 1] per field.");
  }
  for (const auto & name : fields) {
    const auto delimiter = name.find('.');
    if (delimiter == 0 || delimiter == std::string::npos || delimiter + 1 == name.size()) {
      throw std::invalid_argument("Actuator fields must be qualified by their RPP resource.");
    }
    actuator_fields_.push_back(numeric_field(name.substr(0, delimiter), name,
      Field::QUANTITY_NORMALIZED, 1, layout_body, layout_body));
  }

  actuator_output_ = std::make_shared<ActuatorOutput>();
  actuator_output_->publisher = node_.create_publisher<ActuatorArray>(actuator_topic, 1);
  actuator_output_->clock = node_.get_clock();
  actuator_output_->timeout = timeout;
  actuator_output_->zero.data.resize(fields.size(), 0.0);
  // A signal-triggered ROS shutdown runs on a separate thread. Serialize the final
  // zero with normal publication and reject further actuator commands.
  actuator_shutdown_ = node_.get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [output = std::weak_ptr<ActuatorOutput>(actuator_output_)] {
      if (const auto live = output.lock()) {live->stop();}
    });
  // The watchdog must still publish zero if a controller callback blocks the executor.
  actuator_watchdog_ = std::jthread([output = actuator_output_](std::stop_token stop) {
        while (!stop.stop_requested()) {
          try {
            output->check_timeout();
          } catch (const std::exception & error) {
            RCLCPP_ERROR(rclcpp::get_logger("navigation_numeric_io"),
            "Actuator watchdog stopped: %s", error.what());
            output->stop();
            return;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });
}

std::optional<NavigationInterface::NumericBinding> NavigationInterface::bind_numeric_interface(
  const ScriptGraph & layout, const char * role,
  const std::vector<Field> & expected_fields)
{
  std::optional<NumericBinding> match;
  for (const auto & interface : layout.ports) {
    if (interface.role != role ||
      interface.layout.fields.size() != expected_fields.size())
    {
      continue;
    }
    NumericBinding binding{interface.name, {}};
    bool valid = true;
    for (const auto & expected : expected_fields) {
      const auto * field = find_field(interface.layout, expected.name);
      if (!field || !same_field(*field, expected) ||
        field->offset > interface.layout.value_count ||
        field->width > interface.layout.value_count - field->offset)
      {
        valid = false;
        break;
      }
      for (std::size_t axis = 0; axis < field->width; ++axis) {
        binding.indices.push_back(field->offset + axis);
      }
    }
    if (!valid || binding.indices.size() != interface.layout.value_count) {continue;}
    const std::set<std::size_t> indices(binding.indices.begin(), binding.indices.end());
    if (indices.size() != binding.indices.size()) {continue;}
    if (match) {return std::nullopt;}
    match = std::move(binding);
  }
  return match;
}

void NavigationInterface::bind_numeric_io(const ScriptGraph & layout)
{
  if (!odometry_fields_.empty()) {
    odometry_binding_ = bind_numeric_interface(layout, "state", odometry_fields_);
    if (!odometry_binding_) {
      RCLCPP_WARN(node_.get_logger(),
          "Expected one compatible planar odometry input in the RPP layout.");
    }
  }
  if (!actuator_fields_.empty()) {
    auto binding = bind_numeric_interface(layout, "command", actuator_fields_);
    if (!binding || binding != actuator_binding_) {publish_zero();}
    actuator_binding_ = std::move(binding);
    if (!actuator_binding_) {
      RCLCPP_WARN(node_.get_logger(), "Expected one compatible actuator output in the RPP layout.");
    }
  }
}

void NavigationInterface::receive_odometry(const Odometry & odometry)
{
  if (!odometry_binding_ ||
    !navigation_frames_match(odometry.header.frame_id, world_frame_) ||
    !navigation_frames_match(odometry.child_frame_id, body_frame_))
  {
    return;
  }
  const auto & pose = odometry.pose.pose;
  const auto & twist = odometry.twist.twist;
  const auto & orientation = pose.orientation;
  const double norm = orientation.x * orientation.x + orientation.y * orientation.y +
    orientation.z * orientation.z + orientation.w * orientation.w;
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {return;}
  const double yaw = std::atan2(
    2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
    norm - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
  const std::array values{pose.position.x, pose.position.y, yaw,
    twist.linear.x, twist.linear.y, twist.angular.z};
  if (!std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);})) {
    return;
  }
  auto sample = std::make_shared<Sample>();
  sample->stamp = odometry.header.stamp;
  sample->interface_name = odometry_binding_->name;
  sample->values.resize(values.size());
  for (std::size_t axis = 0; axis < values.size(); ++axis) {
    sample->values[odometry_binding_->indices[axis]] = values[axis];
  }
  node_.receive_sample(std::move(sample));
}

void NavigationInterface::publish_command(const Sample & sample)
{
  if (!actuator_binding_ || sample.interface_name != actuator_binding_->name) {return;}
  const auto stamp = time_helpers::valid_stamp(sample.stamp) ?
    std::make_optional(time_helpers::stamp_ns(sample)) : std::nullopt;
  if (sample.values.size() != actuator_binding_->indices.size() ||
    !std::all_of(sample.values.begin(), sample.values.end(),
    [](double value) {return std::isfinite(value);}))
  {
    publish_zero();
    return;
  }
  ActuatorArray command;
  for (std::size_t axis = 0; axis < actuator_limits_.size(); ++axis) {
    const auto limit = actuator_limits_[axis];
    command.data.push_back(std::clamp(sample.values[actuator_binding_->indices[axis]], -limit,
        limit));
  }
  actuator_output_->publish(command, stamp);
}

void NavigationInterface::publish_zero()
{
  actuator_output_->publish(actuator_output_->zero, std::nullopt);
}
}  // namespace rpp_control
