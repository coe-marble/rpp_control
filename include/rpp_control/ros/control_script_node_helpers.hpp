#pragma once

#include <rpp_control/ros/control_script_time.hpp>

#include <rpp_ros_interfaces/msg/control_status.hpp>
#include <rpp_ros2/script_graph.hpp>
#include <rpp_ros_interfaces/msg/script_graph.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/node.hpp>
#include <rpp_control/auxiliary_state.hpp>
#include <rpp_control/cascade_control_law.hpp>
#include <rpp_control/control_script.hpp>
#include <rpp_interfaces/field_routing.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// ROS parameter declarations, message and handover conversion, resource mapping,
// and component status snapshots.
namespace rpp_control::node_helpers
{
using Status = rpp_ros_interfaces::msg::ControlStatus;
using ScriptGraph = rpp_ros_interfaces::msg::ScriptGraph;
using GraphWriter = rpp_ros2::ScriptGraphWriter<ScriptGraph>;
using NumericPort = GraphWriter::Port;
using ControlScript = BasicControlScript<true>;
namespace contract = rpp_interfaces::contract;

template<class Value>
Value declare_startup_parameter(
  rclcpp::Node & node, const std::string & name,
  const Value & default_value, const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  // These values size buffers or set worker timing and are applied only at startup.
  descriptor.read_only = true;
  return node.declare_parameter<Value>(name, default_value, descriptor);
}

inline time_helpers::Duration declare_duration(
  rclcpp::Node & node, const std::string & name, double default_seconds)
{
  return time_helpers::duration_from_seconds(name,
    declare_startup_parameter<double>(
      node, name, default_seconds, "Positive duration in seconds."));
}

inline void add_controller_ports(
  GraphWriter & graph, const std::string & id,
  const rpp_interfaces::ControlLawLayout & layout)
{
  graph.port(id, "state", "state", NumericPort::DIRECTION_INPUT, layout.state()).role = "state";
  graph.port(id, "control", "control", NumericPort::DIRECTION_OUTPUT,
      layout.control()).role = "control";
  auto & reference = graph.port(id, "reference", "reference",
    NumericPort::DIRECTION_INPUT, layout.reference());
  reference.role = "reference";
  reference.horizon_length = layout.horizon().horizon_length();
  if (reference.horizon_length != 0) {
    for (std::size_t scalar = 0; scalar < layout.reference().size(); ++scalar) {
      for (std::size_t sample = 0; sample < layout.horizon().sample_count(); ++sample) {
        reference.horizon_offsets_ns.push_back(layout.horizon().offset(scalar, sample));
      }
    }
  }
}

inline void add_costmap_port(
  GraphWriter & graph, const std::string & owner, std::uint8_t direction,
  std::uint8_t feature)
{
  const auto variant = feature == contract::COSTMAP_PLANAR ? "2D" :
    feature == contract::COSTMAP_SPATIAL ? "3D" : "";
  graph.capability_port(owner, "costmap", "Costmap", direction,
      "rpp_interfaces::CostmapReader", variant).role = "costmap";
}

inline void add_component_ports(
  GraphWriter & graph, const rpp::SubcomponentContext & component,
  const rpp_ros_interfaces::msg::ScriptComponent & entry)
{
  const auto state = component.get_state();
  if (state != rpp::LifecycleState::INACTIVE && state != rpp::LifecycleState::ACTIVE) {return;}
  const auto & type = component.get_plugin_type();
  if (type == "rpp_interfaces::CostmapReader") {
    const auto reader = component.get_instance<rpp_interfaces::CostmapReader>();
    add_costmap_port(graph, entry.id, NumericPort::DIRECTION_OUTPUT, reader->getDesc().features());
  } else if (type == "rpp_interfaces::ControlLaw") {
    const auto description = component.get_instance<rpp_interfaces::ControlLaw>()->getDesc();
    // The script's accepted routes supply the root controllers' numeric ports.
    if (!entry.parent_id.empty()) {
      add_controller_ports(graph, entry.id,
          rpp_interfaces::ControlLawLayout(description.as_struct()));
    }
    const auto feature = description.features().costmap();
    if (feature != contract::COSTMAP_NONE) {
      add_costmap_port(graph, entry.id, NumericPort::DIRECTION_INPUT, feature);
    }
  }
}

struct NumericInterfaceRoute
{
  std::string name;
  rpp_interfaces::FieldLayout fields;
  std::vector<std::size_t> indices;
};

inline std::vector<NumericInterfaceRoute> prepare_resource_interfaces(
  const rpp_interfaces::FieldLayout & full_layout,
  std::map<std::string, rpp_interfaces::FieldLayout> & definitions)
{
  std::map<std::string, std::vector<rpp_interfaces::Field>> resources;
  for (const auto & field : full_layout.fields()) {
    // Hardware-facing streams follow physical resources, independently of which
    // controller interfaces and allocators contribute their values.
    const auto & name = field.resource.empty() ? field.name : field.resource;
    resources[name].push_back(field);
  }
  std::vector<NumericInterfaceRoute> routes;
  for (auto & [name, fields] : resources) {
    rpp_interfaces::FieldLayout available(std::move(fields));
    auto previous = definitions.find(name);
    if (previous == definitions.end()) {
      previous = definitions.emplace(name, available).first;
    } else if (available.size() != previous->second.size() ||
      !rpp_interfaces::validate_required_fields(available, previous->second))
    {
      throw std::invalid_argument("Cannot redefine numeric interface '" + name + "'");
    }
    // Preserve the published order when the script's internal field order changes.
    routes.push_back(
      {name, previous->second, rpp_interfaces::field_route(full_layout, previous->second)});
  }
  return routes;
}

inline void add_script_graph_routes(
  GraphWriter & graph, const ControlScript & script,
  const rpp::ComponentContext & context,
  const std::vector<NumericInterfaceRoute> & state_routes,
  const std::vector<NumericInterfaceRoute> & command_routes,
  const std::map<std::string, std::vector<std::size_t>> & goal_routes)
{
  constexpr auto input = NumericPort::DIRECTION_INPUT;
  constexpr auto output = NumericPort::DIRECTION_OUTPUT;
  constexpr auto missing = std::numeric_limits<std::size_t>::max();

  script.visit_prepared_routes([&](const auto & provider, const auto & generators,
    const auto & controllers, const auto & allocators, const auto & sinks, const auto & router,
    auto state_signal, auto command_signal, auto actuator_signal) {
      const auto provider_id = rpp_ros2::layout_component_id("state_provider", provider);
      const auto state_id = GraphWriter::id(provider_id, "state_out");
      if (!provider.empty()) {
        const auto & fields = script.state_layout();
        graph.port(provider_id, "state_in", "state", input, fields).role = "state";
        graph.port(provider_id, "state_out", "state", output, fields).role = "state";
        const auto indices = rpp_interfaces::field_route(fields, fields);
        for (const auto & route : state_routes) {
          graph.bind_shared(GraphWriter::id("", "state/" + route.name), route.indices,
            GraphWriter::id(provider_id, "state_in"), indices);
        }
      }
      const auto bind_state = [&](const std::string & target, const auto & consumer) {
        if (provider.empty() || consumer.state_route == missing) {return;}
        graph.bind(state_id, GraphWriter::id(target, "state"), {},
          router.indices(consumer.state_route));
      };

      for (const auto & generator : generators) {
        const auto id = rpp_ros2::layout_component_id("reference", generator.name);
        graph.port(id, "state", "state", input, generator.state).role = "state";
        auto & reference = graph.port(id, "reference", "reference", output, generator.outputs);
        reference.role = "reference";
        reference.horizon_length = generator.horizon.horizon_length();
        if (reference.horizon_length) {
          for (std::size_t scalar = 0; scalar < generator.outputs.size(); ++scalar) {
            for (std::size_t sample = 0; sample < generator.horizon.sample_count(); ++sample) {
              reference.horizon_offsets_ns.push_back(generator.horizon.offset(scalar, sample));
            }
          }
        }
        bind_state(id, generator);
        const auto goal = goal_routes.find(generator.name);
        if (goal != goal_routes.end()) {
          // goal_routes gives the destination scalar for each published input scalar.
          const auto & indices = goal->second;
          GraphWriter::Indices direct(generator.targets.size(), missing);
          for (std::size_t scalar = 0; scalar < indices.size(); ++scalar) {
            direct[indices[scalar]] = scalar;
          }
          // The component port is defined in the target layout, which may have a different order.
          const auto target = GraphWriter::id(id, "goal");
          graph.bind(GraphWriter::id("", "goal/" + generator.name), target, {}, direct);
        }
      }
      for (const auto & controller : controllers) {
        const auto id = rpp_ros2::layout_component_id("controller", controller.name);
        bind_state(id, controller);
        const auto samples = controller.layout.horizon().sample_count();
        for (std::size_t source = 0; source < generators.size(); ++source) {
          const auto & generator = generators[source];
          GraphWriter::Indices direct(controller.layout.reference().size(), missing);
          bool connected = false;
          for (std::size_t scalar = 0; scalar < direct.size(); ++scalar) {
            const auto & route = controller.reference_route[scalar * samples];
            if (route.generator == source) {
              direct[scalar] = route.value / generator.horizon.sample_count();
              connected = true;
            }
          }
          if (connected) {
            graph.bind(GraphWriter::id(rpp_ros2::layout_component_id("reference", generator.name),
              "reference"), GraphWriter::id(id, "reference"), {}, direct);
          }
        }
      }
      for (const auto & allocator : allocators) {
        const auto id = rpp_ros2::layout_component_id("allocator", allocator.name);
        graph.port(id, "state", "state", input, allocator.state).role = "state";
        graph.port(id, "control", "control", input, allocator.inputs).role = "control";
        graph.port(id, "command", "command", output, allocator.outputs).role = "command";
        bind_state(id, allocator);
        if (allocator.input_route == missing || allocator.output_route == missing) {continue;}
        for (const auto controller_index : allocator.command_sources) {
          const auto & controller = controllers[controller_index];
          if (controller.output_route == missing) {continue;}
          graph.bind_shared(GraphWriter::id(rpp_ros2::layout_component_id("controller",
            controller.name),
            "control"), router.indices(controller.output_route),
            GraphWriter::id(id, "control"), router.indices(allocator.input_route));
        }
        for (const auto & route : command_routes) {
          graph.bind_shared(GraphWriter::id(id, "command"), router.indices(allocator.output_route),
            GraphWriter::id("", "command/" + route.name), route.indices);
        }
      }
      for (const auto & sink : sinks) {
        const auto id = rpp_ros2::layout_component_id("signal_sink", sink.name);
        const auto plugin = context.get_subcomponent_context("signal_sink", sink.name)
        .template get_instance<rpp_interfaces::SignalSink>();
        const rpp_interfaces::FieldLayout fields(plugin->getDesc().as_struct().fields);
        const auto target = graph.port(id, "input", "input", input, fields).id;
        GraphWriter::Indices state(fields.size(), missing), control(fields.size(), missing),
        actuator(fields.size(), missing);
        sink.input.visit_routes([&](auto destination, auto signal, auto source) {
          if (signal == state_signal) {state[destination] = source;}
          if (signal == command_signal) {control[destination] = source;}
          if (signal == actuator_signal) {actuator[destination] = source;}
          });
        if (!provider.empty()) {
          graph.bind_shared(state_id, rpp_interfaces::field_route(script.state_layout(),
            script.state_layout()), target, state);
        }
        for (const auto & controller : controllers) {
          if (controller.output_route != missing) {
            graph.bind_shared(GraphWriter::id(rpp_ros2::layout_component_id("controller",
              controller.name), "control"), router.indices(controller.output_route), target,
              control);
          }
        }
        for (const auto & allocator : allocators) {
          if (allocator.output_route != missing) {
            graph.bind_shared(GraphWriter::id(rpp_ros2::layout_component_id("allocator",
              allocator.name), "command"), router.indices(allocator.output_route), target,
              actuator);
          }
        }
      }
    });
  std::set<std::string> costmap_connected;
  const auto bind_costmap = [&](const std::string & provider, const std::string & consumer,
    const std::string & scope = "") {
      const auto from = GraphWriter::id(provider, "costmap");
      const auto to = GraphWriter::id(consumer, "costmap");
      if (graph.has_port(from) && graph.has_port(to)) {
        graph.bind(from, to, scope);
        costmap_connected.insert(consumer);
      }
    };
  script.visit_costmap_bindings([&](const auto & provider, const auto & consumer) {
      bind_costmap(rpp_ros2::layout_component_id(provider.slot, provider.name),
        rpp_ros2::layout_component_id(consumer.slot, consumer.name));
    });

  const auto inspect_tree = [&](auto && inspect, const rpp::SubcomponentContext & child,
    const std::string & owner) -> void
    {
      const auto state = child.get_state();
      if (child.get_plugin_type() == "rpp_interfaces::ControlLaw" &&
        (state == rpp::LifecycleState::INACTIVE || state == rpp::LifecycleState::ACTIVE))
      {
        const auto plugin = child.get_instance<rpp_interfaces::ControlLaw>();
        if (const auto cascade = std::dynamic_pointer_cast<CascadeRouteInspection>(plugin)) {
          cascade->visit_cascade_routes([&](const auto & from, const auto & to,
            const auto & fields) {
              const auto port_id = [&](const auto & endpoint) {
                return GraphWriter::id(endpoint.first.empty() ? owner : owner + "/" +
                endpoint.first,
                    endpoint.second);
              };
              if (graph.has_port(port_id(from)) && graph.has_port(port_id(to))) {
                graph.bind(port_id(from), port_id(to), owner, fields);
              }
            });
          if (costmap_connected.count(owner)) {
            cascade->visit_costmap_consumers([&](const auto & slot, const auto & name) {
                bind_costmap(owner, rpp_ros2::layout_component_id(slot, name, owner), owner);
              });
          }
        }
      }
      for (const auto & [slot, component] : child.get_subcomponents()) {
        inspect(inspect, *component,
          rpp_ros2::layout_component_id(slot, component->get_name(), owner));
      }
    };
  for (const auto & child : context.enumerate_subcomponent_contexts("controller")) {
    inspect_tree(inspect_tree, *child,
        rpp_ros2::layout_component_id("controller", child->get_name()));
  }
  for (const auto & child : context.enumerate_subcomponent_contexts("mission_monitor")) {
    const auto state = child->get_state();
    if (state != rpp::LifecycleState::INACTIVE && state != rpp::LifecycleState::ACTIVE) {continue;}
    const auto desc = child->get_instance<rpp_interfaces::MissionMonitor>()->getDesc().as_struct();
    const auto owner = rpp_ros2::layout_component_id("mission_monitor", child->get_name());
    if (!desc.state.fields.empty()) {
      graph.port(owner, "state", "state", input, rpp_interfaces::FieldLayout(desc.state.fields));
    }
    if (!desc.reference.fields.empty()) {
      graph.port(owner, "reference", "reference", input,
          rpp_interfaces::FieldLayout(desc.reference.fields));
    }
    if (!desc.goal.fields.empty()) {
      graph.port(owner, "goal", "goal", input, rpp_interfaces::FieldLayout(desc.goal.fields));
    }
  }
}

inline Status make_status(
  std::uint8_t state, std::uint8_t failed_stage = Status::STAGE_NONE,
  std::uint8_t code = contract::CODE_OK)
{
  Status status;
  status.state = state;
  status.failed_stage = failed_stage;
  status.rpp_status_code = code;
  return status;
}

inline std::uint8_t describe_step_stage(ControlScript::StepStage stage)
{
  switch (stage) {
    case ControlScript::StepStage::None:
      return Status::STAGE_NONE;
    case ControlScript::StepStage::Sample:
      return Status::STAGE_SAMPLE;
    case ControlScript::StepStage::Compute:
      return Status::STAGE_COMPUTE;
    case ControlScript::StepStage::Map:
      return Status::STAGE_MAP;
    case ControlScript::StepStage::Write:
      return Status::STAGE_WRITE;
  }
  return Status::STAGE_NONE;
}

template<class State>
rpp::HandoverState copy_application_handover(
  ControlScript & script,
  bool include_state,
  bool include_previous_control, const AuxiliaryState & auxiliary)
{
  State handover;
  auto measured = handover.state();
  auto state_description = measured.desc();
  script.state_layout().write(state_description);
  if (include_state) {
    const auto & state = script.state();
    auto values = measured.state();
    values.resize(state.size());
    for (std::size_t index = 0; index < state.size(); ++index) {
      values[index] = state[index];
    }
  }

  auto previous_control = handover.previousControl();
  auto control_description = previous_control.desc();
  script.command_layout().write(control_description);
  if (include_previous_control) {
    const auto & realized = script.realized();
    auto values = previous_control.state();
    values.resize(realized.size());
    for (std::size_t index = 0; index < realized.size(); ++index) {
      values[index] = realized[index];
    }
  }
  auto auxiliary_state = handover.auxiliaryState();
  auxiliary.write_to(auxiliary_state);
  return rpp::HandoverState(typename State::Const(std::move(handover)));
}

inline std::vector<std::string> active_instance_ids(const rpp::ConcurrentScriptRuntime & runtime)
{
  std::vector<std::string> instances;
  for (const auto & slot : runtime.get_context().list_subcomponents()) {
    for (const auto & component : runtime.get_subcomponent_statuses(slot)) {
      if (component.state == rpp::LifecycleState::ACTIVE) {
        instances.push_back(component.instance_id);
      }
    }
  }
  return instances;
}
} // namespace rpp_control::node_helpers
