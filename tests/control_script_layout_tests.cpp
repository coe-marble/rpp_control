#include <rpp_control/ros/control_script_node_helpers.hpp>
#include <rpp_cpp/component_runtime_builder.hpp>

#include <gtest/gtest.h>

#include <algorithm>

namespace
{
TEST(ControlScriptGraph, PublishesCascadeChildrenAndTheirConfiguredFields)
{
  rpp::RppDataManager data_manager(rpp::RPP_HOME);
  rpp::ComponentRuntimeBuilder builder(data_manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
  rpp::ScriptRequest request{};
  request.source.emplace<rpp::ScriptDescriptionPath>().path =
    "./tests/data/test_description/motion_controller2d.json";
  request.parts_folder = "./tests/data/test_ws_parts";
  auto runtime = builder.build_script(request);
  const auto configured = runtime.configure();
  ASSERT_TRUE(configured.success) << configured.message;

  const auto & cascade = runtime.get_context().get_subcomponent_context(
    "controller", "CascadeController2_comp");
  rpp_ros_interfaces::msg::ScriptGraph layout;
  rpp_control::node_helpers::GraphWriter graph(layout);
  rpp_ros2::add_component_tree(layout, cascade, "controller",
    [&](const auto & component, const auto & entry) {
      rpp_control::node_helpers::add_component_ports(graph, component, entry);
    });

  ASSERT_EQ(layout.components.size(), 3u);
  const auto & root = layout.components.front();
  EXPECT_EQ(root.name, "CascadeController2_comp");
  EXPECT_TRUE(root.parent_id.empty());
  const auto child_with_plugin = [&](const std::string & plugin) {
      return std::find_if(layout.components.begin(), layout.components.end(),
               [&](const auto & item) {
                 return item.parent_id == root.id && item.plugin == plugin;
      });
    };
  const auto outer = child_with_plugin("rpp_control::PIDPoseController2D");
  const auto inner = child_with_plugin("rpp_control::PIDTwistController2D");
  ASSERT_NE(outer, layout.components.end());
  ASSERT_NE(inner, layout.components.end());
  const auto port = [&](const auto & component, const std::string & role) {
      return std::find_if(component.ports.begin(), component.ports.end(),
               [&](const auto & item) {return item.role == role;});
    };
  const auto output = port(*outer, "control");
  const auto input = port(*inner, "reference");
  ASSERT_NE(output, outer->ports.end());
  ASSERT_NE(input, inner->ports.end());
  EXPECT_EQ(output->direction, rpp_ros_interfaces::msg::NumericPort::DIRECTION_OUTPUT);
  EXPECT_EQ(input->direction, rpp_ros_interfaces::msg::NumericPort::DIRECTION_INPUT);
  ASSERT_FALSE(input->layout.fields.empty());
  for (const auto & required : input->layout.fields) {
    EXPECT_TRUE(std::any_of(output->layout.fields.begin(), output->layout.fields.end(),
      [&](const auto & field) {return field.name == required.name;})) << required.name;
  }
}

TEST(ControlScriptGraph, DescribesCostmapCapabilitiesWithoutNumericFields)
{
  using namespace rpp_control::node_helpers;
  ScriptGraph layout;
  layout.components.resize(3);
  layout.components[0].id = "costmap/local";
  layout.components[1].id = "controller/cascade";
  layout.components[2].id = "controller/cascade/ctl2/pursuit";
  layout.components[2].parent_id = layout.components[1].id;

  GraphWriter graph(layout);
  add_costmap_port(graph, layout.components[0].id, NumericPort::DIRECTION_OUTPUT,
    contract::COSTMAP_PLANAR);
  add_costmap_port(graph, layout.components[1].id, NumericPort::DIRECTION_INPUT,
    contract::COSTMAP_PLANAR);
  add_costmap_port(graph, layout.components[2].id, NumericPort::DIRECTION_INPUT,
    contract::COSTMAP_PLANAR);
  graph.bind("costmap/local/costmap", "controller/cascade/costmap");
  graph.bind("controller/cascade/costmap", "controller/cascade/ctl2/pursuit/costmap",
    "controller/cascade");

  ASSERT_EQ(layout.bindings.size(), 2u);
  EXPECT_TRUE(layout.bindings[0].scope_component.empty());
  EXPECT_EQ(layout.bindings[1].scope_component, "controller/cascade");
  for (const auto & component : layout.components) {
    ASSERT_EQ(component.ports.size(), 1u);
    EXPECT_EQ(component.ports.front().interface_type, "rpp_interfaces::CostmapReader");
    EXPECT_EQ(component.ports.front().interface_variant, "2D");
    EXPECT_TRUE(component.ports.front().layout.fields.empty());
  }
  for (const auto & edge : layout.bindings) {
    EXPECT_TRUE(edge.fields.empty());
  }
}
}  // namespace
