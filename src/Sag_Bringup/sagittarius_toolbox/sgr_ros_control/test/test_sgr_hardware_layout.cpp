#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "sgr_ros_control/sgr_hardware_interface.hpp"

namespace
{
hardware_interface::InterfaceInfo position_interface(const std::string & name)
{
  hardware_interface::InterfaceInfo interface;
  interface.name = name;
  return interface;
}

hardware_interface::HardwareInfo make_info(
  const std::vector<std::string> & joint_names,
  bool include_velocity_state = false)
{
  hardware_interface::HardwareInfo info;
  info.name = "SgrHardwareInterface";
  info.type = "system";
  for (const std::string & name : joint_names) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    joint.command_interfaces.push_back(position_interface("position"));
    joint.state_interfaces.push_back(position_interface("position"));
    if (include_velocity_state) {
      joint.state_interfaces.push_back(position_interface("velocity"));
    }
    info.joints.push_back(joint);
  }
  return info;
}

class TestableSgrHardwareInterface : public sgr_ros_control::SgrHardwareInterface
{
public:
  bool init_storage(
    const hardware_interface::HardwareInfo & info,
    const std::vector<std::string> & arm_joints)
  {
    return initialize_storage(info, arm_joints);
  }
};
}  // namespace

TEST(SgrHardwareLayout, ExportsOnlyValidPositionInterfaces)
{
  const std::vector<std::string> joints{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
    "joint_gripper_left", "joint_gripper_right"};
  TestableSgrHardwareInterface hardware;
  ASSERT_TRUE(hardware.init_storage(
    make_info(joints), {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}));

  const auto states = hardware.export_state_interfaces();
  ASSERT_EQ(states.size(), 8U);
  for (size_t i = 0; i < states.size(); ++i) {
    EXPECT_TRUE(static_cast<bool>(states[i]));
    EXPECT_EQ(states[i].get_prefix_name(), joints[i]);
    EXPECT_EQ(states[i].get_interface_name(), "position");
  }
  const auto commands = hardware.export_command_interfaces();
  ASSERT_EQ(commands.size(), 8U);
  for (size_t i = 0; i < commands.size(); ++i) {
    EXPECT_TRUE(static_cast<bool>(commands[i]));
    EXPECT_EQ(commands[i].get_prefix_name(), joints[i]);
    EXPECT_EQ(commands[i].get_interface_name(), "position");
  }
}

TEST(SgrHardwareLayout, RejectsUnmeasuredVelocityAndInvalidLayouts)
{
  const std::vector<std::string> joints{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
    "joint_gripper_left", "joint_gripper_right"};
  const std::vector<std::string> arm{"joint1", "joint2", "joint3", "joint4",
    "joint5", "joint6"};
  TestableSgrHardwareInterface hardware;
  EXPECT_FALSE(hardware.init_storage(make_info(joints, true), arm));
  EXPECT_FALSE(hardware.init_storage(make_info(joints), {"joint1"}));
  EXPECT_FALSE(hardware.init_storage(
    make_info({"joint1", "joint2", "joint2", "joint_gripper_left"}),
    {"joint1", "joint2"}));

  auto info = make_info(joints);
  info.joints.back().name = info.joints.front().name;
  EXPECT_FALSE(hardware.init_storage(info, arm));
}
