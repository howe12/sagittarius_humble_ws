#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "sgr_ros_control/sgr_safety_utils.hpp"

using sgr_ros_control::safety::all_finite;
using sgr_ros_control::safety::build_group_command;
using sgr_ros_control::safety::extract_gripper_command;
using sgr_ros_control::safety::map_joint_state_by_name;
using sgr_ros_control::safety::validate_position_only_interfaces;

TEST(SgrSafetyUtils, ValidatesPositionOnlyInterfaces)
{
  EXPECT_TRUE(validate_position_only_interfaces({"position"}, {"position"}));
  EXPECT_FALSE(validate_position_only_interfaces({"position"}, {"position", "velocity"}));
  EXPECT_FALSE(validate_position_only_interfaces({"velocity"}, {"position"}));
  EXPECT_FALSE(validate_position_only_interfaces({}, {"position"}));
}

TEST(SgrSafetyUtils, MapsJointStateByNameAndRejectsInvalidSamples)
{
  const std::vector<std::string> declared{
    "joint1", "joint2", "joint_gripper_left", "joint_gripper_right"};
  std::vector<double> out;
  EXPECT_TRUE(map_joint_state_by_name(
    {"joint_gripper_left", "joint2", "joint_gripper_right", "joint1"},
    {0.02, 0.2, 0.02, 0.1}, declared, out));
  ASSERT_EQ(out.size(), 4U);
  EXPECT_DOUBLE_EQ(out[0], 0.1);
  EXPECT_DOUBLE_EQ(out[1], 0.2);
  EXPECT_DOUBLE_EQ(out[2], 0.02);
  EXPECT_DOUBLE_EQ(out[3], 0.02);

  EXPECT_FALSE(map_joint_state_by_name(
    {"joint1", "joint2"}, {0.1, 0.2}, declared, out));
  EXPECT_FALSE(map_joint_state_by_name(
    {"joint_gripper_left", "joint2", "joint_gripper_right", "joint1"},
    {0.02, 0.2, std::numeric_limits<double>::quiet_NaN(), 0.1}, declared, out));
  EXPECT_FALSE(map_joint_state_by_name(
    {"joint1", "joint2", "joint_gripper_left", "joint_gripper_right", "joint1"},
    {0.1, 0.2, 0.02, 0.02, 0.1}, declared, out));
  EXPECT_FALSE(map_joint_state_by_name(
    {"joint1", "joint2", "joint_gripper_left", "unknown"},
    {0.1, 0.2, 0.02, 0.02}, declared, out));
  EXPECT_FALSE(map_joint_state_by_name(
    {"joint1", "joint2", "joint_gripper_left", "joint_gripper_right"},
    {0.1, 0.2, 0.02}, declared, out));
}

TEST(SgrSafetyUtils, BuildsFiniteCommandsAndRejectsNaN)
{
  EXPECT_TRUE(all_finite({0.0, 1.0, -1.0}));
  EXPECT_FALSE(all_finite({0.0, std::numeric_limits<double>::infinity()}));
  EXPECT_FALSE(all_finite({std::numeric_limits<double>::quiet_NaN()}));

  const std::vector<double> commands{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.02, 0.02};
  std::vector<double> arm;
  EXPECT_TRUE(build_group_command(commands, {0, 1, 2, 3, 4, 5}, arm));
  EXPECT_EQ(arm.size(), 6U);
  EXPECT_DOUBLE_EQ(arm[5], 0.6);
  EXPECT_FALSE(build_group_command(commands, {0, 1, 8}, arm));

  double gripper = 0.0;
  EXPECT_TRUE(extract_gripper_command(commands, 6U, gripper));
  EXPECT_DOUBLE_EQ(gripper, 0.02);
  EXPECT_FALSE(extract_gripper_command(commands, 8U, gripper));

  std::vector<double> invalid = commands;
  invalid[6] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(extract_gripper_command(invalid, 6U, gripper));
  EXPECT_FALSE(build_group_command(invalid, {0, 1, 2, 3, 4, 5, 6}, arm));
}
