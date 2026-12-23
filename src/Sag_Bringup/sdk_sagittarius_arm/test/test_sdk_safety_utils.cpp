#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "sdk_sagittarius_arm/sdk_safety_utils.h"

using sdk_sagittarius_arm::safety::TorqueCommand;
using sdk_sagittarius_arm::safety::gripper_degree_from_distance;
using sdk_sagittarius_arm::safety::parse_torque_command;
using sdk_sagittarius_arm::safety::validate_joint_command;
using sdk_sagittarius_arm::safety::validate_joint_state_positions;
using sdk_sagittarius_arm::safety::validate_sleep_values;

TEST(SdkSafetyUtils, SleepArrayRequiresExactLengthAndFiniteValues)
{
  const std::vector<double> six{0.0, 1.4, -1.47, 0.0, -0.4851, 0.0};
  EXPECT_TRUE(validate_sleep_values(6, six, 7));
  EXPECT_FALSE(validate_sleep_values(6, {0.0, 1.4, -1.47, 0.0, -0.4851}, 7));
  EXPECT_FALSE(validate_sleep_values(6, six, 5));
  EXPECT_FALSE(validate_sleep_values(0, six, 7));
  std::vector<double> nan_values = six;
  nan_values[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_sleep_values(6, nan_values, 7));
  std::vector<double> inf_values = six;
  inf_values[4] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate_sleep_values(6, inf_values, 7));
}

TEST(SdkSafetyUtils, JointCommandsAndStatesRejectBadShapeOrValues)
{
  const std::vector<double> six{0.0, 0.1, -0.1, 0.2, -0.2, 0.3};
  EXPECT_TRUE(validate_joint_command(six, 6));
  EXPECT_FALSE(validate_joint_command(six, 5));
  EXPECT_FALSE(validate_joint_command({0.0, 0.1, -0.1, 0.2, -0.2}, 6));
  std::vector<double> nan_six = six;
  nan_six[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_joint_command(nan_six, 6));
  std::vector<double> inf_six = six;
  inf_six[5] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate_joint_command(inf_six, 6));

  const std::vector<double> state{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 0.02};
  EXPECT_TRUE(validate_joint_state_positions(state, 7));
  EXPECT_FALSE(validate_joint_state_positions(six, 7));
  std::vector<double> bad_state = state;
  bad_state[6] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_joint_state_positions(bad_state, 7));
}

TEST(SdkSafetyUtils, TorqueCommandIsExplicitAndReleaseIsGated)
{
  EXPECT_EQ(parse_torque_command("open", false), TorqueCommand::kHold);
  EXPECT_EQ(parse_torque_command("open", true), TorqueCommand::kHold);
  EXPECT_EQ(parse_torque_command("release", false), TorqueCommand::kReject);
  EXPECT_EQ(parse_torque_command("release", true), TorqueCommand::kRelease);
  EXPECT_EQ(parse_torque_command("close", false), TorqueCommand::kReject);
  EXPECT_EQ(parse_torque_command("close", true), TorqueCommand::kRelease);
  EXPECT_EQ(parse_torque_command("", true), TorqueCommand::kReject);
  EXPECT_EQ(parse_torque_command("OPEN", true), TorqueCommand::kReject);
  EXPECT_EQ(parse_torque_command("free", true), TorqueCommand::kReject);
  EXPECT_EQ(parse_torque_command("open ", true), TorqueCommand::kReject);
}

TEST(SdkSafetyUtils, GripperDistanceConversionRejectsOverflowAndNonFinite)
{
  short degree = 0;
  EXPECT_TRUE(gripper_degree_from_distance(0.04, degree));
  EXPECT_EQ(degree, -692);
  EXPECT_TRUE(gripper_degree_from_distance(0.08, degree));
  EXPECT_EQ(degree, -1384);

  short unchanged = 123;
  degree = unchanged;
  EXPECT_FALSE(gripper_degree_from_distance(std::numeric_limits<double>::quiet_NaN(), degree));
  EXPECT_EQ(degree, unchanged);
  EXPECT_FALSE(gripper_degree_from_distance(std::numeric_limits<double>::infinity(), degree));
  EXPECT_EQ(degree, unchanged);
  EXPECT_FALSE(gripper_degree_from_distance(100.0, degree));
  EXPECT_EQ(degree, unchanged);
}
