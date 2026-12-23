#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sagittarius_common_msgs/msg/joint_group_command.hpp"
#include "sagittarius_common_msgs/msg/joint_single_command.hpp"
#include "sagittarius_common_msgs/srv/arm_info.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sgr_ros_control/sgr_hardware_interface.hpp"

namespace
{
hardware_interface::HardwareInfo make_hardware_info()
{
  hardware_interface::HardwareInfo info;
  info.name = "SgrHardwareInterface";
  info.type = "system";
  info.hardware_parameters = {
    {"group_name", "arm"},
    {"gripper_name", "gripper"},
    {"joint_states_topic", "joint_states"}};
  const std::vector<std::string> joints{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
    "joint_gripper_left", "joint_gripper_right"};
  for (const std::string & name : joints) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    hardware_interface::InterfaceInfo interface;
    interface.name = "position";
    joint.command_interfaces.push_back(interface);
    joint.state_interfaces.push_back(interface);
    info.joints.push_back(joint);
  }
  return info;
}
}  // namespace

TEST(SgrStartupNoMotion, InitAndUnchangedWritePublishNoCommands)
{
  rclcpp::init(0, nullptr);
  {
    sgr_ros_control::SgrHardwareInterface rejected;
    auto bad_info = make_hardware_info();
    bad_info.hardware_parameters.erase("group_name");
    EXPECT_EQ(
      rejected.on_init(bad_info),
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR);
  }
  auto helper = std::make_shared<rclcpp::Node>("sgr_startup_test_helper");
  std::atomic<int> group_messages{0};
  std::atomic<int> gripper_messages{0};

  auto service = helper->create_service<sagittarius_common_msgs::srv::ArmInfo>(
    "/get_robot_info",
    [](const std::shared_ptr<sagittarius_common_msgs::srv::ArmInfo::Request>,
    std::shared_ptr<sagittarius_common_msgs::srv::ArmInfo::Response> response)
    {
      response->num_joints = 6;
      response->joint_names = {
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
      response->sleep_pos = {0.0F, 1.4F, -1.47F, 0.0F, -0.4851F, 0.0F};
    });
  (void)service;
  auto group_sub = helper->create_subscription<
    sagittarius_common_msgs::msg::JointGroupCommand>(
    "/commands/joint_group", 10,
    [&group_messages](
      const sagittarius_common_msgs::msg::JointGroupCommand::SharedPtr)
    {
      group_messages.fetch_add(1);
    });
  auto gripper_sub = helper->create_subscription<
    sagittarius_common_msgs::msg::JointSingleCommand>(
    "/commands/joint_single", 10,
    [&gripper_messages](
      const sagittarius_common_msgs::msg::JointSingleCommand::SharedPtr)
    {
      gripper_messages.fetch_add(1);
    });
  (void)group_sub;
  (void)gripper_sub;
  auto publisher = helper->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", 10);
  auto timer = helper->create_wall_timer(
    std::chrono::milliseconds(20),
    [publisher]()
    {
      sensor_msgs::msg::JointState state;
      state.header.stamp = rclcpp::Clock().now();
      state.name = {
        "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
        "joint_gripper_left", "joint_gripper_right"};
      state.position = {0.0, 0.1, -0.1, 0.2, -0.2, 0.3, 0.02, 0.02};
      publisher->publish(state);
    });
  (void)timer;
  std::thread helper_thread(
    [helper]()
    {
      rclcpp::spin(helper);
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  sgr_ros_control::SgrHardwareInterface hardware;
  const auto result = hardware.on_init(make_hardware_info());
  ASSERT_EQ(result, rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS);

  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(group_messages.load(), 0);
  EXPECT_EQ(gripper_messages.load(), 0);

  // Commands were initialized from the current state, so the first write with
  // unchanged commands must not publish either.
  EXPECT_EQ(
    hardware.write(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.0)),
    hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(group_messages.load(), 0);
  EXPECT_EQ(gripper_messages.load(), 0);

  hardware.stop();
  rclcpp::shutdown();
  helper_thread.join();
}
