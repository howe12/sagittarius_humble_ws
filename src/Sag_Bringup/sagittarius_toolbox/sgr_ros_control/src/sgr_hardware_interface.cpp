/*
 *  Copyright (c) 2023, NXROBO Ltd.
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Unless required by applicable law or agreed to in writing, software
 *  distributed under the License is distributed on an "AS IS" BASIS,
 *  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *  See the License for the specific language governing permissions and
 *  limitations under the License.
 *
 *  Authors: Litian Zhuang <litian.zhuang@nxrobo.com>
 */

#include <sgr_ros_control/sgr_hardware_interface.hpp>
#include <sgr_ros_control/sgr_safety_utils.hpp>

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

namespace sgr_ros_control
{
namespace
{
constexpr auto kInitTimeout = std::chrono::seconds(10);
}  // namespace

CallbackReturn SgrHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  info_ = info;
  nh = std::make_shared<rclcpp::Node>("sgr_hardware_interface");
  executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(nh);

  const std::vector<std::string> required_parameters{
    "group_name", "gripper_name", "joint_states_topic"};
  for (const std::string & parameter : required_parameters) {
    const auto it = info_.hardware_parameters.find(parameter);
    if (it == info_.hardware_parameters.end() || it->second.empty()) {
      RCLCPP_FATAL(
        nh->get_logger(),
        "Required hardware parameter '%s' is missing or empty.",
        parameter.c_str());
      return CallbackReturn::ERROR;
    }
  }
  group_name = info_.hardware_parameters.at("group_name");
  gripper_name = info_.hardware_parameters.at("gripper_name");
  const std::string js_topic = info_.hardware_parameters.at("joint_states_topic");

  pub_group = nh->create_publisher<sagittarius_common_msgs::msg::JointGroupCommand>(
    "commands/joint_group", 1);
  pub_gripper = nh->create_publisher<sagittarius_common_msgs::msg::JointSingleCommand>(
    "commands/joint_single", 1);
  sub_joint_states = nh->create_subscription<sensor_msgs::msg::JointState>(
    js_topic,
    1,
    std::bind(&SgrHardwareInterface::joint_state_cb, this, std::placeholders::_1));
  srv_robot_info = nh->create_client<sagittarius_common_msgs::srv::ArmInfo>(
    "get_robot_info");

  using namespace std::chrono_literals;
  if (!srv_robot_info->wait_for_service(10s)) {
    RCLCPP_FATAL(
      nh->get_logger(),
      "Could not get robot_info service within timeout.");
    throw std::runtime_error("Could not get robot_info service within timeout.");
  }

  auto group_info_srv =
    std::make_shared<sagittarius_common_msgs::srv::ArmInfo::Request>();
  auto group_future = srv_robot_info->async_send_request(group_info_srv);
  executor->spin_until_future_complete(group_future);
  auto group_res = group_future.get();
  if (!group_res || group_res->num_joints <= 0) {
    RCLCPP_ERROR(
      nh->get_logger(),
      "get_robot_info returned an invalid joint count.");
    return CallbackReturn::ERROR;
  }
  const size_t arm_joint_count = static_cast<size_t>(group_res->num_joints);
  if (group_res->joint_names.size() < arm_joint_count) {
    RCLCPP_ERROR(
      nh->get_logger(),
      "get_robot_info returned fewer joint names (%zu) than num_joints (%zu).",
      group_res->joint_names.size(),
      arm_joint_count);
    return CallbackReturn::ERROR;
  }
  const std::vector<std::string> arm_joint_names(
    group_res->joint_names.begin(),
    group_res->joint_names.begin() + static_cast<std::ptrdiff_t>(arm_joint_count));

  if (!initialize_storage(info_, arm_joint_names)) {
    RCLCPP_FATAL(
      nh->get_logger(),
      "Joint/interface layout is invalid; refusing to start.");
    return CallbackReturn::ERROR;
  }

  update_thread = std::thread(&SgrHardwareInterface::executor_cb, this);

  // Read-only startup: wait for one complete finite JointState. No motion
  // command (sleep pose or otherwise) is published during initialization.
  const auto deadline = std::chrono::steady_clock::now() + kInitTimeout;
  std::vector<double> initial_positions;
  bool got_valid_state = false;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lck(joint_state_mtx_);
      if (!joint_states.name.empty() &&
        safety::map_joint_state_by_name(
          joint_states.name, joint_states.position, joint_names_, initial_positions))
      {
        got_valid_state = true;
      }
    }
    if (got_valid_state) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }
  if (!got_valid_state) {
    RCLCPP_FATAL(
      nh->get_logger(),
      "No complete finite joint_states received within timeout; refusing to start.");
    stop();
    return CallbackReturn::ERROR;
  }

  joint_positions = initial_positions;
  joint_position_commands = initial_positions;
  arm_command_prev_.clear();
  for (size_t index : arm_joint_indices_) {
    arm_command_prev_.push_back(
      static_cast<float>(joint_position_commands[index]));
  }
  gripper_cmd_prev_ = static_cast<float>(
    joint_position_commands[gripper_joint_index_]);
  state_valid_ = true;
  return CallbackReturn::SUCCESS;
}

bool SgrHardwareInterface::initialize_storage(
  const hardware_interface::HardwareInfo & info,
  const std::vector<std::string> & arm_joint_names)
{
  const auto logger = rclcpp::get_logger("sgr_hardware_interface");
  if (arm_joint_names.size() != 6U ||
    info.joints.size() <= arm_joint_names.size())
  {
    RCLCPP_ERROR(logger, "SGR532 layout needs arm joints and a gripper joint.");
    return false;
  }

  std::vector<std::string> names;
  std::unordered_set<std::string> seen;
  for (const hardware_interface::ComponentInfo & joint : info.joints) {
    if (joint.name.empty() || !seen.insert(joint.name).second) {
      RCLCPP_ERROR(logger, "Joint names must be non-empty and unique.");
      return false;
    }
    std::vector<std::string> command_interfaces;
    std::vector<std::string> state_interfaces;
    for (const auto & interface : joint.command_interfaces) {
      command_interfaces.push_back(interface.name);
    }
    for (const auto & interface : joint.state_interfaces) {
      state_interfaces.push_back(interface.name);
    }
    if (!safety::validate_position_only_interfaces(
        command_interfaces, state_interfaces))
    {
      RCLCPP_ERROR(
        logger,
        "Joint '%s' must declare exactly one position command and one position "
        "state interface; velocity/other state interfaces are not measured.",
        joint.name.c_str());
      return false;
    }
    names.push_back(joint.name);
  }
  joint_names_ = names;

  arm_joint_indices_.clear();
  for (const std::string & arm_name : arm_joint_names) {
    const auto it = std::find(joint_names_.begin(), joint_names_.end(), arm_name);
    if (it == joint_names_.end()) {
      RCLCPP_ERROR(logger, "Arm joint '%s' is not declared.", arm_name.c_str());
      return false;
    }
    const size_t index = static_cast<size_t>(std::distance(joint_names_.begin(), it));
    if (std::find(
        arm_joint_indices_.begin(), arm_joint_indices_.end(), index) !=
      arm_joint_indices_.end())
    {
      RCLCPP_ERROR(logger, "Duplicate arm joint '%s'.", arm_name.c_str());
      return false;
    }
    arm_joint_indices_.push_back(index);
  }

  auto gripper_it = std::find(
    joint_names_.begin(), joint_names_.end(), "joint_gripper_left");
  if (gripper_it == joint_names_.end()) {
    for (size_t index = 0; index < joint_names_.size(); ++index) {
      if (std::find(
          arm_joint_indices_.begin(), arm_joint_indices_.end(), index) ==
        arm_joint_indices_.end())
      {
        gripper_it = joint_names_.begin() + static_cast<std::ptrdiff_t>(index);
        break;
      }
    }
  }
  if (gripper_it == joint_names_.end()) {
    RCLCPP_ERROR(logger, "No active gripper joint found.");
    return false;
  }
  gripper_joint_index_ =
    static_cast<size_t>(std::distance(joint_names_.begin(), gripper_it));
  num_joints = arm_joint_names.size();

  joint_positions.assign(joint_names_.size(), 0.0);
  joint_position_commands.assign(joint_names_.size(), 0.0);
  arm_command_prev_.assign(num_joints, 0.0F);
  gripper_cmd_prev_ = 0.0F;
  state_valid_ = false;
  return true;
}

void SgrHardwareInterface::executor_cb()
{
  executor->spin();
}

CallbackReturn SgrHardwareInterface::start()
{
  if (!state_valid_) {
    RCLCPP_ERROR(nh->get_logger(), "No valid initial joint state; refusing to start.");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn SgrHardwareInterface::stop()
{
  if (executor) {
    executor->cancel();
  }
  if (update_thread.joinable()) {
    update_thread.join();
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SgrHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  if (joint_names_.size() != joint_positions.size()) {
    return state_interfaces;
  }
  for (size_t i = 0; i < joint_names_.size(); i++) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      joint_names_[i], hardware_interface::HW_IF_POSITION, &joint_positions[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> SgrHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  if (joint_names_.size() != joint_position_commands.size()) {
    return command_interfaces;
  }
  for (size_t i = 0; i < joint_names_.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      joint_names_[i], hardware_interface::HW_IF_POSITION, &joint_position_commands[i]));
  }
  return command_interfaces;
}

return_type SgrHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::vector<double> positions;
  bool valid = false;
  {
    std::lock_guard<std::mutex> lck(joint_state_mtx_);
    valid = safety::map_joint_state_by_name(
      joint_states.name, joint_states.position, joint_names_, positions);
  }
  if (!valid) {
    state_valid_ = false;
    RCLCPP_ERROR_THROTTLE(
      nh->get_logger(), *nh->get_clock(), 1000,
      "Joint state is missing required joints, has non-finite positions, or is malformed.");
    return return_type::ERROR;
  }
  joint_positions = positions;
  state_valid_ = true;
  return return_type::OK;
}

return_type SgrHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!state_valid_) {
    RCLCPP_ERROR_THROTTLE(
      nh->get_logger(), *nh->get_clock(), 1000,
      "Refusing to publish commands without a valid finite joint state.");
    return return_type::ERROR;
  }

  std::vector<double> arm_command;
  double gripper_command = 0.0;
  if (!safety::build_group_command(
      joint_position_commands, arm_joint_indices_, arm_command) ||
    !safety::extract_gripper_command(
      joint_position_commands, gripper_joint_index_, gripper_command))
  {
    RCLCPP_ERROR_THROTTLE(
      nh->get_logger(), *nh->get_clock(), 1000,
      "Refusing to publish non-finite or incomplete commands.");
    return return_type::ERROR;
  }

  sagittarius_common_msgs::msg::JointGroupCommand group_msg;
  sagittarius_common_msgs::msg::JointSingleCommand gripper_msg;
  group_msg.name = group_name;
  gripper_msg.name = gripper_name;
  std::vector<float> arm_command_float;
  for (double value : arm_command) {
    const float converted = static_cast<float>(value);
    if (!std::isfinite(converted)) {
      RCLCPP_ERROR_THROTTLE(
        nh->get_logger(), *nh->get_clock(), 1000,
        "Refusing to publish an arm command that overflows float.");
      return return_type::ERROR;
    }
    arm_command_float.push_back(converted);
  }
  const float gripper_command_float = static_cast<float>(gripper_command);
  if (!std::isfinite(gripper_command_float)) {
    RCLCPP_ERROR_THROTTLE(
      nh->get_logger(), *nh->get_clock(), 1000,
      "Refusing to publish a gripper command that overflows float.");
    return return_type::ERROR;
  }
  group_msg.cmd = arm_command_float;
  gripper_msg.cmd = gripper_command_float;

  if (arm_command_float != arm_command_prev_) {
    pub_group->publish(group_msg);
    arm_command_prev_ = arm_command_float;
  }
  if (gripper_command_float != gripper_cmd_prev_) {
    pub_gripper->publish(gripper_msg);
    gripper_cmd_prev_ = gripper_command_float;
  }
  return return_type::OK;
}

void SgrHardwareInterface::joint_state_cb(const sensor_msgs::msg::JointState & msg)
{
  std::lock_guard<std::mutex> lck(joint_state_mtx_);
  joint_states = msg;
}

}  // namespace sgr_ros_control

#include "pluginlib/class_list_macros.hpp"  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  sgr_ros_control::SgrHardwareInterface,
  hardware_interface::SystemInterface)
