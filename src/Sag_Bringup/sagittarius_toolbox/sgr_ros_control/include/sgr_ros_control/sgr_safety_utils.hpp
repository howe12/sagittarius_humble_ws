#ifndef SGR_ROS_CONTROL_SGR_SAFETY_UTILS_HPP_
#define SGR_ROS_CONTROL_SGR_SAFETY_UTILS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace sgr_ros_control
{
namespace safety
{

inline bool is_finite(double value)
{
  return std::isfinite(value);
}

inline bool all_finite(const std::vector<double> & values)
{
  return std::all_of(
    values.begin(), values.end(),
    [](double value) {return is_finite(value);});
}

inline bool validate_position_only_interfaces(
  const std::vector<std::string> & command_interfaces,
  const std::vector<std::string> & state_interfaces)
{
  return command_interfaces.size() == 1U && command_interfaces[0] == "position" &&
         state_interfaces.size() == 1U && state_interfaces[0] == "position";
}

inline bool map_joint_state_by_name(
  const std::vector<std::string> & state_names,
  const std::vector<double> & state_positions,
  const std::vector<std::string> & declared_joints,
  std::vector<double> & out_positions)
{
  if (state_names.size() != state_positions.size() ||
    state_names.size() != declared_joints.size())
  {
    return false;
  }
  std::vector<bool> found(declared_joints.size(), false);
  out_positions.assign(declared_joints.size(), 0.0);
  for (size_t i = 0; i < state_names.size(); ++i) {
    if (!is_finite(state_positions[i])) {
      return false;
    }
    bool matched = false;
    for (size_t j = 0; j < declared_joints.size(); ++j) {
      if (declared_joints[j] == state_names[i]) {
        if (found[j]) {
          return false;
        }
        found[j] = true;
        out_positions[j] = state_positions[i];
        matched = true;
        break;
      }
    }
    if (!matched) {
      return false;
    }
  }
  return std::all_of(found.begin(), found.end(), [](bool value) {return value;});
}

inline bool build_group_command(
  const std::vector<double> & position_commands,
  const std::vector<size_t> & arm_joint_indices,
  std::vector<double> & out_command)
{
  out_command.clear();
  if (arm_joint_indices.empty()) {
    return false;
  }
  for (size_t index : arm_joint_indices) {
    if (index >= position_commands.size() ||
      !is_finite(position_commands[index]))
    {
      return false;
    }
    out_command.push_back(position_commands[index]);
  }
  return true;
}

inline bool extract_gripper_command(
  const std::vector<double> & position_commands,
  size_t gripper_index,
  double & out_command)
{
  if (gripper_index >= position_commands.size() ||
    !is_finite(position_commands[gripper_index]))
  {
    return false;
  }
  out_command = position_commands[gripper_index];
  return true;
}

}  // namespace safety
}  // namespace sgr_ros_control

#endif  // SGR_ROS_CONTROL_SGR_SAFETY_UTILS_HPP_
