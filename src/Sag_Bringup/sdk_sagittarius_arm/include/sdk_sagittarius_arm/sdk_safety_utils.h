#ifndef SDK_SAGITTARIUS_ARM_SAFETY_UTILS_H_
#define SDK_SAGITTARIUS_ARM_SAFETY_UTILS_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace sdk_sagittarius_arm
{
namespace safety
{

enum class TorqueCommand
{
  kReject,
  kHold,
  kRelease
};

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

inline bool validate_sleep_values(
  int joint_num,
  const std::vector<double> & sleep_values,
  size_t joint_name_count)
{
  return joint_num > 0 &&
         sleep_values.size() == static_cast<size_t>(joint_num) &&
         joint_name_count >= static_cast<size_t>(joint_num) &&
         all_finite(sleep_values);
}

inline bool validate_joint_command(
  const std::vector<double> & command,
  size_t expected_joint_count)
{
  return command.size() == expected_joint_count && all_finite(command);
}

inline bool validate_joint_state_positions(
  const std::vector<double> & positions,
  size_t required_prefix_count)
{
  if (positions.size() < required_prefix_count) {
    return false;
  }
  for (size_t i = 0; i < required_prefix_count; ++i) {
    if (!is_finite(positions[i])) {
      return false;
    }
  }
  return true;
}

inline TorqueCommand parse_torque_command(
  const std::string & command,
  bool allow_release)
{
  if (command == "open") {
    return TorqueCommand::kHold;
  }
  if (command == "release" || command == "close") {
    return allow_release ? TorqueCommand::kRelease : TorqueCommand::kReject;
  }
  return TorqueCommand::kReject;
}

inline bool gripper_degree_from_distance(double distance, short & out_degree)
{
  if (!is_finite(distance)) {
    return false;
  }
  const double degrees = -(3462.0 * (distance / 2.0)) * 10.0;
  if (!is_finite(degrees) ||
    degrees < static_cast<double>(std::numeric_limits<short>::min()) ||
    degrees > static_cast<double>(std::numeric_limits<short>::max()))
  {
    return false;
  }
  out_degree = static_cast<short>(degrees);
  return true;
}

}  // namespace safety
}  // namespace sdk_sagittarius_arm

#endif  // SDK_SAGITTARIUS_ARM_SAFETY_UTILS_H_
