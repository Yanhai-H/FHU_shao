#include "shooter.hpp"

#include <yaml-cpp/yaml.h>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tuning.hpp"

namespace auto_aim
{
Shooter::Shooter(const std::string & config_path) : last_command_{false, false, 0, 0}
{
  auto yaml = YAML::LoadFile(config_path);
  first_tolerance_ = yaml["first_tolerance"].as<double>() / 57.3;    // degree to rad
  second_tolerance_ = yaml["second_tolerance"].as<double>() / 57.3;  // degree to rad
  judge_distance_ = yaml["judge_distance"].as<double>();
  auto_fire_ = yaml["auto_fire"].as<bool>();
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos)
{
  // 功能13.1：yaml 的 first/second_tolerance / judge_distance / auto_fire 可热覆盖
  const bool auto_fire = tuning().auto_fire >= 0 ? (tuning().auto_fire != 0) : auto_fire_;
  if (!command.control || targets.empty() || !auto_fire) return false;

  const double first_tol =
    tuning().first_tolerance > 0 ? tuning().first_tolerance / 57.3 : first_tolerance_;
  const double second_tol =
    tuning().second_tolerance > 0 ? tuning().second_tolerance / 57.3 : second_tolerance_;
  const double judge_dist = tuning().judge_distance > 0 ? tuning().judge_distance : judge_distance_;

  auto target_x = targets.front().ekf_x()[0];
  auto target_y = targets.front().ekf_x()[2];
  auto tolerance = std::sqrt(tools::square(target_x) + tools::square(target_y)) > judge_dist
                     ? second_tol
                     : first_tol;
  // tools::logger()->debug("d(command.yaw) is {:.4f}", std::abs(last_command_.yaw - command.yaw));
  if (
    std::abs(tools::limit_rad(last_command_.yaw - command.yaw)) < tolerance * 2 &&  // 此时认为command突变不应该射击
    std::abs(tools::limit_rad(gimbal_pos[0] - last_command_.yaw)) < tolerance &&    // 应该减去上一次command的yaw值
    aimer.debug_aim_point.valid) {
    last_command_ = command;
    return true;
  }

  last_command_ = command;
  return false;
}

}  // namespace auto_aim