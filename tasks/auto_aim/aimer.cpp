#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tuning.hpp"

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = yaml["yaw_offset"].as<double>() / 57.3;        // degree to rad
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;    // degree to rad
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;  // degree to rad
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;  // degree to rad
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_ = yaml["left_yaw_offset"].as<double>() / 57.3;    // degree to rad
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;  // degree to rad
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  if (targets.empty()) return {false, false, 0, 0};
  auto target = targets.front();

  auto ekf = target.ekf();
  // 功能13.1：yaml 参数热覆盖（NaN / <0 表示沿用 yaml）
  const double decision_speed =
    tuning().decision_speed > 0 ? tuning().decision_speed : decision_speed_;
  const double high_delay =
    tuning().high_speed_delay_time >= 0 ? tuning().high_speed_delay_time : high_speed_delay_time_;
  const double low_delay =
    tuning().low_speed_delay_time >= 0 ? tuning().low_speed_delay_time : low_speed_delay_time_;
  double delay_time = target.ekf_x()[7] > decision_speed ? high_delay : low_delay;
  // 仿真调参：tuning.json 里给了 delay_time 就用它覆盖（含高低速）
  if (tuning().delay_time >= 0.0) delay_time = tuning().delay_time;

  if (bullet_speed < 14) bullet_speed = 23;

  // 调试输出：发弹延迟与预测时间（每帧 aim 都刷新；无效点会保持 0 预测字段）
  debug_delay_s = delay_time;
  debug_pred_dt_s = 0.0;
  debug_fly_time_s = 0.0;
  debug_pred_yaw_deg = 0.0;
  debug_pred_pitch_deg = 0.0;

  // 考虑detecor和tracker所消耗的时间，此外假设aimer的用时可忽略不计
  auto future = timestamp;
  if (to_now) {
    double dt;
    dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    debug_pred_dt_s = dt;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  else {
    auto dt = 0.005 + delay_time;  //detector-aimer耗时0.005+发弹延时0.1
    debug_pred_dt_s = dt;
    // tools::logger()->info("dt is {:.4f} second", dt);
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  auto aim_point0 = choose_aim_point(target);
  debug_aim_point = aim_point0;
  if (!aim_point0.valid) {
    // tools::logger()->debug("Invalid aim_point0.");
    return {false, false, 0, 0};
  }

  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3);
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);
  tools::Trajectory trajectory0(bullet_speed, d0, xyz0[2]);
  if (trajectory0.unsolvable) {
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return {false, false, 0, 0};
  }

  // 迭代求解飞行时间 (最多10次，收敛条件：相邻两次fly_time差 <0.001)
  bool converged = false;
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  std::vector<Target> iteration_target(10, target);  // 创建10个目标副本用于迭代预测

  for (int iter = 0; iter < 10; ++iter) {
    // 预测目标在 future + prev_fly_time 时刻的位置
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    iteration_target[iter].predict(predict_time);

    // 计算瞄准点
    auto aim_point = choose_aim_point(iteration_target[iter]);
    debug_aim_point = aim_point;
    if (!aim_point.valid) {
      return {false, false, 0, 0};
    }

    // 计算新弹道
    Eigen::Vector3d xyz = aim_point.xyza.head(3);
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = tools::Trajectory(bullet_speed, d, xyz.z());

    // 检查弹道是否可解
    if (current_traj.unsolvable) {
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
        bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return {false, false, 0, 0};
    }

    // 检查收敛条件
    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) {
      converged = true;
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  // 计算最终角度
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3);
  debug_fly_time_s = current_traj.fly_time;
  debug_pred_yaw_deg = std::atan2(final_xyz.y(), final_xyz.x()) * 57.3;
  debug_pred_pitch_deg = -current_traj.pitch * 57.3;
  // 仿真调参的偏角是叠加量，默认 0 时与原来一致
  const double yaw_trim = tuning().yaw_offset_deg / 57.3;
  const double pitch_trim = tuning().pitch_offset_deg / 57.3;
  // 功能13.1：yaml 的 yaw_offset / pitch_offset 可被热覆盖（NaN = 沿用 yaml）
  const double base_yaw =
    std::isnan(tuning().base_yaw_offset_deg) ? yaw_offset_ : tuning().base_yaw_offset_deg / 57.3;
  const double base_pitch = std::isnan(tuning().base_pitch_offset_deg) ?
                              pitch_offset_ :
                              tuning().base_pitch_offset_deg / 57.3;
  double yaw = std::atan2(final_xyz.y(), final_xyz.x()) + base_yaw + yaw_trim;
  double pitch =
    -(current_traj.pitch + base_pitch + pitch_trim);  //世界坐标系下pitch向上为负
  return {true, false, yaw, pitch};
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  // 功能13.1：yaml 的 left/right_yaw_offset 也可热覆盖（NaN = 沿用 yaml / 未定义）
  const double base_yaw =
    std::isnan(tuning().base_yaw_offset_deg) ? yaw_offset_ : tuning().base_yaw_offset_deg / 57.3;
  double left_off = left_yaw_offset_.has_value() ? left_yaw_offset_.value() : base_yaw;
  double right_off = right_yaw_offset_.has_value() ? right_yaw_offset_.value() : base_yaw;
  if (!std::isnan(tuning().left_yaw_offset_deg))
    left_off = tuning().left_yaw_offset_deg / 57.3;
  if (!std::isnan(tuning().right_yaw_offset_deg))
    right_off = tuning().right_yaw_offset_deg / 57.3;

  double yaw_offset = base_yaw;
  if (shoot_mode == io::left_shoot) {
    yaw_offset = left_off;
  } else if (shoot_mode == io::right_shoot) {
    yaw_offset = right_off;
  }

  auto command = aim(targets, timestamp, bullet_speed, to_now);
  command.yaw = command.yaw - base_yaw + yaw_offset;

  return command;
}

AimPoint Aimer::choose_aim_point(const Target & target)
{
  Eigen::VectorXd ekf_x = target.ekf_x();
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) return {true, armor_xyza_list[0]};

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  // 不考虑小陀螺
  if (std::abs(target.ekf_x()[8]) <= 2 && target.name != ArmorName::outpost) {
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }
    // 绝无可能
    if (id_list.empty()) {
      tools::logger()->warn("Empty id list!");
      return {false, armor_xyza_list[0]};
    }

    // 锁定模式：防止在两个都呈45度的装甲板之间来回切换
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 未处于锁定模式时，选择delta_angle绝对值较小的装甲板，进入锁定模式
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ = (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_]};
    }

    // 只有一个装甲板在可射击范围内时，退出锁定模式
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]]};
  }

  double coming_angle, leaving_angle;
  if (target.name == ArmorName::outpost) {
    coming_angle = 70 / 57.3;
    leaving_angle = 30 / 57.3;
  } else {
    // 功能13.1：yaml 的 comming_angle / leaving_angle 可热覆盖（<0 沿用 yaml）
    coming_angle = tuning().comming_angle > 0 ? tuning().comming_angle / 57.3 : comming_angle_;
    leaving_angle = tuning().leaving_angle > 0 ? tuning().leaving_angle / 57.3 : leaving_angle_;
  }

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_angle) return {true, armor_xyza_list[i]};
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_angle) return {true, armor_xyza_list[i]};
  }

  return {false, armor_xyza_list[0]};
}

}  // namespace auto_aim