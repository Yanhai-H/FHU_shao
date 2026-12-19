#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>

#include "io/cboard.hpp"
#include "io/command.hpp"
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  // 必须默认初始化：没有目标时 aim() 不会写它，调用方读到未初始化内存
  // 会得到 random 的 valid 与坐标（曾导致 3D 可视化里出现 1e-310 的幽灵瞄准点）
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
};

class Aimer
{
public:
  AimPoint debug_aim_point;
  // 调试输出（功能13.1/14.1 调参页 / PlotJuggler 用）：本帧预测时间与原始指向角
  double debug_delay_s = 0.0;       // 实际使用的发弹延迟（打弹延迟）s
  double debug_pred_dt_s = 0.0;     // 总预测提前量（处理耗时 + 发弹延迟）s
  double debug_fly_time_s = 0.0;    // 弹丸飞行时间 s
  double debug_pred_yaw_deg = 0.0;  // 预测 yaw 角（不含偏置补偿）deg
  double debug_pred_pitch_deg = 0.0;// 预测 pitch 角（不含偏置补偿）deg
  explicit Aimer(const std::string & config_path);
  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

private:
  double yaw_offset_;
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  double pitch_offset_;
  double comming_angle_;
  double leaving_angle_;
  double lock_id_ = -1;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  AimPoint choose_aim_point(const Target & target);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP