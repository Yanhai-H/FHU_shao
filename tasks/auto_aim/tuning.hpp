#ifndef AUTO_AIM__TUNING_HPP
#define AUTO_AIM__TUNING_HPP

#include <limits>
#include <string>

namespace auto_aim
{

/// ROI 分量的哨兵：表示"未覆盖，沿用 yaml 的 roi.x/y/width/height"
inline constexpr int kRoiUnset = -1000000000;

/// 运行时可调的算法参数（给 Foxglove / 网页调参面板用）。
///
/// 默认值与原代码里的硬编码常量完全一致：不动它时行为和原来一样。
/// 由接入程序（tests/rm_aim_sim_test.cpp / sentry_noros / sentry_ros2）
/// 从 tuning.json / control.json 读取后写入。
struct Tuning
{
  // ---- 卡尔曼：Piecewise White Noise 模型 ----
  double accel_var = 100.0;          // 平移加速度方差 v1（调大更信观测、更跟手）
  double angular_accel_var = 400.0;  // 角加速度方差 v2（调大转速估计更灵活）
  double meas_scale = 1.0;           // 观测噪声 R 的倍数（调大更信预测、更平滑）

  // ---- 检测 ----
  double yolo_conf = -1.0;  // <0 表示沿用 yaml 的 min_confidence
  int min_detect_count = -1;  // <0 表示沿用 yaml
  int max_temp_lost = -1;     // <0 表示沿用 yaml

  // ---- 瞄准 ----
  double delay_time = -1.0;      // s，<0 表示沿用 yaml 的 high/low_speed_delay_time
  double yaw_offset_deg = 0.0;   // 叠加在 yaml 偏角之上的修正量
  double pitch_offset_deg = 0.0; // 同上
  double shoot_gate_deg = 2.0;   // 接入程序的开火门限 |Δyaw| < gate

  // ---- 功能13.1：yaml 参数热覆盖（control.json 的 "yaml" 段）----
  // 哨兵值 = 不覆盖，沿用启动时从 yaml 读到的成员值。
  // 每次解析 control.json 时先 reset_yaml_overrides()，再按 "yaml" 里出现的键覆盖，
  // 所以从 control.json 删掉某个键 = 恢复 yaml 原值。
  std::string enemy_color;                 // "" = 不覆盖；"red" / "blue"
  double yaml_threshold = -1.0;            // 二值化阈值 threshold
  int use_traditional = -1;                // -1 不覆盖 / 0 / 1
  int use_roi = -1;                        // -1 不覆盖 / 0 / 1
  int roi_x = kRoiUnset, roi_y = kRoiUnset, roi_w = kRoiUnset, roi_h = kRoiUnset;
  double max_angle_error = -1.0;           // 度
  double min_lightbar_ratio = -1.0;
  double max_lightbar_ratio = -1.0;
  double min_lightbar_length = -1.0;
  double min_armor_ratio = -1.0;
  double max_armor_ratio = -1.0;
  double max_side_ratio = -1.0;
  double max_rectangular_error = -1.0;     // 度
  int outpost_max_temp_lost = -1;          // outpost_max_temp_lost_count
  double base_yaw_offset_deg = std::numeric_limits<double>::quiet_NaN();    // yaml yaw_offset（绝对）
  double base_pitch_offset_deg = std::numeric_limits<double>::quiet_NaN();  // yaml pitch_offset（绝对）
  double comming_angle = -1.0;             // 度
  double leaving_angle = -1.0;             // 度
  double left_yaw_offset_deg = std::numeric_limits<double>::quiet_NaN();
  double right_yaw_offset_deg = std::numeric_limits<double>::quiet_NaN();
  double decision_speed = -1.0;            // rad/s
  double high_speed_delay_time = -1.0;     // s
  double low_speed_delay_time = -1.0;      // s
  double first_tolerance = -1.0;           // 度
  double second_tolerance = -1.0;          // 度
  double judge_distance = -1.0;            // m
  int auto_fire = -1;                      // -1 不覆盖 / 0 / 1

  int revision = 0;  // 每次外部修改后自增，便于日志判断是否发生变化

  void reset_yaml_overrides()
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    enemy_color.clear();
    yaml_threshold = -1.0;
    use_traditional = -1;
    use_roi = -1;
    roi_x = roi_y = roi_w = roi_h = kRoiUnset;
    max_angle_error = min_lightbar_ratio = max_lightbar_ratio = -1.0;
    min_lightbar_length = min_armor_ratio = max_armor_ratio = -1.0;
    max_side_ratio = max_rectangular_error = -1.0;
    outpost_max_temp_lost = -1;
    base_yaw_offset_deg = base_pitch_offset_deg = nan;
    comming_angle = leaving_angle = -1.0;
    left_yaw_offset_deg = right_yaw_offset_deg = nan;
    decision_speed = high_speed_delay_time = low_speed_delay_time = -1.0;
    first_tolerance = second_tolerance = judge_distance = -1.0;
    auto_fire = -1;
  }
};

Tuning & tuning();

}  // namespace auto_aim

#endif  // AUTO_AIM__TUNING_HPP
