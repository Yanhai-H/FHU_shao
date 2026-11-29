#ifndef AUTO_AIM__TUNING_HPP
#define AUTO_AIM__TUNING_HPP

namespace auto_aim
{

/// 运行时可调的算法参数（给仿真的 Foxglove 调参面板用）。
///
/// 默认值与原代码里的硬编码常量完全一致：不动它时行为和原来一样。
/// 由接入程序（tests/rm_aim_sim_test.cpp）从 tuning.json 读取后写入。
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

  int revision = 0;  // 每次外部修改后自增，便于日志判断是否发生变化
};

Tuning & tuning();

}  // namespace auto_aim

#endif  // AUTO_AIM__TUNING_HPP
