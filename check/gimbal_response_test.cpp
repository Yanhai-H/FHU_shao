/// 云台响应测试程序（check/）
///
/// 用途：给云台下发已知的 yaw/pitch 轨迹（正弦或阶跃），用上行 47B（含 MCU timestamp_us） 帧里的
///       实际姿态做对比，评估云台的跟随误差、滞后和幅值衰减。
///
/// 做法：
///   1. 构造 io::Gimbal 后记录当前姿态作为中心（不会让云台突然大幅跳变）；
///   2. 按 --rate 固定频率下发 29B 云台帧（mode=1 控云台不开火），
///      指令 = 中心 + amp * wave(t)，只改位置，速度/加速度填 0；
///   3. 同一时刻读取 gimbal.state() 的 yaw/pitch 记录成样本，并推给 Plotter；
///   4. 结束后对稳定段（跳过 --settle 秒）计算 RMS/MAE/最大误差、
///      最佳延迟（在 0~500ms 内搜索使 RMSE 最小的对齐量）和幅值比。
///
/// 注意：上行 47B（含 MCU timestamp_us） 帧约 10Hz 更新，所以 state() 在 100Hz 采样里是阶梯状重复值，
///       最佳延迟的时间分辨率受限于下位机上行频率（约 100ms 量级）。
///
/// 用法（在 sp_vision_25 根目录执行，yaml 里需有 com_port）：
///   ./build/check_gimbal_response_test configs/sentry.yaml
///   ./build/check_gimbal_response_test configs/sentry.yaml --axis=pitch --mode=step --amp=8

#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <string>
#include <thread>
#include <vector>

#include "io/gimbal/gimbal.hpp"
#include "logger.hpp"
#include "math_tools.hpp"
#include "plotter.hpp"

namespace
{
volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

constexpr double kRad2Deg = 180.0 / M_PI;
constexpr double kDeg2Rad = M_PI / 180.0;

struct Sample
{
  double t;
  double cmd_yaw;
  double gimbal_yaw;
  double cmd_pitch;
  double gimbal_pitch;
};

struct Metrics
{
  size_t n = 0;
  double rms = 0;
  double mae = 0;
  double max_abs = 0;
  double lag_ms = 0;
  double aligned_rms = 0;
  double amp_ratio = 0;
};

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{mode m        | sine   | 测试波形：sine（正弦）/ step（方波阶跃）}"
  "{axis a        | yaw    | 测试轴：yaw / pitch / both}"
  "{amp           | 5.0    | 摆幅（度）}"
  "{period        | 4.0    | 正弦周期或阶跃半周期（秒）}"
  "{duration      | 12.0   | 测试时长（秒），0 表示一直跑到 Ctrl+C}"
  "{rate          | 100.0  | 指令下发频率（Hz）}"
  "{settle        | 2.0    | 统计时忽略的起始稳定时间（秒）}"
  "{@config-path  | | yaml 配置文件路径（需含 com_port）}";

Metrics analyze(const std::vector<Sample> & samples, bool yaw_axis, double settle, double rate)
{
  Metrics m;

  std::vector<size_t> idx;
  for (size_t i = 0; i < samples.size(); ++i) {
    if (samples[i].t >= settle) idx.push_back(i);
  }
  const size_t n = idx.size();
  if (n < 4) return m;

  auto cmd_at = [&](size_t i) { return yaw_axis ? samples[idx[i]].cmd_yaw : samples[idx[i]].cmd_pitch; };
  auto act_at = [&](size_t i) { return yaw_axis ? samples[idx[i]].gimbal_yaw : samples[idx[i]].gimbal_pitch; };

  double sq = 0, abs_sum = 0, max_abs = 0;
  double cmd_min = 1e18, cmd_max = -1e18;
  double act_min = 1e18, act_max = -1e18;
  for (size_t i = 0; i < n; ++i) {
    const double c = cmd_at(i);
    const double a = act_at(i);
    const double e = a - c;
    sq += e * e;
    abs_sum += std::abs(e);
    max_abs = std::max(max_abs, std::abs(e));
    cmd_min = std::min(cmd_min, c);
    cmd_max = std::max(cmd_max, c);
    act_min = std::min(act_min, a);
    act_max = std::max(act_max, a);
  }
  m.n = n;
  m.rms = std::sqrt(sq / n);
  m.mae = abs_sum / n;
  m.max_abs = max_abs;
  m.amp_ratio = (cmd_max - cmd_min) > 1e-9 ? (act_max - act_min) / (cmd_max - cmd_min) : 0.0;

  // 估计延迟：设实际姿态 = 指令延迟 τ，即 act(t) ≈ cmd(t - τ)，τ = k * dt
  const double dt = (samples[idx.back()].t - samples[idx.front()].t) / (n - 1);
  const double dt_safe = dt > 1e-6 ? dt : 1.0 / std::max(1.0, rate);
  const size_t max_lag = std::min(n / 4, static_cast<size_t>(0.5 / dt_safe));

  double best_rms = 1e18;
  size_t best_k = 0;
  for (size_t k = 0; k <= max_lag; ++k) {
    double s = 0;
    for (size_t i = k; i < n; ++i) {
      const double e = act_at(i) - cmd_at(i - k);
      s += e * e;
    }
    const double rms = std::sqrt(s / (n - k));
    if (rms < best_rms) {
      best_rms = rms;
      best_k = k;
    }
  }
  m.lag_ms = best_k * dt_safe * 1000.0;
  m.aligned_rms = best_rms;
  return m;
}

void report(const char * name, const Metrics & m)
{
  tools::logger()->info("===== {} 响应结果 =====", name);
  tools::logger()->info("  稳定段样本数 : {}", m.n);
  tools::logger()->info("  RMS 跟踪误差 : {:.3f} deg", m.rms);
  tools::logger()->info("  平均绝对误差 : {:.3f} deg", m.mae);
  tools::logger()->info("  最大绝对误差 : {:.3f} deg", m.max_abs);
  tools::logger()->info(
    "  最佳延迟     : {:.0f} ms (对齐后 RMS {:.3f} deg)", m.lag_ms, m.aligned_rms);
  tools::logger()->info("  幅值比       : {:.3f}  (实测幅度/指令幅度)", m.amp_ratio);
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  const std::string config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const std::string wave = cli.get<std::string>("mode");
  const std::string axis = cli.get<std::string>("axis");
  const double amp = cli.get<double>("amp");
  const double period = std::max(0.2, cli.get<double>("period"));
  const double duration = cli.get<double>("duration");
  const double rate = std::clamp(cli.get<double>("rate"), 10.0, 500.0);
  const double settle = std::max(0.0, cli.get<double>("settle"));

  if (wave != "sine" && wave != "step") {
    tools::logger()->error("[gimbal_response_test] 未知 --mode={}，可选 sine/step", wave);
    return 1;
  }
  if (axis != "yaw" && axis != "pitch" && axis != "both") {
    tools::logger()->error("[gimbal_response_test] 未知 --axis={}，可选 yaw/pitch/both", axis);
    return 1;
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  tools::Plotter plotter;

  tools::logger()->info("[gimbal_response_test] 等待下位机上行帧...");
  io::Gimbal gimbal(config_path);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const auto gs0 = gimbal.state();
  const double center_yaw = gs0.yaw;      // rad
  const double center_pitch = gs0.pitch;  // rad

  tools::logger()->info(
    "[gimbal_response_test] 开始: mode={} axis={} amp={:.1f}deg period={:.2f}s duration={}s "
    "rate={:.0f}Hz center_yaw={:.2f}deg center_pitch={:.2f}deg",
    wave, axis, amp, period, duration, rate, center_yaw * kRad2Deg, center_pitch * kRad2Deg);

  auto offset_deg = [&](double t) {
    if (wave == "step") {
      const double ph = std::fmod(t, period);
      return ph < period * 0.5 ? amp : -amp;
    }
    return amp * std::sin(2.0 * M_PI * t / period);
  };

  const bool do_yaw = (axis == "yaw" || axis == "both");
  const bool do_pitch = (axis == "pitch" || axis == "both");

  std::vector<Sample> samples;
  samples.reserve(static_cast<size_t>((duration > 0 ? duration : 60.0) * rate) + 64);

  const auto t0 = std::chrono::steady_clock::now();
  const auto dt_loop = std::chrono::microseconds(static_cast<int64_t>(1e6 / rate));
  auto next_tick = t0;

  while (!g_stop) {
    const auto now_before = std::chrono::steady_clock::now();
    // 某一拍被系统调度拖慢太多时重置节拍，避免连续补发把串口打爆
    if (next_tick + dt_loop < now_before) next_tick = now_before;
    next_tick += dt_loop;
    std::this_thread::sleep_until(next_tick);

    const auto now = std::chrono::steady_clock::now();
    const double t = tools::delta_time(now, t0);
    if (duration > 0 && t >= duration) break;

    const double off = offset_deg(t);
    const double cmd_yaw_deg = center_yaw * kRad2Deg + (do_yaw ? off : 0.0);
    const double cmd_pitch_deg = center_pitch * kRad2Deg + (do_pitch ? off : 0.0);

    io::VisionToGimbal cmd{};
    cmd.mode = 1;  // 控云台，不开火
    cmd.yaw = static_cast<float>(cmd_yaw_deg * kDeg2Rad);
    cmd.yaw_vel = 0;
    cmd.yaw_acc = 0;
    cmd.pitch = static_cast<float>(cmd_pitch_deg * kDeg2Rad);
    cmd.pitch_vel = 0;
    cmd.pitch_acc = 0;
    gimbal.send(cmd);

    const auto gs = gimbal.state();
    Sample s{};
    s.t = t;
    s.cmd_yaw = cmd_yaw_deg;
    s.gimbal_yaw = gs.yaw * kRad2Deg;
    s.cmd_pitch = cmd_pitch_deg;
    s.gimbal_pitch = gs.pitch * kRad2Deg;
    samples.push_back(s);

    nlohmann::json data;
    data["t"] = t;
    data["cmd_yaw"] = s.cmd_yaw;
    data["gimbal_yaw"] = s.gimbal_yaw;
    data["cmd_pitch"] = s.cmd_pitch;
    data["gimbal_pitch"] = s.gimbal_pitch;
    data["err_yaw"] = s.gimbal_yaw - s.cmd_yaw;
    data["err_pitch"] = s.gimbal_pitch - s.cmd_pitch;
    plotter.plot(data);
  }

  // 退出前发几帧 mode=0，停止控制
  for (int i = 0; i < 3; ++i) {
    io::VisionToGimbal stop{};
    stop.mode = 0;
    gimbal.send(stop);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  tools::logger()->info("[gimbal_response_test] 采集结束，样本数={}", samples.size());
  if (do_yaw) report("yaw", analyze(samples, true, settle, rate));
  if (do_pitch) report("pitch", analyze(samples, false, settle, rate));

  return 0;
}
