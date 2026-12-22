/// 开火测试程序（check/）
///
/// 用途：验证「视觉 → 下位机 → 发射机构」这条开火链路是否通畅。
/// 做法：以约 100Hz 持续下发云台指令，按固定节拍在 mode=1（控云台不开火）
///       和 mode=2（控云台且开火）之间切换，同时观察 47B (含 timestamp_us) 上行帧里的
///       bullet_count（子弹累计发送次数）是否随开火窗口增长：
///         - bullet_count 增长 → 下位机确实收到并执行了开火指令；
///         - bullet_count 不动   → 串口、供电、弹丸或电控 mode 解析有问题。
///
/// 发送的是 29 字节云台帧（'S','P'，io::Gimbal::send(VisionToGimbal)），
/// 不涉及导航/底盘，和自瞄主程序走的云台下行链路完全一致。
///
/// ⚠️ 运行前请确认枪管内无杂物、弹仓有弹、发射方向无人。
///
/// 用法（在 sp_vision_25 根目录执行，yaml 里需有 com_port）：
///   ./build/check_fire_test configs/sentry.yaml --period=1.0 --fire-ms=100 --bursts=10

#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <string>
#include <thread>

#include "io/gimbal/gimbal.hpp"
#include "logger.hpp"
#include "math_tools.hpp"
#include "plotter.hpp"

namespace
{
volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{period         | 1.0 | 两次开火之间的间隔（秒）}"
  "{fire-ms        | 100 | 每次开火的持续时间（毫秒）}"
  "{bursts         | 10  | 开火次数，0 表示一直循环到 Ctrl+C}"
  "{@config-path   | | yaml 配置文件路径（需含 com_port）}";
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  const std::string config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const double period = std::max(0.05, cli.get<double>("period"));
  const double fire_s = std::clamp(cli.get<double>("fire-ms") / 1000.0, 0.001, period);
  const int max_bursts = cli.get<int>("bursts");

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  tools::Plotter plotter;

  // 构造函数会阻塞到收到第一帧 47B (含 timestamp_us) 上行帧，相当于等下位机上电同步
  tools::logger()->info("[fire_test] 等待下位机上行帧...");
  io::Gimbal gimbal(config_path);

  // queue_.pop() 返回时 state_ 可能刚写完，稍等一下再取稳定值
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto gs = gimbal.state();
  const float hold_yaw = gs.yaw;      // 保持当前位置，避免云台乱甩
  const float hold_pitch = gs.pitch;
  uint16_t last_count = gs.bullet_count;

  tools::logger()->info(
    "[fire_test] 已连接: yaw={:.2f}deg pitch={:.2f}deg bullet_speed={:.1f} bullet_count={}",
    hold_yaw * 180.0 / M_PI, hold_pitch * 180.0 / M_PI, gs.bullet_speed, gs.bullet_count);
  tools::logger()->info(
    "[fire_test] 开始: period={:.2f}s fire={:.0f}ms bursts={}", period, fire_s * 1000.0,
    max_bursts > 0 ? std::to_string(max_bursts) : std::string("inf"));

  const auto t0 = std::chrono::steady_clock::now();
  auto cycle_start = t0;
  auto last_plot = t0;

  bool fire_on = false;
  int bursts_started = 0;
  long long total_shots = 0;
  long long burst_total0 = 0;

  while (!g_stop) {
    const auto now = std::chrono::steady_clock::now();
    double cycle_t = tools::delta_time(now, cycle_start);

    // 周期边界：本轮结束，如果已经开够次数就退出（留出整段空闲期接收滞后计数）
    if (cycle_t >= period) {
      if (max_bursts > 0 && bursts_started >= max_bursts) break;
      cycle_start = now;
      cycle_t = 0;
    }

    const bool want_fire = cycle_t < fire_s;

    // 开火窗口上升沿 / 下降沿
    if (want_fire && !fire_on) {
      fire_on = true;
      ++bursts_started;
      burst_total0 = total_shots;
      tools::logger()->info("[burst {}] 开火 ON (mode=2)", bursts_started);
    } else if (!want_fire && fire_on) {
      fire_on = false;
      tools::logger()->info(
        "[burst {}] 开火 OFF (mode=1), 本窗口 bullet_count +{}, bullet_speed={:.1f}",
        bursts_started, total_shots - burst_total0, gs.bullet_speed);
    }

    // 下发云台帧：开火窗口 mode=2，其余 time mode=1，位置保持不动
    io::VisionToGimbal cmd{};
    cmd.mode = want_fire ? 2 : 1;
    cmd.yaw = hold_yaw;
    cmd.yaw_vel = 0;
    cmd.yaw_acc = 0;
    cmd.pitch = hold_pitch;
    cmd.pitch_vel = 0;
    cmd.pitch_acc = 0;
    gimbal.send(cmd);

    // 读上行状态，检查子弹计数增量（uint16 减法天然处理回绕）
    gs = gimbal.state();
    const uint16_t delta = static_cast<uint16_t>(gs.bullet_count - last_count);
    if (delta != 0) {
      last_count = gs.bullet_count;
      total_shots += delta;
      tools::logger()->debug(
        "[fire_test] bullet_count +{} (total {}) bullet_speed={:.1f}", delta, total_shots,
        gs.bullet_speed);
    }

    // 约 50Hz 推给 Plotter，方便在 PlotJuggler/Foxglove 里看开火时序
    if (tools::delta_time(now, last_plot) >= 0.02) {
      last_plot = now;
      nlohmann::json data;
      data["t"] = tools::delta_time(now, t0);
      data["shoot"] = want_fire ? 1 : 0;
      data["bullet_count"] = static_cast<int>(gs.bullet_count);
      data["bullet_speed"] = gs.bullet_speed;
      plotter.plot(data);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // ~100Hz
  }

  // 退出前连发几帧 mode=0（不控制），让电控回到安全状态
  for (int i = 0; i < 3; ++i) {
    io::VisionToGimbal stop{};
    stop.mode = 0;
    stop.yaw = hold_yaw;
    stop.pitch = hold_pitch;
    gimbal.send(stop);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  gs = gimbal.state();
  const double avg = bursts_started > 0 ? static_cast<double>(total_shots) / bursts_started : 0.0;
  tools::logger()->info(
    "[fire_test] 结束: bursts={} 累计 bullet_count 增量={} 平均 {:.1f} 发/burst", bursts_started,
    total_shots, avg);
  if (total_shots == 0) {
    tools::logger()->warn(
      "[fire_test] bullet_count 全程没有增长：下位机未执行开火。"
      "请检查电控 mode=2 解析、发射机构供电、弹丸与摩擦轮状态。");
  }
  return 0;
}
