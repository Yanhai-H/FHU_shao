/// 把 sp_vision_25 的 YOLO 自瞄接入 rm_aim_sim（Fangzheng_26）仿真的客户端。
///
/// 数据流：
///   /dev/shm/rm_aim_sim_<channel>/frame-*.raw  (RGB)
///        -> cv::Mat BGR -> YOLO.detect -> Solver(PnP) -> Tracker(EKF) -> Aimer
///        -> command.json {yaw,pitch,fire} -> 仿真云台
///
/// 与协议（docs/protocol.md）的对应关系：
///   state.json   读 publisher_id / session_id / ipc.enabled / weapon.speed / stats
///   request.json 发取图请求（request_id 唯一），frame.json 匹配后读 frame-<id>.raw
///   command.json 原子写入；seq 严格递增；control/fire 必须是 JSON 布尔
///   vision.json  额外写给 Foxglove 桥接：识别到的装甲数量与距离（非协议必需）
///
/// 用法：
///   ./build/rm_aim_sim_test --config-path=configs/rm_aim_sim.yaml
///   ./build/rm_aim_sim_test --channel=team_b --no-fire --no-display
#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/tuning.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace std::chrono_literals;

namespace
{
constexpr double kRad2Deg = 57.29577951308232;

const std::string keys =
  "{help h usage ? |                   | 输出命令行参数说明 }"
  "{channel        | default           | 仿真 IPC 通道         }"
  "{config-path c  | configs/rm_aim_sim.yaml | yaml 配置文件路径 }"
  "{no-fire        |                   | 只瞄不打              }"
  "{no-display     |                   | 不打开可视化窗口      }"
  "{no-tuning      |                   | 忽略 tuning.json 调参 }"
  "{duration       | 0.0               | 运行秒数，0 为一直跑  }"
  "{timeout        | 10                | 等待仿真通道出现的秒数 }";

json read_json(const fs::path & path)
{
  std::ifstream in(path);
  if (!in) return json::object();
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (text.empty() || text.size() > 65536) return json::object();
  try {
    return json::parse(text);
  } catch (const std::exception &) {
    return json::object();
  }
}

// 协议要求：先写临时文件，再原子 rename，读取端只会看到完整的旧值或新值
bool write_json(const fs::path & dir, const std::string & name, const json & value)
{
  auto temporary = dir / (name + ".spvis.tmp");
  {
    std::ofstream out(temporary, std::ios::trunc);
    if (!out) return false;
    out << value.dump();
    out.flush();
  }
  std::error_code ec;
  fs::rename(temporary, dir / name, ec);
  return !ec;
}

bool read_raw(const fs::path & path, size_t bytes, std::vector<uchar> & buffer)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  buffer.resize(bytes);
  in.read(reinterpret_cast<char *>(buffer.data()), static_cast<std::streamsize>(bytes));
  return in.gcount() == static_cast<std::streamsize>(bytes);
}

// ---- Foxglove 调参：tuning.json -> auto_aim::tuning() ----

double pick(const json & t, const char * key, double fallback, double lo, double hi)
{
  if (!t.contains(key) || !t[key].is_number()) return fallback;
  return std::clamp(t[key].get<double>(), lo, hi);
}

void apply_tuning(const json & t)
{
  auto & tn = auto_aim::tuning();
  tn.accel_var = pick(t, "ekf_accel_var", tn.accel_var, 1.0, 1e4);
  tn.angular_accel_var = pick(t, "ekf_angular_var", tn.angular_accel_var, 1.0, 1e4);
  tn.meas_scale = pick(t, "ekf_meas_scale", tn.meas_scale, 0.05, 20.0);
  tn.yolo_conf = pick(t, "yolo_conf", tn.yolo_conf, -1.0, 1.0);
  tn.min_detect_count = static_cast<int>(pick(t, "min_detect_count", tn.min_detect_count, -1, 50));
  tn.max_temp_lost = static_cast<int>(pick(t, "max_temp_lost", tn.max_temp_lost, -1, 500));
  tn.delay_time = pick(t, "delay_time", tn.delay_time, -1.0, 1.0);
  tn.yaw_offset_deg = pick(t, "yaw_offset_deg", tn.yaw_offset_deg, -10.0, 10.0);
  tn.pitch_offset_deg = pick(t, "pitch_offset_deg", tn.pitch_offset_deg, -10.0, 10.0);
  tn.shoot_gate_deg = pick(t, "shoot_gate_deg", tn.shoot_gate_deg, 0.05, 30.0);
  tn.revision++;
  // <0 表示沿用 yaml 里的值，日志里直接标出来，避免误读成"真的设成 -1"
  const auto num = [](double v, const char * unit, int precision) {
    if (v < 0) return std::string("yaml");
    return fmt::format("{:.{}f}{}", v, precision, unit);
  };
  tools::logger()->info(
    "[tune] 卡尔曼 v1={:.0f} v2={:.0f} R×{:.2f} | 延迟={} 偏角 yaw{:.2f}° pitch{:.2f}° | "
    "检测 conf={} min_detect={} max_lost={} | 开火门限={:.1f}°",
    tn.accel_var, tn.angular_accel_var, tn.meas_scale, num(tn.delay_time, "s", 2),
    tn.yaw_offset_deg, tn.pitch_offset_deg, num(tn.yolo_conf, "", 2),
    num(tn.min_detect_count, "", 0), num(tn.max_temp_lost, "", 0), tn.shoot_gate_deg);
}

std::string slurp(const fs::path & path)
{
  std::ifstream in(path);
  if (!in) return {};
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (text.size() > 65536) return {};
  return text;
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto channel = cli.get<std::string>("channel");
  const auto config_path = cli.get<std::string>("config-path");
  const bool allow_fire = !cli.has("no-fire");
  const bool display = !cli.has("no-display");
  const bool use_tuning = !cli.has("no-tuning");
  const double duration = cli.get<double>("duration");
  const int wait_seconds = cli.get<int>("timeout");

  const fs::path dir = fs::path("/dev/shm/rm_aim_sim_" + channel);

  // 1) 等仿真建立通道
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(wait_seconds);
  while (!fs::is_directory(dir)) {
    if (std::chrono::steady_clock::now() > deadline) {
      tools::logger()->error("[sim] 找不到 {} ，先启动仿真：./run.sh -- --remote", dir.string());
      return 1;
    }
    std::this_thread::sleep_for(50ms);
  }

  // 2) 独占客户端锁（同通道只允许一个控制端）
  int lock_fd = ::open((dir / "client.lock").c_str(), O_CREAT | O_RDWR, 0600);
  if (lock_fd < 0) {
    tools::logger()->error("[sim] 无法打开 client.lock");
    return 1;
  }
  if (::flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
    tools::logger()->error("[sim] 通道 {} 已被其它客户端占用，先关掉它或用 --channel 换通道", channel);
    ::close(lock_fd);
    return 1;
  }

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Aimer aimer(config_path);
  auto tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);

  tools::logger()->info("[sim] 已连接 {} | 配置 {}", dir.string(), config_path);
  tools::logger()->info("[sim] 等 state.ipc.enabled=true（界面开关或 --remote）；开火={}",
                        allow_fire ? "允许" : "禁止");

  auto wall_start = std::chrono::steady_clock::now();
  auto base_time = wall_start;  // sim_time 与 steady_clock 的对齐基准
  std::string session, publisher;
  long long sequence = 0;
  int request_counter = 0;
  int frame_index = 0;
  double last_yaw = 0;
  bool warned_disabled = false;
  int stable_frames = 0;  // 连续满足开火门限的帧数，写进 vision.json 给 Foxglove 看
  auto next_report = wall_start + 1s;

  json last_state = json::object();
  std::vector<uchar> buffer;
  cv::Mat bgr;

  // Foxglove 调参文件（桥接写入）：内容变化才重新应用
  const fs::path tuning_path = dir / "tuning.json";
  std::string tuning_text;
  auto next_tuning = std::chrono::steady_clock::now();
  if (use_tuning) {
    auto text = slurp(tuning_path);
    if (!text.empty()) {
      try {
        apply_tuning(json::parse(text));
        tuning_text = text;
      } catch (const std::exception &) {
        tools::logger()->warn("[tune] tuning.json 解析失败，忽略");
      }
    }
  }

  while (true) {
    const auto now = std::chrono::steady_clock::now();
    if (duration > 0 && tools::delta_time(now, wall_start) > duration) break;

    if (use_tuning && now >= next_tuning) {
      next_tuning = now + 200ms;
      auto text = slurp(tuning_path);
      if (!text.empty() && text != tuning_text) {
        try {
          apply_tuning(json::parse(text));
          tuning_text = text;
        } catch (const std::exception &) {
        }
      }
    }

    json state = read_json(dir / "state.json");
    if (state.value("protocol", "") != "rm_aim_sim/2") {
      std::this_thread::sleep_for(5ms);
      continue;
    }
    last_state = state;
    const auto new_publisher = state["publisher_id"].get<std::string>();
    const auto new_session = state["session_id"].get<std::string>();

    // 会话变化（重置/暂停恢复/外部控制开关）：清空旧目标、重建时间基与跟踪器
    if (new_session != session) {
      session = new_session;
      sequence = state["ipc"].value("last_seq", -1LL);
      frame_index = 0;
      tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);
      base_time = now - std::chrono::microseconds(static_cast<long long>(
                         state.value("sim_time", 0.0) * 1e6));
      tools::logger()->info("[sim] 新会话 {}，跟踪器已重置", session);
    }
    if (new_publisher != publisher) {
      if (!publisher.empty()) tools::logger()->warn("[sim] 仿真进程重启，重新握手");
      publisher = new_publisher;
    }

    if (!state["ipc"]["enabled"].get<bool>()) {
      if (!warned_disabled) {
        tools::logger()->warn("[sim] 外部控制未开启：勾选“本机自瞄控制”或用 --remote 启动");
        warned_disabled = true;
      }
      std::this_thread::sleep_for(100ms);
      continue;
    }
    warned_disabled = false;

    // 3) 取图：先发唯一 request_id，再等 frame.json 匹配
    const std::string request_id = fmt::format("spvis-{}", ++request_counter);
    if (!write_json(
          dir, "request.json", {{"publisher_id", publisher}, {"request_id", request_id}})) {
      std::this_thread::sleep_for(10ms);
      continue;
    }

    json frame = json::object();
    auto frame_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < frame_deadline) {
      frame = read_json(dir / "frame.json");
      if (frame.value("request_id", "") == request_id) break;
      std::this_thread::sleep_for(1ms);
    }
    if (frame.value("request_id", "") != request_id) {
      tools::logger()->warn(
        "[sim] 取图超时，停控（请求 {}，frame.json 里是 '{}'，{} 字节）", request_id,
        frame.value("request_id", "<无>"), fs::exists(dir / "frame.json")
                                                ? fs::file_size(dir / "frame.json")
                                                : 0);
      write_json(
        dir, "command.json",
        {{"protocol", "rm_aim_sim/2"}, {"type", "command"}, {"session_id", session},
         {"publisher_id", publisher}, {"seq", ++sequence}, {"control", false}, {"fire", false},
         {"yaw", last_yaw}, {"pitch", 0.0}});
      continue;
    }

    const auto & camera = frame["camera"];
    const int width = camera["width"].get<int>();
    const int height = camera["height"].get<int>();
    const int channels = frame["encoding"] == "rgb8" ? 3 : 4;
    const size_t image_bytes = frame["image_bytes"].get<size_t>();
    const auto frame_file = dir / frame["frame_file"].get<std::string>();
    if (!read_raw(frame_file, image_bytes, buffer)) {
      tools::logger()->warn("[sim] 读像素失败：{}", frame_file.string());
      continue;
    }
    cv::Mat rgb(height, width, CV_8UC(channels), buffer.data());
    cv::cvtColor(rgb, bgr, channels == 3 ? cv::COLOR_RGB2BGR : cv::COLOR_RGBA2BGR);

    // 4) 用该帧采样时刻的姿态与仿真时间，不能用最新状态覆盖
    const auto & pose = frame.contains("gimbal") ? frame["gimbal"] : state["gimbal"];
    const auto & q = pose["quaternion_wxyz"];  // w,x,y,z
    solver.set_R_gimbal2world(Eigen::Quaterniond(q[0], q[1], q[2], q[3]));

    const double sim_time = frame["sim_time"].get<double>();
    const auto stamp =
      base_time + std::chrono::microseconds(static_cast<long long>(sim_time * 1e6));

    // 5) 自瞄核心
    const auto t_yolo0 = std::chrono::steady_clock::now();
    auto armors = yolo.detect(bgr, frame_index++);
    auto targets = tracker->track(armors, stamp);
    const double bullet_speed = state["weapon"]["speed"].get<double>();
    auto command = aimer.aim(targets, stamp, bullet_speed, false);

    bool shoot = command.shoot;
    if (
      !targets.empty() && aimer.debug_aim_point.valid &&
      std::abs(command.yaw - last_yaw) * 57.3 < auto_aim::tuning().shoot_gate_deg)
      shoot = true;

    // 6) 下发指令
    json packet = {
      {"protocol", "rm_aim_sim/2"}, {"type", "command"}, {"session_id", session},
      {"publisher_id", publisher},  {"seq", ++sequence}, {"control", command.control},
      {"fire", allow_fire && shoot}, {"yaw", command.yaw}, {"pitch", command.pitch}};
    write_json(dir, "command.json", packet);
    if (command.control) last_yaw = command.yaw;

    // 6.5) 把识别结果写给 Foxglove 桥接（vision.json，协议之外的可选文件）。
    //      桥接读它，在三维场景和相机画面上标出"识别到的装甲板距离"，
    //      和仿真真值对比就能看出测距误差。写失败不影响控制。
    const double gimbal_yaw = pose.value("yaw", 0.0);
    const double gimbal_pitch = pose.value("pitch", 0.0);
    double cmd_err = 0.0;
    if (command.control) {
      double dyaw = std::remainder(command.yaw - gimbal_yaw, 2 * M_PI);
      cmd_err = std::max(std::abs(dyaw), std::abs(command.pitch - gimbal_pitch));
    }
    const bool within_gate = cmd_err * kRad2Deg < auto_aim::tuning().shoot_gate_deg;
    if (command.control && within_gate) {
      ++stable_frames;
    } else {
      stable_frames = 0;
    }
    const bool aiming = command.control && aimer.debug_aim_point.valid;

    json vision = {
      {"source", "sp_vision"},
      {"sim_time", sim_time},
      {"tracking", aiming},
      {"detected_armors", static_cast<int>(armors.size())},
      {"armor_distance_m", 0.0},
      {"target_distance_m", 0.0},
      {"armor_yaw_deg", 0.0},
      {"aim_yaw_deg", aiming ? command.yaw * kRad2Deg : 0.0},
      {"aim_pitch_deg", aiming ? command.pitch * kRad2Deg : 0.0},
      {"gimbal_yaw_deg", gimbal_yaw * kRad2Deg},
      {"gimbal_pitch_deg", gimbal_pitch * kRad2Deg},
      {"error_deg", cmd_err * kRad2Deg},
      {"stable", stable_frames},
      {"fired", static_cast<int>(last_state["stats"].value("fired", 0.0))},
    };
    if (aiming) {
      // "识别到的那块板"：对检测结果单独做一次 PnP 取**测量**距离（不含提前量），
      // 这样和仿真真值才是同一口径。拷贝一份是为了不影响 tracker 内部状态。
      const Eigen::Vector3d aim_xyz = aimer.debug_aim_point.xyza.head(3);
      double best_dist = -1.0, best_yaw = 0.0, best_err = 1e9;
      for (auto armor : armors) {
        solver.solve(armor);
        const double dist = armor.xyz_in_world.norm();
        if (!std::isfinite(dist) || dist < 0.1) continue;
        const double err = (armor.xyz_in_world - aim_xyz).norm();
        if (err < best_err) {
          best_err = err;
          best_dist = dist;
          best_yaw = armor.ypr_in_world[0];
        }
      }
      if (best_dist > 0) {
        vision["armor_distance_m"] = best_dist;
        vision["target_distance_m"] = best_dist;
        vision["armor_yaw_deg"] = best_yaw * kRad2Deg;
      } else {
        // 只有预测、这一帧没检测到：退回瞄准点（xyza = x,y,z,装甲朝向）
        vision["armor_distance_m"] = aim_xyz.norm();
        vision["target_distance_m"] = aim_xyz.norm();
        vision["armor_yaw_deg"] = aimer.debug_aim_point.xyza[3] * kRad2Deg;
      }
    }
    write_json(dir, "vision.json", vision);

    // 7) 状态与可视化
    if (display) {
      tools::draw_text(
        bgr, fmt::format("armor={} cmd={:.2f},{:.2f} shoot={}", armors.size(),
                         command.yaw * 57.3, command.pitch * 57.3, shoot),
        {10, 40}, {0, 255, 0});
      cv::imshow("sp_vision_25 @ rm_aim_sim", bgr);
      if (cv::waitKey(1) == 'q') break;
    }

    const auto now2 = std::chrono::steady_clock::now();
    if (now2 >= next_report) {
      const auto & stats = last_state["stats"];
      tools::logger()->info(
        "[sim] t={:.2f} armor={} target={} cmd=({:.2f},{:.2f}) yolo={:.1f}ms | "
        "fired={} hit={} resolved={} rate={:.1f}%",
        sim_time, armors.size(), targets.size(), command.yaw * 57.3, command.pitch * 57.3,
        tools::delta_time(now2, t_yolo0) * 1e3, static_cast<int>(stats["fired"].get<double>()),
        static_cast<int>(stats["hit"].get<double>()),
        static_cast<int>(stats["resolved"].get<double>()),
        stats["hit_rate"].get<double>() * 100);
      next_report = now2 + 1s;
    }
  }

  // 退出时尽力停控停火
  write_json(
    dir, "command.json",
    {{"protocol", "rm_aim_sim/2"}, {"type", "command"}, {"session_id", session},
     {"publisher_id", publisher}, {"seq", ++sequence}, {"control", false}, {"fire", false},
     {"yaw", last_yaw}, {"pitch", 0.0}});
  ::flock(lock_fd, LOCK_UN);
  ::close(lock_fd);
  tools::logger()->info("[sim] 已退出并停控");
  return 0;
}
