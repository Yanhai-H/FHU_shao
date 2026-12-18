/// 哨兵 · ROS2 + 串口主程序（功能12）
///
/// 在 src/sentry_noros.cpp（功能5/14 的纯视觉串口版）基础上：
///   1. 接入仓库预留的 io::ROS2 接口（io/ros2/）：
///        - 订阅 "enemy_status"（sp_msgs/EnemyStatusMsg）→ decider.get_invincible_armor()
///          过滤无敌状态机器人；订阅 "autoaim_target"（sp_msgs/AutoaimTargetMsg）
///          → decider.get_auto_aim_target() 只保留导航指定的自瞄目标；
///        - 发布 "auto_aim_target_pos"（std_msgs/String "x,y,z,w"）给导航；
///   2. 串口通信固定为：
///        - 上行 43 B 'S','P' GimbalToVision（电控 → 视觉，io::Gimbal 读线程解析）；
///        - 下行 38 B 'S','X' VisionNavFrame（云台 + 导航合并帧，gimbal->send_combined）。
///      不再发 29 B 'S','P' / 13 B 'S','N'（若需回退，control.json 的 frame_mode="legacy"）。
///   3. 导航速度指令仍由 UDP（--nav-port，默认 9877）进入，来源是功能12 的
///      foxglove_sentry.py 导航规划器（HTML 选点 → 规划 → 20Hz 下发）；
///   4. 其余（相机、YOLO、EKF、Aimer、Shooter、control.json 热更新、UDP JSON/JPEG 输出、
///      3D 场景数据、降级占位图）与 sentry_noros 一致。
///
/// 编译：需 ROS2 环境（rclcpp/std_msgs/sp_msgs）：
///   cmake -DSP_ENABLE_ROS2=ON .. && make sentry_ros2 -j4
/// 无 sp_msgs 时该目标会被 CMake 跳过（见顶层 CMakeLists.txt 的 ROS 门控块）。

#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/tuning.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;
namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml      | 位置参数，yaml 配置路径}"
  "{gui            |                          | 打开本地窗口（需要 DISPLAY）}"
  "{no-serial      |                          | 不打开串口，用虚拟云台}"
  "{no-camera      |                          | 不打开相机，用占位图}"
  "{img-port       | 9874                     | 原图 JPEG 的 UDP 端口}"
  "{ann-port       | 9875                     | 标注图 JPEG 的 UDP 端口}"
  "{nav-port       | 9877                     | 底盘导航指令 UDP 端口（0=不接收，也就不发导航帧）}"
  "{control        | _run/control.json        | 调参/控制文件，热更新}";

// ---------------------------------------------------------------- 共享状态

struct Shared
{
  std::mutex m;

  cv::Mat img;
  std::chrono::steady_clock::time_point img_t;
  uint64_t img_seq = 0;

  Eigen::Quaterniond q{1, 0, 0, 0};
  std::chrono::steady_clock::time_point q_t;
  uint64_t q_seq = 0;
  double rx_hz = 0;

  io::GimbalState gs;
  io::GimbalMode mode = io::GimbalMode::IDLE;
};

/// 相机取帧线程：read() 在无相机时会一直阻塞，所以必须放在独立线程里，
/// 主循环只取"最新且有更新"的帧，取不到就用占位图继续。
///
/// 注意不能 detach：detach 的线程在 main 返回后仍然引用已析构的 this / 相机对象，
/// 而且它会永久卡在 queue_.pop() 里。实测现象就是 **Ctrl+C 之后进程退不掉**
/// （必须 SIGKILL），日志却已经打完 "HikRobot destructed"。
/// 所以这里改成：可中断的 try_read(timeout) + 析构时 join。
class CameraWorker
{
public:
  explicit CameraWorker(std::shared_ptr<io::Camera> cam, Shared & sh) : cam_(std::move(cam)), sh_(sh)
  {
    thread_ = std::thread([this] {
      while (!quit_) {
        cv::Mat img;
        std::chrono::steady_clock::time_point t;
        // 100ms 超时：没帧就回到循环顶看 quit_，这样退出最多等 100ms
        if (!cam_->try_read(img, t, 100)) continue;
        if (img.empty()) continue;
        std::lock_guard<std::mutex> lock(sh_.m);
        sh_.img = img;
        sh_.img_t = t;
        sh_.img_seq++;
      }
    });
  }

  ~CameraWorker()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
  }

  CameraWorker(const CameraWorker &) = delete;
  CameraWorker & operator=(const CameraWorker &) = delete;

private:
  std::shared_ptr<io::Camera> cam_;
  Shared & sh_;
  std::atomic<bool> quit_{false};
  std::thread thread_;
};

/// 串口读线程：q(t) 内部会阻塞等队列，没数据时整条线程卡住，
/// 主循环靠"多久没更新"判断链路是否还活着。
/// 同样不能 detach，理由见 CameraWorker。
class GimbalWorker
{
public:
  GimbalWorker(std::shared_ptr<io::Gimbal> g, Shared & sh) : g_(std::move(g)), sh_(sh)
  {
    thread_ = std::thread([this] {
      int n = 0;
      auto t_win = std::chrono::steady_clock::now();
      while (!quit_) {
        auto now = std::chrono::steady_clock::now();

        Eigen::Quaterniond q;
        if (!g_->try_q(q, now, 100)) continue;

        auto gs = g_->state();
        auto mode = g_->mode();

        n++;
        auto dt = tools::delta_time(now, t_win);
        double hz = 0;
        if (dt >= 1.0) {
          hz = n / dt;
          n = 0;
          t_win = now;
        }

        std::lock_guard<std::mutex> lock(sh_.m);
        sh_.q = q;
        sh_.q_t = now;
        sh_.q_seq++;
        sh_.gs = gs;
        sh_.mode = mode;
        if (hz > 0) sh_.rx_hz = hz;
      }
    });
  }

  ~GimbalWorker()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
  }

  GimbalWorker(const GimbalWorker &) = delete;
  GimbalWorker & operator=(const GimbalWorker &) = delete;

private:
  std::shared_ptr<io::Gimbal> g_;
  Shared & sh_;
  std::atomic<bool> quit_{false};
  std::thread thread_;
};

// ---------------------------------------------------------------- 导航指令入口

/// 底盘导航指令（UDP 9877）。来源是 Python 侧的雷达 A*（lidar_bridge 的 NavSender），
/// 但**串口只有 C++ 这一个持有者**，所以必须由这里转成 13 B 的 'S','N' 帧下发，
/// 不能让 Python 再开一次 /dev/gimbal（会直接抢不到串口）。
///
/// 这里只做三件事：收、判新鲜、交给主循环去限幅和发送。
/// 不做控制律，也不缓存历史——永远只认最新一条。
class NavLink
{
public:
  struct Cmd
  {
    uint8_t mode = 0;   // 0 停车 1 正常 2 急停
    float vx = 0;
    float wz = 0;
    uint32_t seq = 0;
    bool ever = false;
    std::chrono::steady_clock::time_point t;
  };

  explicit NavLink(int port)
  {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      tools::logger()->warn("[nav] socket 创建失败，导航帧不会下发");
      return;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(uint16_t(port));
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      tools::logger()->warn("[nav] 绑定 UDP {} 失败（被占用？），导航帧不会下发", port);
      ::close(fd_);
      fd_ = -1;
      return;
    }
    port_ = port;
    thread_ = std::thread([this] { loop(); });
    tools::logger()->info("[nav] 导航指令入口 UDP {} 已开（{{\"mode\":1,\"vx\":0.4,\"wz\":0.2}}）", port);
  }

  ~NavLink()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) ::close(fd_);
  }

  NavLink(const NavLink &) = delete;
  NavLink & operator=(const NavLink &) = delete;

  bool ok() const { return fd_ >= 0; }
  uint64_t packets() const { return packets_.load(); }

  Cmd latest()
  {
    std::lock_guard<std::mutex> lock(m_);
    return cmd_;
  }

private:
  void loop()
  {
    while (!quit_) {
      fd_set fds;
      FD_ZERO(&fds);
      FD_SET(fd_, &fds);
      timeval tv{0, 100000};  // 100 ms
      int n = ::select(fd_ + 1, &fds, nullptr, nullptr, &tv);
      if (n <= 0) continue;

      char buf[512];
      ssize_t len = ::recvfrom(fd_, buf, sizeof(buf) - 1, 0, nullptr, nullptr);
      if (len <= 0) continue;
      buf[len] = '\0';
      packets_++;

      json j;
      try {
        j = json::parse(buf);
      } catch (...) {
        tools::logger()->warn("[nav] 指令不是合法 JSON，丢弃：{}", buf);
        continue;
      }
      if (!j.is_object()) continue;

      Cmd c;
      c.mode = uint8_t(std::clamp(j.value("mode", 1), 0, 2));
      c.vx = float(j.value("vx", 0.0));
      c.wz = float(j.value("wz", 0.0));
      c.seq = j.value("seq", 0u);
      c.ever = true;
      c.t = std::chrono::steady_clock::now();
      {
        std::lock_guard<std::mutex> lock(m_);
        cmd_ = c;
      }
    }
  }

  int fd_ = -1;
  int port_ = 0;
  std::mutex m_;
  Cmd cmd_;
  std::atomic<bool> quit_{false};
  std::atomic<uint64_t> packets_{0};
  std::thread thread_;
};

// ---------------------------------------------------------------- 图像发送

/// UDP 分片发 JPEG。头 12 字节：'I','M','G','1' + frame_id(u32) + seq(u16) + total(u16)
class ImageSender
{
public:
  explicit ImageSender(uint16_t port)
  {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    std::memset(&dst_, 0, sizeof(dst_));
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons(port);
    dst_.sin_addr.s_addr = inet_addr("127.0.0.1");
  }

  ~ImageSender() { if (fd_ >= 0) ::close(fd_); }

  void send(const cv::Mat & bgr, uint32_t fid, int quality, int max_side)
  {
    if (bgr.empty()) return;
    cv::Mat small = bgr;
    if (max_side > 0) {
      int big = std::max(bgr.cols, bgr.rows);
      if (big > max_side) {
        double s = double(max_side) / big;
        cv::resize(bgr, small, cv::Size(), s, s, cv::INTER_AREA);
      }
    }

    std::vector<uchar> buf;
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, quality};
    if (!cv::imencode(".jpg", small, buf, params)) return;

    const size_t chunk = 1200;
    uint16_t total = uint16_t((buf.size() + chunk - 1) / chunk);
    for (uint16_t i = 0; i < total; i++) {
      size_t off = size_t(i) * chunk;
      size_t len = std::min(chunk, buf.size() - off);
      unsigned char pkt[12 + 1200];
      pkt[0] = 'I'; pkt[1] = 'M'; pkt[2] = 'G'; pkt[3] = '1';
      uint32_t f = htonl(fid);
      uint16_t s = htons(i), t = htons(total);
      std::memcpy(pkt + 4, &f, 4);
      std::memcpy(pkt + 8, &s, 2);
      std::memcpy(pkt + 10, &t, 2);
      std::memcpy(pkt + 12, buf.data() + off, len);
      ::sendto(fd_, pkt, 12 + len, 0, reinterpret_cast<sockaddr *>(&dst_), sizeof(dst_));
    }
  }

private:
  int fd_ = -1;
  sockaddr_in dst_{};
};

// ---------------------------------------------------------------- 控制/调参

struct Control
{
  // 算法（转发到 auto_aim::tuning()）
  double yolo_conf = -1;
  double ekf_accel_var = 100;
  double ekf_angular_var = 400;
  double ekf_meas_scale = 1;
  int min_detect_count = -1;
  int max_temp_lost = -1;
  double delay_time = -1;
  double yaw_offset_deg = 0;
  double pitch_offset_deg = 0;
  double shoot_gate_deg = 2;

  // 相机
  double exposure_ms = -1;
  double gain = -1;
  // 功能13：相机 USB 传输上限（MB/s）/ 帧率上限（fps）
  //   -1 = 不改（沿用 yaml 初始值），0 = 最大（关闭吞吐限制 / 自动最大帧率），>0 = 指定值
  double cam_throughput_mbs = -1;
  double cam_max_fps = -1;
  // 功能13：相机 ROI 分辨率（只支持 ROI 裁切的后端，如海康）
  //   -1 = 不改（沿用 yaml 的 usb_roi_width/height 或相机当前值），
  //   0 = 该维全幅，>0 = 指定宽高（居中裁切；帧率随行数减少而提高）
  int cam_roi_w = -1;
  int cam_roi_h = -1;

  // 运行
  int mode_override = -1;   // -1 跟随电控，0/1 强制
  bool fire_enable = true;
  double bullet_speed_sim = 22;
  double sim_yaw_deg = 0;
  double sim_pitch_deg = 0;
  bool sim_sweep = false;
  double img_fps = 15;
  int jpeg_quality = 70;
  int img_max_side = 800;
  bool publish_images = true;

  // 导航（38 B 'S','X' 合并帧的导航字段，与云台同一个包）
  bool nav_enable = true;      // false = 导航字段恒 0 停车（云台照发）
  double nav_max_vx = 1.2;     // 前进速度限幅 m/s
  double nav_max_wz = 2.0;     // 转向角速度限幅 rad/s
  double nav_timeout_ms = 500; // 超时没新指令 → 发 mode=0 停车（不是继续走旧值）
  double nav_rate_hz = 20.0;   // 合并帧下发频率（同时决定云台下发频率）

  // 帧模式：功能12 默认就是合并帧（38 B 'S','X'），这里保留 legacy 仅作电控回退开关：
  //   "merged" 强制合并（默认）；"auto" 同 merged；"legacy" 回退 29 B 'S','P' + 13 B 'S','N'
  std::string frame_mode = "merged";

  // ROS2 接口开关（control.json 可热改）：false = 不调 ros2 接口（订阅不生效、不发目标）
  bool ros2_enable = true;

  // 功能13.1：control.json 的 "yaml" 段覆盖项数量（只用于日志）
  int yaml_override_count = 0;
};

double pick(const json & j, const char * k, double fallback)
{
  if (!j.contains(k) || !j[k].is_number()) return fallback;
  return j[k].get<double>();
}

std::string slurp(const fs::path & p)
{
  std::ifstream in(p);
  if (!in) return {};
  std::string s((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (s.size() > 1 << 20) return {};
  return s;
}

/// 解析 control.json；返回 true 表示生效
bool apply_control(const std::string & text, Control & c, bool log_it)
{
  json j;
  try {
    j = json::parse(text);
  } catch (...) {
    tools::logger()->warn("[ctl] control.json 解析失败，忽略本次修改");
    return false;
  }

  c.yolo_conf = std::clamp(pick(j, "yolo_conf", c.yolo_conf), -1.0, 1.0);
  c.ekf_accel_var = std::clamp(pick(j, "ekf_accel_var", c.ekf_accel_var), 1.0, 1e4);
  c.ekf_angular_var = std::clamp(pick(j, "ekf_angular_var", c.ekf_angular_var), 1.0, 1e4);
  c.ekf_meas_scale = std::clamp(pick(j, "ekf_meas_scale", c.ekf_meas_scale), 0.05, 20.0);
  c.min_detect_count = int(std::clamp(pick(j, "min_detect_count", c.min_detect_count), -1.0, 50.0));
  c.max_temp_lost = int(std::clamp(pick(j, "max_temp_lost", c.max_temp_lost), -1.0, 500.0));
  c.delay_time = std::clamp(pick(j, "delay_time", c.delay_time), -1.0, 1.0);
  c.yaw_offset_deg = std::clamp(pick(j, "yaw_offset_deg", c.yaw_offset_deg), -10.0, 10.0);
  c.pitch_offset_deg = std::clamp(pick(j, "pitch_offset_deg", c.pitch_offset_deg), -10.0, 10.0);
  c.shoot_gate_deg = std::clamp(pick(j, "shoot_gate_deg", c.shoot_gate_deg), 0.05, 30.0);

  c.mode_override = int(pick(j, "mode_override", c.mode_override));
  c.fire_enable = j.value("fire_enable", c.fire_enable);
  c.bullet_speed_sim = std::clamp(pick(j, "bullet_speed_sim", c.bullet_speed_sim), 10.0, 30.0);
  c.sim_yaw_deg = pick(j, "sim_yaw_deg", c.sim_yaw_deg);
  c.sim_pitch_deg = pick(j, "sim_pitch_deg", c.sim_pitch_deg);
  c.sim_sweep = j.value("sim_sweep", c.sim_sweep);
  c.img_fps = std::clamp(pick(j, "img_fps", c.img_fps), 1.0, 60.0);
  c.jpeg_quality = int(std::clamp(pick(j, "jpeg_quality", double(c.jpeg_quality)), 20.0, 95.0));
  c.img_max_side = int(std::clamp(pick(j, "img_max_side", double(c.img_max_side)), 320.0, 1920.0));
  c.publish_images = j.value("publish_images", c.publish_images);

  // 导航帧参数：热改 control.json 就能限速/关掉，不需要重启
  c.nav_enable = j.value("nav_enable", c.nav_enable);
  c.nav_max_vx = std::clamp(pick(j, "nav_max_vx", c.nav_max_vx), 0.05, 3.0);
  c.nav_max_wz = std::clamp(pick(j, "nav_max_wz", c.nav_max_wz), 0.05, 6.0);
  c.nav_timeout_ms = std::clamp(pick(j, "nav_timeout_ms", c.nav_timeout_ms), 50.0, 5000.0);
  c.nav_rate_hz = std::clamp(pick(j, "nav_rate_hz", c.nav_rate_hz), 1.0, 50.0);
  c.frame_mode = j.value("frame_mode", c.frame_mode);
  if (c.frame_mode != "auto" && c.frame_mode != "merged" && c.frame_mode != "legacy") {
    tools::logger()->warn("[nav] frame_mode=\"{}\" 不认识，按 merged 处理", c.frame_mode);
    c.frame_mode = "merged";
  }
  c.ros2_enable = j.value("ros2_enable", c.ros2_enable);

  if (j.contains("camera") && j["camera"].is_object()) {
    c.exposure_ms = pick(j["camera"], "exposure_ms", c.exposure_ms);
    c.gain = pick(j["camera"], "gain", c.gain);
    c.cam_throughput_mbs = pick(j["camera"], "throughput_mbs", c.cam_throughput_mbs);
    c.cam_max_fps = pick(j["camera"], "max_fps", c.cam_max_fps);
    c.cam_roi_w = int(pick(j["camera"], "roi_w", c.cam_roi_w));
    c.cam_roi_h = int(pick(j["camera"], "roi_h", c.cam_roi_h));
  }

  auto & tn = auto_aim::tuning();
  tn.accel_var = c.ekf_accel_var;
  tn.angular_accel_var = c.ekf_angular_var;
  tn.meas_scale = c.ekf_meas_scale;
  tn.yolo_conf = c.yolo_conf;
  tn.min_detect_count = c.min_detect_count;
  tn.max_temp_lost = c.max_temp_lost;
  tn.delay_time = c.delay_time;
  tn.yaw_offset_deg = c.yaw_offset_deg;
  tn.pitch_offset_deg = c.pitch_offset_deg;
  tn.shoot_gate_deg = c.shoot_gate_deg;
  tn.revision++;
  // ---- 功能13.1：yaml 参数热覆盖（control.json 的 "yaml" 段）----
  // 语义：每次解析先清空覆盖，再按 "yaml" 对象里出现的键覆盖；
  //       从 control.json 删掉某键 = 恢复启动时从 yaml 读到的值。
  //       类型不符/未知键一律忽略（不让 nlohmann 抛 type_error 崩进程）。
  tn.reset_yaml_overrides();
  if (j.contains("yaml") && j["yaml"].is_object()) {
    const auto & y = j["yaml"];
    auto yd = [&](const char * k, double & dst) {
      if (y.contains(k) && y[k].is_number()) dst = y[k].get<double>();
    };
    auto yi = [&](const char * k, int & dst) {
      if (y.contains(k) && y[k].is_number()) dst = int(std::llround(y[k].get<double>()));
    };
    auto yb = [&](const char * k, int & dst) {
      if (y.contains(k) && y[k].is_boolean()) dst = y[k].get<bool>() ? 1 : 0;
    };
    yd("threshold", tn.yaml_threshold);
    yb("use_traditional", tn.use_traditional);
    yb("use_roi", tn.use_roi);
    if (y.contains("roi") && y["roi"].is_object()) {
      const auto & r = y["roi"];
      auto ri = [&](const char * k, int & dst) {
        if (r.contains(k) && r[k].is_number()) dst = int(std::llround(r[k].get<double>()));
      };
      ri("x", tn.roi_x);
      ri("y", tn.roi_y);
      ri("width", tn.roi_w);
      ri("height", tn.roi_h);
    }
    yd("max_angle_error", tn.max_angle_error);
    yd("min_lightbar_ratio", tn.min_lightbar_ratio);
    yd("max_lightbar_ratio", tn.max_lightbar_ratio);
    yd("min_lightbar_length", tn.min_lightbar_length);
    yd("min_armor_ratio", tn.min_armor_ratio);
    yd("max_armor_ratio", tn.max_armor_ratio);
    yd("max_side_ratio", tn.max_side_ratio);
    yd("max_rectangular_error", tn.max_rectangular_error);
    yi("outpost_max_temp_lost_count", tn.outpost_max_temp_lost);
    yd("yaw_offset", tn.base_yaw_offset_deg);
    yd("pitch_offset", tn.base_pitch_offset_deg);
    yd("comming_angle", tn.comming_angle);
    yd("leaving_angle", tn.leaving_angle);
    yd("left_yaw_offset", tn.left_yaw_offset_deg);
    yd("right_yaw_offset", tn.right_yaw_offset_deg);
    yd("decision_speed", tn.decision_speed);
    yd("high_speed_delay_time", tn.high_speed_delay_time);
    yd("low_speed_delay_time", tn.low_speed_delay_time);
    yd("first_tolerance", tn.first_tolerance);
    yd("second_tolerance", tn.second_tolerance);
    yd("judge_distance", tn.judge_distance);
    yb("auto_fire", tn.auto_fire);
    if (y.contains("enemy_color") && y["enemy_color"].is_string()) {
      auto s = y["enemy_color"].get<std::string>();
      if (s == "red" || s == "blue") tn.enemy_color = s;
    }
  }
  c.yaml_override_count = (j.contains("yaml") && j["yaml"].is_object()) ? int(j["yaml"].size()) : 0;

  if (log_it) {
    tools::logger()->info(
      "[ctl] conf={:.2f} ekf(v1={:.0f},v2={:.0f},R×{:.2f}) 偏角(yaw{:.2f}°,pitch{:.2f}°) "
      "门限={:.1f}° 模式覆盖={} 开火={} 图像={:.0f}fps/{}q/{}px 相机ROI={}x{} yaml覆盖={}项",
      c.yolo_conf, c.ekf_accel_var, c.ekf_angular_var, c.ekf_meas_scale, c.yaw_offset_deg,
      c.pitch_offset_deg, c.shoot_gate_deg, c.mode_override, c.fire_enable, c.img_fps,
      c.jpeg_quality, c.img_max_side, c.cam_roi_w, c.cam_roi_h, c.yaml_override_count);
  }
  return true;
}

// ---------------------------------------------------------------- 小工具

Eigen::Quaterniond quat_from_ypr(double yaw_rad, double pitch_rad)
{
  Eigen::AngleAxisd rz(yaw_rad, Eigen::Vector3d::UnitZ());
  Eigen::AngleAxisd ry(pitch_rad, Eigen::Vector3d::UnitY());
  return Eigen::Quaterniond(rz * ry).normalized();
}

cv::Mat placeholder(const std::string & line1, const std::string & line2)
{
  cv::Mat img(540, 960, CV_8UC3, cv::Scalar(28, 30, 34));
  cv::putText(img, line1, {40, 240}, cv::FONT_HERSHEY_SIMPLEX, 1.1, {120, 200, 255}, 2, cv::LINE_AA);
  cv::putText(img, line2, {40, 300}, cv::FONT_HERSHEY_SIMPLEX, 0.8, {170, 176, 186}, 2, cv::LINE_AA);
  cv::putText(
    img, "degraded: pipeline keeps running, see /status/* topics", {40, 360},
    cv::FONT_HERSHEY_SIMPLEX, 0.6, {120, 130, 145}, 1, cv::LINE_AA);
  return img;
}

/// 相机 6DoF 位姿（世界系）。世界系原点与云台重合，所以只有旋转 + 安装平移。
///   R_cam2world = R_gimbal2world * R_cam2gimbal
///   t_cam2world = R_gimbal2world * t_cam2gimbal
struct CameraPose
{
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

CameraPose camera_pose(const Eigen::Matrix3d & R_g2w, const fs::path & cfg)
{
  CameraPose out;
  try {
    auto yaml = tools::load(cfg.string());
    Eigen::Matrix3d R_c2g = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_c2g = Eigen::Vector3d::Zero();
    if (yaml["R_camera2gimbal"]) {
      auto v = yaml["R_camera2gimbal"].as<std::vector<double>>();
      if (v.size() == 9) R_c2g << v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8];
    }
    if (yaml["t_camera2gimbal"]) {
      auto v = yaml["t_camera2gimbal"].as<std::vector<double>>();
      if (v.size() == 3) t_c2g << v[0], v[1], v[2];
    }
    out.q = Eigen::Quaterniond(R_g2w * R_c2g).normalized();
    out.t = R_g2w * t_c2g;
  } catch (...) {
  }
  return out;
}

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  if (config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const fs::path cfg(config_path);
  const bool want_gui = cli.has("gui") && std::getenv("DISPLAY") != nullptr;
  const bool no_serial = cli.has("no-serial");
  const bool no_camera = cli.has("no-camera");
  const uint16_t img_port = uint16_t(cli.get<int>("img-port"));
  const uint16_t ann_port = uint16_t(cli.get<int>("ann-port"));
  // ⚠ cv::CommandLineParser 只认 "--key=value"，"--nav-port 9877" 会被解析成 0（空值）。
  //   9 行上面所有带值的选项都一样，start.sh 里必须写成 --nav-port=9877。
  const int nav_port = cli.get<int>("nav-port");
  const fs::path control_path(cli.get<std::string>("control"));

  tools::logger()->info("================ sentry_ros2 ================");
  tools::logger()->info("配置: {}", cfg.string());
  tools::logger()->info("控制: {}", control_path.string());

  // ---- 配置读取
  auto yaml = tools::load(config_path);
  std::string com_port = "/dev/gimbal";
  if (yaml["com_port"]) com_port = yaml["com_port"].as<std::string>();
  const bool com_port_exists = fs::exists(com_port);

  // ---- 组件构造（相机/串口失败都不中断）
  std::shared_ptr<io::Camera> camera;
  if (!no_camera) {
    try {
      camera = std::make_shared<io::Camera>(config_path);
      tools::logger()->info("[camera] 已创建，等待首帧…");
    } catch (const std::exception & e) {
      tools::logger()->warn("[camera] 构造失败: {}，改用占位图", e.what());
    }
  }

  std::shared_ptr<io::Gimbal> gimbal;
  bool serial_ok = false;
  if (!no_serial) {
    if (!com_port_exists) {
      tools::logger()->warn(
        "[serial] {} 不存在，进入虚拟云台模式（可用 control.json 的 sim_yaw_deg 驱动 3D 场景）",
        com_port);
    } else {
      try {
        gimbal = std::make_shared<io::Gimbal>(config_path);
        serial_ok = true;
        tools::logger()->info("[serial] 已打开 {}", com_port);
      } catch (const std::exception & e) {
        tools::logger()->warn("[serial] 打开失败: {}，进入虚拟云台模式", e.what());
      }
    }
  } else {
    tools::logger()->info("[serial] --no-serial，使用虚拟云台");
  }

  // 注意：io::Gimbal 构造函数内部会 exit(1)，所以上面必须先判文件存在；
  // 若串口存在但打不开（被占用等），同样会退出——这是唯一无法降级的点，
  // start.sh 会提前检查占用并在文档里说明。

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  // ---- ROS2 接口（io::ROS2：预留接口，订阅 enemy_status / autoaim_target，发布 auto_aim_target_pos）
  // 注意：
  //   * io::ROS2 构造里会 rclcpp::init()，析构里 rclcpp::shutdown() + join 两个 spin 线程，
  //     必须保证它在 main 结束前析构（用 unique_ptr，晚于 tracker/yolo 析构没问题）。
  //   * Decider 构造会读 configs 里的 image_width/fov_h/... 并加载 YOLO 模型（detector_），
  //     本程序只用到它的过滤/优先级/目标信息接口；构造失败不中断主流程（ros2_ok=false）。
  //   * 订阅接口在队列空时返回空 vector，读取不清队列（队列内最多 1 条、1500ms 无新消息清空）。
  std::unique_ptr<io::ROS2> ros2;
  std::unique_ptr<omniperception::Decider> decider;
  bool ros2_ok = false;
  bool decider_ok = false;
  try {
    ros2 = std::make_unique<io::ROS2>();
    ros2_ok = true;
    tools::logger()->info("[ros2] io::ROS2 已创建（sub: enemy_status, autoaim_target / pub: auto_aim_target_pos）");
  } catch (const std::exception & e) {
    tools::logger()->warn("[ros2] io::ROS2 构造失败: {}（ROS2 功能不可用，其余照常）", e.what());
  }
  try {
    decider = std::make_unique<omniperception::Decider>(config_path);
    decider_ok = true;
    tools::logger()->info("[ros2] Decider 已创建（无敌过滤 / 优先级 / 自瞄目标指定）");
  } catch (const std::exception & e) {
    tools::logger()->warn("[ros2] Decider 构造失败: {}（ros2_enable 将被忽略，按纯视觉处理）", e.what());
  }

  Shared sh;
  std::unique_ptr<CameraWorker> cam_worker;
  std::unique_ptr<GimbalWorker> gimbal_worker;
  if (camera) cam_worker = std::make_unique<CameraWorker>(camera, sh);
  if (gimbal) gimbal_worker = std::make_unique<GimbalWorker>(gimbal, sh);

  tools::Plotter plotter;
  ImageSender sender_raw(img_port);
  ImageSender sender_ann(ann_port);
  // 导航指令入口：**即使没有串口也照建**。
  // 理由：没有硬件时要能验证"Python 有没有把指令发过来、解析对不对"，
  // 建了才能看到 /sentry/nav_packets 在涨；不能因为发不出去就把入口也关了。
  std::unique_ptr<NavLink> nav_link;
  if (nav_port > 0) {
    nav_link = std::make_unique<NavLink>(nav_port);
    if (!nav_link->ok()) nav_link.reset();
    if (!gimbal) tools::logger()->info("[nav] 当前没有串口：只收指令、不发帧（nav_sent 恒 0）");
  }
  tools::Exiter exiter;
  // ---- 控制文件首次加载
  Control ctl;
  std::string ctl_text;
  {
    auto text = slurp(control_path);
    if (!text.empty() && apply_control(text, ctl, true)) ctl_text = text;
  }
  // 功能13：启动时 control.json 里若已经写了相机传输参数，立刻生效一次
  // （循环里只在文本变化时才重新解析，初始值不会触发）
  if (camera && ctl.cam_throughput_mbs >= 0) camera->set_throughput_limit(ctl.cam_throughput_mbs);
  if (camera && ctl.cam_max_fps >= 0) camera->set_max_fps(ctl.cam_max_fps);
  if (camera && (ctl.cam_roi_w >= 0 || ctl.cam_roi_h >= 0))
    camera->set_roi(std::max(0, ctl.cam_roi_w), std::max(0, ctl.cam_roi_h));
  fs::create_directories(control_path.parent_path().empty() ? fs::path(".") : control_path.parent_path());

  tools::logger()->info("================================================");

  // ---- 帧模式：功能12 固定发 38 B 'S','X' 合并帧（云台 + 导航一个包），
  // legacy 仅作电控未改时的回退开关（29 B 'S','P' + 13 B 'S','N' 分开发）
  const bool merged = (ctl.frame_mode != "legacy");
  if (merged && !gimbal) {
    tools::logger()->info("[nav] 帧模式=合并 38 B 'S','X'（当前无串口，只记账不发）");
  } else if (merged) {
    tools::logger()->info(
      "[nav] 帧模式=合并 38 B 'S','X'：云台 + 导航同一个包，%.0f Hz 一次 write"
      "（电控必须已支持 'S','X'；未改前改 control.json 的 frame_mode 为 legacy 回退）",
      ctl.nav_rate_hz);
  } else {
    tools::logger()->info(
      "[nav] 帧模式=分离(legacy)：29 B 'S','P' 云台帧 + 13 B 'S','N' 导航帧，两次 write");
  }
  // 首拍就带导航字段：last_cmd_valid=false 时合并帧不发，需等第一拍视觉跑出云台指令
  tools::logger()->info(
    "[ros2] enable={} decider={}；订阅 enemy_status / autoaim_target，发布 auto_aim_target_pos",
    ctl.ros2_enable ? "ON" : "OFF", decider_ok ? "OK" : "FAIL");

  const auto t0 = std::chrono::steady_clock::now();
  auto last_ctl = t0;
  auto last_img = t0;
  auto last_log = t0;
  auto last_frame_t = t0;
  uint64_t last_img_seq = 0;
  uint32_t frame_id = 0;
  // 下发记账（只在本机记录，不进串口包）：本帧发了没有、发的是哪个 mode、
  // 用的是哪一刻的画面、累计发了多少包
  uint16_t tx_seq = 0;
  int tx_mode = -1;
  double tx_ts_ms = 0;
  bool tx_sent = false;
  double fps = 0;
  int fps_n = 0;
  auto fps_win = t0;
  double yaw_vel_lp = 0;

  // 导航帧记账（同样只在本机记录）：发了几包、下发的到底是什么值、指令多旧
  uint64_t nav_tx_seq = 0;
  int nav_mode_tx = 0;
  double nav_vx_tx = 0;
  double nav_wz_tx = 0;
  double nav_age_ms = -1;   // -1 = 从来没收到过指令
  // "收到什么" 与 "发出什么" 必须分开记：
  //   nav_rx_* = 最近一条 UDP 指令的原始值（未限幅、未做超时判定）；
  //   nav_*_tx = 真正写进串口那一帧的值。
  //   没有串口时两者会不一致（rx 有值、tx 全 0），这不是 bug，是本题的观测点。
  int nav_rx_mode = -1;     // -1 = 没收到过
  double nav_rx_vx = 0;
  double nav_rx_wz = 0;
  bool nav_sent = false;
  // 合并模式专用：本拍算出来的云台指令要留到 5b 段统一发，
  // 这样"云台 15 Hz（跟图像）/ 导航 20 Hz（独立）"两个节拍才能装进同一个包。
  io::VisionToGimbal last_cmd{};
  bool last_cmd_valid = false;
  uint64_t combined_seq = 0;  // 合并帧累计包数（= 真正的串口 write 次数）
  auto next_nav = t0;       // 下次该发导航帧的时刻（独立于图像帧率）

  // ---- ROS2 记账（只在本机记录，供 Foxglove 调试面板看）
  std::vector<int8_t> invincible_ids;     // 最近一次 enemy_status 的 invincible_enemy_ids
  std::vector<int8_t> autoaim_ids;        // 最近一次 autoaim_target 的 target_ids
  uint64_t ros2_enemy_msgs = 0;           // enemy_status 非空读取次数
  uint64_t ros2_autoaim_msgs = 0;         // autoaim_target 非空读取次数
  uint64_t ros2_pub_count = 0;            // 成功发布 auto_aim_target_pos 次数
  uint64_t ros2_pub_nonzero = 0;          // 发布内容非零（有目标）次数
  Eigen::Vector4d ros2_pub_val = Eigen::Vector4d::Zero();
  double ros2_enemy_age_ms = -1;          // 最近一次收到 enemy_status 至今（-1=从未）
  double ros2_autoaim_age_ms = -1;
  double ros2_pub_age_ms = -1;
  auto ros2_t_enemy = t0, ros2_t_autoaim = t0, ros2_t_pub = t0;
  bool ros2_has_enemy = false, ros2_has_autoaim = false, ros2_has_pub = false;
  uint64_t ros2_log_seq = 0;              // 限频打日志用

  while (!exiter.exit()) {
    const auto now = std::chrono::steady_clock::now();

    // ---- 1. 热更新 control.json（200ms 轮询，文本变化才解析）
    if (tools::delta_time(now, last_ctl) >= 0.2) {
      last_ctl = now;
      auto text = slurp(control_path);
      if (!text.empty() && text != ctl_text) {
        if (apply_control(text, ctl, true)) ctl_text = text;
        if (camera && ctl.exposure_ms > 0) camera->set_exposure_ms(ctl.exposure_ms);
        if (camera && ctl.gain > 0) camera->set_gain(ctl.gain);
        if (camera && ctl.cam_throughput_mbs >= 0)
          camera->set_throughput_limit(ctl.cam_throughput_mbs);
        if (camera && ctl.cam_max_fps >= 0) camera->set_max_fps(ctl.cam_max_fps);
        if (camera && (ctl.cam_roi_w >= 0 || ctl.cam_roi_h >= 0))
          camera->set_roi(std::max(0, ctl.cam_roi_w), std::max(0, ctl.cam_roi_h));
      }
    }

    // ---- 2. 取最新帧；超过 0.6s 没有新帧就降级
    cv::Mat img;
    std::chrono::steady_clock::time_point img_t;
    bool got_frame = false;
    {
      std::lock_guard<std::mutex> lock(sh.m);
      if (sh.img_seq != last_img_seq && !sh.img.empty()) {
        last_img_seq = sh.img_seq;
        img = sh.img;
        img_t = sh.img_t;
        got_frame = true;
      }
    }

    // 无新帧时不能阻塞主循环：只把 camera_ok 置 false，用占位图按正常帧率继续推，
    // 否则整条链路（含 UDP JSON 与可视化）会掉到 1Hz 级
    if (!got_frame) {
      const double ph_gap = 1.0 / std::max(5.0, ctl.img_fps);
      if (tools::delta_time(now, last_frame_t) < ph_gap) {
        std::this_thread::sleep_for(2ms);
        continue;
      }
      img = placeholder(
        camera ? "CAMERA OPENING / NO FRAME" : "NO CAMERA",
        camera ? "device present but no frame yet - check USB bandwidth / exposure"
               : "run without --no-camera after plugging the camera");
      img_t = now;
    }
    last_frame_t = now;

    // ---- 3. 取四元数；串口无数据时用模拟云台
    Eigen::Quaterniond q{1, 0, 0, 0};
    io::GimbalState gs;
    io::GimbalMode mode = io::GimbalMode::IDLE;
    double rx_hz = 0;
    bool serial_live = false;
    {
      std::lock_guard<std::mutex> lock(sh.m);
      // 每帧都按"上次收到姿态距今多久"判断链路存活。
      // 原来用 q_seq != last_q_seq 做门控：只有 q_seq 变化的那一帧才重算，
      // 其余帧 serial_live 保持初值 false。下位机 ~10Hz、主循环 ~59fps，
      // 于是 6 帧里有 5 帧走模拟姿态、一包都不发——这就是"发送被抽稀"。
      serial_live = sh.q_seq != 0 && tools::delta_time(now, sh.q_t) < 0.3;
      if (serial_live) {
        q = sh.q;
        gs = sh.gs;
        mode = sh.mode;
        rx_hz = sh.rx_hz;
      }
    }

    if (!serial_live) {
      double sy = ctl.sim_yaw_deg / 57.3, sp = ctl.sim_pitch_deg / 57.3;
      if (ctl.sim_sweep) {
        double tt = tools::delta_time(now, t0);
        sy = 30.0 * std::sin(2 * M_PI * tt / 4.0) / 57.3;
        sp = 10.0 * std::sin(2 * M_PI * tt / 3.0) / 57.3;
      }
      q = quat_from_ypr(sy, sp);
      gs.bullet_speed = ctl.bullet_speed_sim;
      gs.yaw = sy;
      gs.pitch = sp;
    }

    double bullet_speed = gs.bullet_speed;
    if (!(bullet_speed >= 10 && bullet_speed <= 25)) bullet_speed = ctl.bullet_speed_sim;

    // 模式覆盖
    int mode_i = int(mode);
    if (ctl.mode_override >= 0) mode_i = ctl.mode_override;
    if (mode_i > 1) mode_i = 1;  // 打符在本程序里不启用，统一按自瞄处理

    // ---- 4. 视觉链路
    solver.set_R_gimbal2world(q);
    const Eigen::Matrix3d R_g2w = solver.R_gimbal2world();
    const Eigen::Vector3d gimbal_ypr = tools::eulers(R_g2w, 2, 1, 0);

    const auto t_yolo0 = std::chrono::steady_clock::now();
    auto armors = yolo.detect(img);
    const auto t_yolo1 = std::chrono::steady_clock::now();

    // ---- 4a. ROS2 接口（io::ROS2）：订阅 → Decider 过滤，发布自瞄目标给导航
    //
    //   enemy_status.invincible_enemy_ids → decider.get_invincible_armor()（过滤无敌目标）
    //   autoaim_target.target_ids        → decider.get_auto_aim_target()（只保留指定目标）
    //   每拍读取订阅（队列空返回空 vector，读取不清队列，队列 1500ms 无新消息自动清空），
    //   日志由 Subscribe2Nav 打 RCLCPP_INFO，这里只在内容变化时限频打一条。
    const bool ros_on = ros2_ok && decider_ok && ctl.ros2_enable;
    if (ros_on) {
      const auto ids = ros2->subscribe_enemy_status();
      if (!ids.empty()) {
        invincible_ids = ids;
        decider->get_invincible_armor(ids);
        ros2_enemy_msgs++;
        ros2_t_enemy = now;
        ros2_has_enemy = true;
      }
      const auto aids = ros2->subscribe_autoaim_target();
      if (!aids.empty()) {
        autoaim_ids = aids;
        ros2_autoaim_msgs++;
        ros2_t_autoaim = now;
        ros2_has_autoaim = true;
      }
      // 过滤顺序与 src/sentry.cpp 一致：先无敌/颜色/类型过滤 → 优先级 → 自瞄目标指定
      decider->armor_filter(armors);
      decider->set_priority(armors);
      decider->get_auto_aim_target(armors, aids);
    }

    auto targets = tracker.track(armors, img_t);

    // 发布目标信息（auto_aim_target_pos，std_msgs/String "x,y,z,w"）：
    // 无目标时 get_target_info 返回 Zero，照常发布（让导航知道"当前没有自瞄目标"）。
    if (ros_on) {
      const Eigen::Vector4d info = decider->get_target_info(armors, targets);
      ros2->publish(info);
      ros2_pub_val = info;
      ros2_pub_count++;
      if (info.squaredNorm() > 1e-12) ros2_pub_nonzero++;
      ros2_t_pub = now;
      ros2_has_pub = true;
      if (ros2_pub_count != ros2_log_seq && (ros2_pub_count % 100 == 1)) {
        ros2_log_seq = ros2_pub_count;
        tools::logger()->info(
          "[ros2] pub #{} x={:.3f} y={:.3f} z={:.0f} w={:.0f}（inv={} autoaim={}）",
          ros2_pub_count, info[0], info[1], info[2], info[3],
          invincible_ids.size(), autoaim_ids.size());
      }
    }

    // ---- 4b. PnP 原始解算结果（不经过 EKF）----
    // tracker.track() 里对目标装甲板调了 solver.solve()，solvePnP 的 tvec 已存在
    // armor.xyz_in_camera 里。这里快照下来，后面写进 JSON 给"测标定准不准"用：
    //   pnp_dist        = ||tvec|| = 相机光心→装甲板中心（m）
    //   pnp_gimbal_dist = ||xyz_in_gimbal|| = 云台原点→装甲板中心（m）
    struct PnpHit
    {
      double d_cam, d_gimbal;
      Eigen::Vector3d gimbal, world;
      int name, type;
      double conf;
    };
    std::vector<PnpHit> pnp_hits;
    for (const auto & a : armors) {
      if (!a.pnp_valid) continue;
      PnpHit h;
      h.d_cam = a.pnp_dist;
      h.d_gimbal = a.xyz_in_gimbal.norm();
      h.gimbal = a.xyz_in_gimbal;
      h.world = a.xyz_in_world;
      h.name = int(a.name);
      h.type = int(a.type);
      h.conf = a.confidence;
      pnp_hits.push_back(h);
    }

    io::Command command{false, false, 0, 0};
    const auto & first = targets.empty() ? nullptr : &targets.front();
    if (mode_i == 1 && first != nullptr) {
      command = aimer.aim(targets, img_t, bullet_speed);
      bool fire = shooter.shoot(command, aimer, targets, gimbal_ypr);
      command.shoot = fire && ctl.fire_enable;
    }

    // ---- 5. 下发（串口活着且进入自瞄才控云台）
    // 时间戳/序号只在视觉侧记录，不写进串口包。
    if (gimbal && serial_live) {
      double yaw_vel = 0;
      if (command.control) {
        yaw_vel = 0.7 * yaw_vel_lp + 0.3 * (command.yaw - gimbal_ypr[0]) / 0.01;
        yaw_vel_lp = yaw_vel;
      }
      // 先把这一拍的云台指令装进 VisionToGimbal，两条分支都用同一份，
      // 保证 merged 与 legacy 发出去的云台字节**完全一致**（只有帧头和长度不同）。
      io::VisionToGimbal g{};
      if (command.control) {
        g.mode = command.shoot ? 2 : 1;
        g.yaw = float(command.yaw);
        g.yaw_vel = float(yaw_vel);
        g.yaw_acc = 0.0f;
        g.pitch = float(command.pitch);
        g.pitch_vel = 0.0f;
        g.pitch_acc = 0.0f;
      } else {
        g.mode = 0;
        g.yaw = g.yaw_vel = g.yaw_acc = 0.0f;
        g.pitch = g.pitch_vel = g.pitch_acc = 0.0f;
      }

      if (merged) {
        // 合并模式：本拍不发，留给 5b 段按 nav_rate_hz 统一发合并帧。
        last_cmd = g;
        last_cmd_valid = true;
        tx_sent = false;  // 半拍记账：真正发了由 5b 段置 true
      } else {
        gimbal->send(g);
        // 真正发出去的那一包才计数：跳号=这帧没发（或串口写失败）
        tx_seq++;
        tx_mode = g.mode;
        tx_ts_ms = std::chrono::duration_cast<std::chrono::milliseconds>(img_t - t0).count();
        tx_sent = true;
      }
    } else {
      tx_sent = false;  // 本帧没发，tx_seq 不涨，下一包与上一包的差就是漏掉的帧数
    }

    // ---- 5b. 导航帧（13 B 'S','N'）：独立频率，不受图像帧率影响
    //
    // 安全策略按"最坏情况"设计：
    //   * 只有串口活着才发（serial_live），否则连停车帧都发不出去；
    //   * 指令超过 nav_timeout_ms 没更新 → 发 mode=0（停车），绝不用旧速度继续走；
    //   * vx/wz 在视觉侧先限幅，电控再有自己的限幅也不会冲突；
    //   * 没有串口/没开 nav_enable 时一帧都不发，nav_sent 老实报 0。
    nav_sent = false;
    // 先无条件记录"这一拍收到的原始指令"，与后面能不能发出去无关。
    {
      const auto rx = nav_link ? nav_link->latest() : NavLink::Cmd{};
      nav_rx_mode = rx.ever ? int(rx.mode) : -1;
      nav_rx_vx = rx.ever ? double(rx.vx) : 0.0;
      nav_rx_wz = rx.ever ? double(rx.wz) : 0.0;
    }
    // 指令年龄 / 是否新鲜：两条分支共用同一份判定，避免两处逻辑漂移
    const auto nav_cmd = nav_link ? nav_link->latest() : NavLink::Cmd{};
    nav_age_ms = nav_cmd.ever ? tools::delta_time(now, nav_cmd.t) * 1e3 : -1.0;
    const bool nav_fresh = nav_cmd.ever && nav_age_ms <= ctl.nav_timeout_ms;

    if (merged) {
      // ---- 5b-1. 合并模式：云台 + 导航同一个 38 B 包（'S','X'），一次 write
      //
      // 节拍统一由 nav_rate_hz 决定（默认 20 Hz），不用图像帧率：
      // 没有新图像的那些拍，云台字段沿用 last_cmd。电控永远按最新帧执行，
      // 重复下发同一份云台指令无副作用，但导航频率就不必被 15 fps 拖慢。
      if (gimbal && serial_live && last_cmd_valid && now >= next_nav) {
        next_nav = now + std::chrono::microseconds(int64_t(1e6 / std::max(1.0, ctl.nav_rate_hz)));
        // nav_enable=false 时导航字段恒 0（停车），但云台照发：
        // 这是"关导航"，不是"关串口"。
        uint8_t m = (ctl.nav_enable && nav_fresh && nav_cmd.mode != 0) ? nav_cmd.mode : 0;
        nav_vx_tx = m ? std::clamp(double(nav_cmd.vx), -ctl.nav_max_vx, ctl.nav_max_vx) : 0.0;
        nav_wz_tx = m ? std::clamp(double(nav_cmd.wz), -ctl.nav_max_wz, ctl.nav_max_wz) : 0.0;
        nav_mode_tx = int(m);
        gimbal->send_combined(last_cmd, m, float(nav_vx_tx), float(nav_wz_tx));
        combined_seq++;
        tx_seq++;  // 合并帧同时就是云台帧，两个计数器一起涨
        nav_tx_seq++;
        tx_mode = last_cmd.mode;
        tx_ts_ms = std::chrono::duration_cast<std::chrono::milliseconds>(img_t - t0).count();
        tx_sent = true;
        nav_sent = true;
      }
    } else if (nav_link && ctl.nav_enable && serial_live) {
      // ---- 5b-2. 分离模式：独立的 13 B 导航帧，与云台帧各写各的
      if (now >= next_nav) {
        // 用"当前 + 一个周期"而不是累加，避免某一帧卡住后连续补发一串旧帧
        next_nav = now + std::chrono::microseconds(int64_t(1e6 / std::max(1.0, ctl.nav_rate_hz)));
        uint8_t m = (nav_fresh && nav_cmd.mode != 0) ? nav_cmd.mode : 0;
        nav_vx_tx = m ? std::clamp(double(nav_cmd.vx), -ctl.nav_max_vx, ctl.nav_max_vx) : 0.0;
        nav_wz_tx = m ? std::clamp(double(nav_cmd.wz), -ctl.nav_max_wz, ctl.nav_max_wz) : 0.0;
        nav_mode_tx = int(m);
        gimbal->send_nav(m, float(nav_vx_tx), float(nav_wz_tx));
        nav_tx_seq++;
        nav_sent = true;
      }
    }

    // ---- 6. 标注图（识别结果全部画出来）
    // 只画 4 个孤立点的话，画面上几乎看不出"检出了什么"，所以补齐：
    //   四点轮廓 → 看得见框的形状；bbox → 看得见 YOLO 的检测范围；
    //   #编号 名称 尺寸 置信度 → 一眼知道类别；中心十字 → 定位点
    cv::Mat ann = img.clone();
    std::size_t armor_idx = 0;
    for (const auto & a : armors) {
      const std::size_t i = armor_idx++;
      const cv::Scalar c = a.color == auto_aim::red     ? cv::Scalar{60, 60, 255}
                           : a.color == auto_aim::blue ? cv::Scalar{255, 160, 60}
                                                       : cv::Scalar{0, 255, 0};
      if (a.points.size() == 4) {
        for (int k = 0; k < 4; ++k)
          cv::line(ann, a.points[k], a.points[(k + 1) % 4], c, 2, cv::LINE_AA);
      } else {
        tools::draw_points(ann, a.points, c, 2);
      }

      cv::rectangle(ann, a.box, c, 1, cv::LINE_AA);
      cv::drawMarker(ann, a.center, c, cv::MARKER_CROSS, 14, 1, cv::LINE_AA);

      const auto name_i = static_cast<std::size_t>(a.name);
      const auto type_i = static_cast<std::size_t>(a.type);
      const std::string nm =
        name_i < auto_aim::ARMOR_NAMES.size() ? auto_aim::ARMOR_NAMES[name_i] : "?";
      const std::string tp =
        type_i < auto_aim::ARMOR_TYPES.size() ? auto_aim::ARMOR_TYPES[type_i] : "?";
      const cv::Point lp = a.box.tl();
      tools::draw_text(
        ann, fmt::format("#{} {} {} {:.2f}", i, nm, tp, a.confidence),
        {lp.x, std::max(14, lp.y - 6)}, c, 0.6, 2);
    }

    if (got_frame && armors.empty())
      tools::draw_text(ann, "NO ARMOR", {ann.cols / 2 - 90, ann.rows / 2}, {110, 110, 110}, 0.9, 2);

    double dist = 0, tx = 0, ty = 0, tz = 0;
    if (first) {
      auto list = first->armor_xyza_list();
      if (!list.empty()) {
        // 取离云台最近的一块作为"目标中心"参考
        double best = 1e9;
        for (const auto & v : list) {
          double d = v.head<3>().norm();
          if (d < best) {
            best = d;
            tx = v[0];
            ty = v[1];
            tz = v[2];
          }
        }
        dist = best;
      }
      // 把 EKF 认为存在的**每一块**装甲板都投到画面上（只画最近那块会让人
      // 误以为预测只做了单片），并用真实 yaw 而不是 0，框才贴得住。
      for (const auto & v : list) {
        try {
          auto repro = solver.reproject_armor(v.head<3>(), v[3], first->armor_type, first->name);
          tools::draw_points(ann, repro, {0, 165, 255}, 2);
          if (repro.size() == 4)
            for (int k = 0; k < 4; ++k)
              cv::line(ann, repro[k], repro[(k + 1) % 4], {0, 165, 255}, 1, cv::LINE_AA);
        } catch (...) {
        }
      }
      // 跟踪目标编号 + 距离
      tools::draw_text(
        ann, fmt::format("TRACK id={} {:.2f}m", first->last_id, dist), {12, 68}, {0, 165, 255}, 0.7,
        2);
    }

    // 图上信息条
    const double loop_ms = tools::delta_time(std::chrono::steady_clock::now(), now) * 1e3;
    tools::draw_text(
      ann,
      fmt::format(
        "{} | {:.1f}m/s | {:.2f}m | yolo {:.1f}ms | {} fps | {}",
        mode_i == 1 ? "AUTO_AIM" : "IDLE", bullet_speed, dist,
        tools::delta_time(t_yolo1, t_yolo0) * 1e3, int(fps + 0.5),
        serial_live ? "serial" : "sim"),
      {12, 34}, {0, 255, 255}, 0.8, 2);

    // ---- 7. 发布
    fps_n++;
    if (tools::delta_time(now, fps_win) >= 1.0) {
      fps = fps_n / tools::delta_time(now, fps_win);
      fps_n = 0;
      fps_win = now;
    }

    json d;
    d["t"] = tools::delta_time(now, t0);
    d["mode"] = mode_i;
    d["mode_str"] = mode_i == 1 ? "AUTO_AIM" : "IDLE";
    d["serial_ok"] = serial_live;
    d["camera_ok"] = got_frame;
    // ---- 功能13：相机 USB 链路 / 吞吐 / 帧率（UI 面板与 Foxglove 曲线用）
    {
      io::CameraStats cs;
      const bool ok = camera && camera->stats(cs) && cs.valid;
      d["cam_valid"] = ok;
      d["cam_usb_mbps"] = ok ? cs.usb_speed_mbps : 0;
      d["cam_usb_gen"] = ok ? cs.usb_gen : std::string();
      d["cam_link_mbps"] = ok ? cs.link_speed_mbps : 0;
      d["cam_tp_limit"] = ok ? cs.tp_limit_mbs : 0.0;
      d["cam_tp_min"] = ok ? cs.tp_min_mbs : 0.0;
      d["cam_tp_max"] = ok ? cs.tp_max_mbs : 0.0;
      d["cam_tp_mode"] = ok ? cs.tp_mode : -1;
      d["cam_tp_mode_str"] = ok ? cs.tp_mode_str : std::string();
      d["cam_tp_unit"] = ok ? cs.tp_unit : std::string();
      d["cam_fps_set"] = ok ? cs.fps_set : 0.0;
      d["cam_fps_min"] = ok ? cs.fps_min : 0.0;
      d["cam_fps_max"] = ok ? cs.fps_max : 0.0;
      d["cam_fps_result"] = ok ? cs.fps_result : 0.0;
      d["cam_fps_enable"] = (ok && cs.fps_enable) ? 1 : 0;
      d["cam_payload"] = ok ? cs.payload_bytes : 0;
      d["cam_payload_mb"] = ok ? cs.payload_bytes / 1048576.0 : 0.0;
      d["cam_pixfmt"] = ok ? cs.pixel_format : 0u;
      d["cam_width"] = ok ? cs.width : 0;
      d["cam_height"] = ok ? cs.height : 0;
      d["cam_capture_fps"] = ok ? cs.capture_fps : 0.0;
      d["cam_bandwidth_mbs"] = ok ? cs.bandwidth_mbps : 0.0;
      d["cam_exposure_ms"] = ok ? cs.exposure_ms : 0.0;
      d["cam_gain"] = ok ? cs.gain_db : 0.0;
    }
    d["rx_hz"] = rx_hz;
    d["bullet_speed"] = bullet_speed;
    d["bullet_count"] = int(gs.bullet_count);

    d["qw"] = q.w(); d["qx"] = q.x(); d["qy"] = q.y(); d["qz"] = q.z();
    const CameraPose cp = camera_pose(R_g2w, cfg);
    d["cqw"] = cp.q.w(); d["cqx"] = cp.q.x(); d["cqy"] = cp.q.y(); d["cqz"] = cp.q.z();
    d["cam_x"] = cp.t[0]; d["cam_y"] = cp.t[1]; d["cam_z"] = cp.t[2];

    d["gimbal_yaw"] = gimbal_ypr[0];
    d["gimbal_pitch"] = gimbal_ypr[1];
    d["gimbal_yaw_deg"] = gimbal_ypr[0] * 57.3;
    d["gimbal_pitch_deg"] = gimbal_ypr[1] * 57.3;

    d["target_num"] = int(targets.size());
    d["target_lock"] = first ? 1 : 0;
    d["dist"] = dist;              // 到最近装甲板中心的三维距离（无目标为 0）
    d["tg_dist"] = dist;
    d["tg_w"] = 0.0;               // 目标旋转角速度，无目标时保持 0 而不是缺键
    if (first) {
      auto x = first->ekf_x();
      d["tg_name"] = int(first->name);
      d["tg_x"] = tx; d["tg_y"] = ty; d["tg_z"] = tz; d["tg_dist"] = dist;
      if (x.size() >= 9) {
        d["tg_vx"] = x[1]; d["tg_vy"] = x[3]; d["tg_vz"] = x[5];
        d["tg_yaw"] = x[6]; d["tg_w"] = x[7]; d["tg_r"] = x[8];
      }
      auto list = first->armor_xyza_list();
      d["armor_count"] = int(list.size());
      for (size_t i = 0; i < list.size() && i < 4; i++) {
        auto k = fmt::format("a{}_", i);
        d[k + "x"] = list[i][0];
        d[k + "y"] = list[i][1];
        d[k + "z"] = list[i][2];
        d[k + "yaw"] = list[i][3];
        d[k + "big"] = first->armor_type == auto_aim::ArmorType::big ? 1 : 0;
      }
    } else {
      d["armor_count"] = 0;
    }

    // ---- PnP 原始解算距离（不经过 EKF，用于核对内参/手眼标定）----
    {
      int best_i = -1;
      for (int i = 0; i < int(pnp_hits.size()); ++i) {
        if (best_i < 0 || pnp_hits[i].d_cam < pnp_hits[best_i].d_cam) best_i = i;
      }
      d["pnp_count"] = int(pnp_hits.size());
      if (best_i >= 0) {
        const auto & h = pnp_hits[best_i];
        d["pnp_dist"] = h.d_cam;                 // 相机光心→装甲板中心 (m)
        d["pnp_gimbal_dist"] = h.d_gimbal;       // 云台原点→装甲板中心 (m)
        d["pnp_gimbal_x"] = h.gimbal[0];
        d["pnp_gimbal_y"] = h.gimbal[1];
        d["pnp_gimbal_z"] = h.gimbal[2];
        d["pnp_world_x"] = h.world[0];
        d["pnp_world_y"] = h.world[1];
        d["pnp_world_z"] = h.world[2];
      } else {
        d["pnp_dist"] = 0.0;
        d["pnp_gimbal_dist"] = 0.0;
        d["pnp_gimbal_x"] = 0.0;
        d["pnp_gimbal_y"] = 0.0;
        d["pnp_gimbal_z"] = 0.0;
        d["pnp_world_x"] = 0.0;
        d["pnp_world_y"] = 0.0;
        d["pnp_world_z"] = 0.0;
      }
      json arr = json::array();
      for (size_t i = 0; i < pnp_hits.size() && i < 4; ++i) {
        const auto & h = pnp_hits[i];
        arr.push_back({
          {"dist_cam", h.d_cam},
          {"dist_gimbal", h.d_gimbal},
          {"gx", h.gimbal[0]},
          {"gy", h.gimbal[1]},
          {"gz", h.gimbal[2]},
          {"wx", h.world[0]},
          {"wy", h.world[1]},
          {"wz", h.world[2]},
          {"name", h.name},
          {"type", h.type},
          {"conf", h.conf},
        });
      }
      d["pnp_armors"] = arr;
    }

    // AimPoint 在库里是 POD 且没有默认初始化：没调用过 aim() 时整块是脏内存，
    // 所以只有"本轮确实进了自瞄且 Aimer 标了 valid"才可信
    const bool aim_ok = (mode_i == 1) && (first != nullptr) && aimer.debug_aim_point.valid;
    d["aim_valid"] = aim_ok ? 1 : 0;
    d["aim_x"] = aim_ok ? aimer.debug_aim_point.xyza[0] : 0.0;
    d["aim_y"] = aim_ok ? aimer.debug_aim_point.xyza[1] : 0.0;
    d["aim_z"] = aim_ok ? aimer.debug_aim_point.xyza[2] : 0.0;

    d["cmd_control"] = command.control ? 1 : 0;
    d["cmd_fire"] = command.shoot ? 1 : 0;
    d["cmd_yaw"] = command.yaw;
    d["cmd_pitch"] = command.pitch;
    d["cmd_yaw_deg"] = command.yaw * 57.3;
    d["cmd_pitch_deg"] = command.pitch * 57.3;
    d["err_yaw_deg"] = (command.yaw - gimbal_ypr[0]) * 57.3;
    d["err_pitch_deg"] = (command.pitch - gimbal_ypr[1]) * 57.3;

    // 下发记账。注意 d["mode"] 是电控上报的输入模式，tx_mode 才是这一帧真正
    // 发下去的值——之前排查"识别到却不控云台"就是卡在这个区别上。
    d["tx_sent"] = tx_sent ? 1 : 0;
    d["tx_mode"] = tx_mode;
    d["tx_seq"] = int(tx_seq);
    d["tx_ts_ms"] = tx_ts_ms;
    d["tx_age_ms"] = tx_sent ? tools::delta_time(now, img_t) * 1e3 : 0.0;

    // 导航帧记账：nav_age_ms = -1 表示从来没收到过指令（不是"指令很旧"）
    d["nav_sent"] = nav_sent ? 1 : 0;
    d["nav_mode"] = nav_mode_tx;          // 0 停车 / 1 正常 / 2 急停（真正发出去的）
    d["nav_vx"] = nav_vx_tx;
    d["nav_wz"] = nav_wz_tx;
    d["nav_age_ms"] = nav_age_ms;
    d["nav_tx_seq"] = double(nav_tx_seq);
    d["nav_packets"] = nav_link ? double(nav_link->packets()) : 0.0;
    // 收到的原始指令（-1 = 没收到过）：排查"Python 到底发没发 / 我们到底收没收到"
    d["nav_rx_mode"] = nav_rx_mode;
    d["nav_rx_vx"] = nav_rx_vx;
    d["nav_rx_wz"] = nav_rx_wz;
    // 帧模式记账：merged=1 表示云台与导航合成 38 B 'S','X' 一帧发
    d["frame_merged"] = merged ? 1 : 0;
    d["combined_seq"] = double(combined_seq);

    // ---- ROS2 记账（io::ROS2 预留接口）：订阅到了什么、发布出去了什么
    ros2_enemy_age_ms = ros2_has_enemy ? tools::delta_time(now, ros2_t_enemy) * 1e3 : -1.0;
    ros2_autoaim_age_ms = ros2_has_autoaim ? tools::delta_time(now, ros2_t_autoaim) * 1e3 : -1.0;
    ros2_pub_age_ms = ros2_has_pub ? tools::delta_time(now, ros2_t_pub) * 1e3 : -1.0;
    d["ros2_ok"] = (ros2_ok && decider_ok) ? 1 : 0;
    d["ros2_enable"] = ctl.ros2_enable ? 1 : 0;
    d["ros2_enemy_msgs"] = double(ros2_enemy_msgs);
    d["ros2_autoaim_msgs"] = double(ros2_autoaim_msgs);
    d["ros2_pub_count"] = double(ros2_pub_count);
    d["ros2_pub_nonzero"] = double(ros2_pub_nonzero);
    d["ros2_enemy_age_ms"] = ros2_enemy_age_ms;
    d["ros2_autoaim_age_ms"] = ros2_autoaim_age_ms;
    d["ros2_pub_age_ms"] = ros2_pub_age_ms;
    d["ros2_pub_x"] = ros2_pub_val[0];
    d["ros2_pub_y"] = ros2_pub_val[1];
    d["ros2_pub_z"] = ros2_pub_val[2];
    d["ros2_pub_w"] = ros2_pub_val[3];
    {
      json inv = json::array();
      for (auto v : invincible_ids) inv.push_back(int(v));
      json aim = json::array();
      for (auto v : autoaim_ids) aim.push_back(int(v));
      d["ros2_invincible_ids"] = inv;
      d["ros2_autoaim_ids"] = aim;
    }

    d["yolo_ms"] = tools::delta_time(t_yolo1, t_yolo0) * 1e3;
    d["loop_ms"] = loop_ms;
    d["fps"] = fps;
    d["frame_id"] = frame_id;
    d["img_w"] = img.cols;
    d["img_h"] = img.rows;

    plotter.plot(d);

    if (ctl.publish_images && tools::delta_time(now, last_img) >= 1.0 / ctl.img_fps) {
      last_img = now;
      frame_id++;
      sender_raw.send(img, frame_id, ctl.jpeg_quality, ctl.img_max_side);
      sender_ann.send(ann, frame_id + 1000000, ctl.jpeg_quality, ctl.img_max_side);
    }

    if (tools::delta_time(now, last_log) >= 5.0) {
      last_log = now;
      tools::logger()->info(
        "[run] mode={} serial={} cam={} fps={:.0f} yolo={:.1f}ms target={} dist={:.2f}m rev={} "
        "tx={}{} frame={} nav={}/m{} vx={:.2f} wz={:.2f} rx=m{} {:.2f}/{:.2f} {:.0f}ms",
        mode_i == 1 ? "AUTO_AIM" : "IDLE", serial_live ? "OK" : "SIM",
        got_frame ? "OK" : "NO-FRAME", fps, tools::delta_time(t_yolo1, t_yolo0) * 1e3,
        int(targets.size()), dist, auto_aim::tuning().revision, tx_seq, tx_sent ? "" : "(skip)",
        merged ? "X38" : "SP29+SN13",
        nav_tx_seq, nav_mode_tx, nav_vx_tx, nav_wz_tx,
        nav_rx_mode, nav_rx_vx, nav_rx_wz, nav_age_ms);
      tools::logger()->info(
        "[ros2] ok={} en={} pub={} nonzero={} inv={} aim={} pub=(x{:.2f},y{:.2f},z{:.0f},w{:.0f})",
        (ros2_ok && decider_ok) ? "OK" : "FAIL", ctl.ros2_enable ? "ON" : "OFF",
        ros2_pub_count, ros2_pub_nonzero, invincible_ids.size(), autoaim_ids.size(),
        ros2_pub_val[0], ros2_pub_val[1], ros2_pub_val[2], ros2_pub_val[3]);
    }

    if (want_gui) {
      cv::imshow("sentry_raw", img);
      cv::imshow("sentry_ann", ann);
      if (cv::waitKey(1) == 'q') break;
    }
  }

  tools::logger()->info("退出。");
  return 0;
}
