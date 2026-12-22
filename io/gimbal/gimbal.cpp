#include "gimbal.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <vector>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace
{
/// 写失败日志限流：串口断开期间主线程每帧都会写一次，
/// 不限流会刷出上百行/秒，把真正有用的日志淹没。
std::atomic<long long> g_last_write_warn_ms{0};

long long now_ms()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

void warn_write_failed(const char * what)
{
  const long long t = now_ms();
  long long prev = g_last_write_warn_ms.load(std::memory_order_relaxed);
  while (t - prev >= 1000) {
    if (g_last_write_warn_ms.compare_exchange_weak(prev, t, std::memory_order_relaxed)) {
      tools::logger()->warn("[Gimbal] Failed to write serial: {}", what);
      return;
    }
  }
}

/// 过滤非有限浮点数，防止 NaN/Inf 写进串口被电控 (vision_link.c) 判为 rx_invalid 丢弃。
float sanitize_float(float v) { return std::isfinite(v) ? v : 0.0f; }

/// 默认波特率（115200 8N1，兼容电控 USB CDC 与 USART10）。
constexpr uint32_t kDefaultBaudrate = 115200;

/// read 的单次超时时间（ms）：
/// 电控 STM32H7 USB CDC 以 500Hz（每 2ms 一包 43B）上发姿态，
/// 配合按需单帧读（最多请求 43B），一包到齐立刻返回并打精确时间戳，
/// 没数据时最多阻塞 5ms 让出 CPU 且便于快速响应退出。
constexpr uint32_t kReadTimeoutMs = 5;

/// 历史姿态环形缓冲上限（500Hz 下保存约 2 秒历史，足够覆盖任意相机曝光/传输延迟）。
constexpr size_t kHistoryMaxSize = 1000;

/// 构造阶段等待首帧的超时时间（ms），避免上电时电控未发数导致视觉启动永久卡死。
constexpr int kFirstFrameTimeoutMs = 1500;
}  // namespace

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");
  if (yaml["com_baudrate"]) {
    baudrate_ = yaml["com_baudrate"].as<uint32_t>();
  } else if (yaml["baudrate"]) {
    baudrate_ = yaml["baudrate"].as<uint32_t>();
  } else {
    baudrate_ = kDefaultBaudrate;
  }

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(baudrate_);
    serial_.open();
    // 必须显式设超时！serial 库默认 Timeout() 全 0 → VMIN=0/VTIME=0
    // → read() 立即返回 0（完全非阻塞），read_thread 会空转数万次/秒。
    auto timeout = serial::Timeout::simpleTimeout(kReadTimeoutMs);
    serial_.setTimeout(timeout);
    // 主动拉高 DTR：电控 STM32H7 USB CDC (bsp_usb.c) 依赖 DTR 就绪判定主机已打开串口。
    // 虚拟串口 (pty/socat) 可能不支持 TIOCMBIS，忽略其异常即可。
    try {
      serial_.setDTR(true);
    } catch (...) {
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial {}: {}", com_port, e.what());
    throw std::runtime_error(std::string("Failed to open serial ") + com_port + ": " + e.what());
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  // 限时等待首帧：电控已就绪时通常几毫秒即返回；电控未上电时超时返回不卡死启动流程。
  std::unique_lock<std::mutex> lock(mutex_);
  const bool got_first = rx_cv_.wait_for(
    lock, std::chrono::milliseconds(kFirstFrameTimeoutMs),
    [this] { return rx_seq_ > 0 || quit_.load(); });
  if (got_first && rx_seq_ > 0) {
    tools::logger()->info("[Gimbal] First q received ({} @ {} baud).", com_port, baudrate_);
  } else {
    tools::logger()->warn(
      "[Gimbal] No valid frame within {}ms on {}, continuing asynchronously.", kFirstFrameTimeoutMs,
      com_port);
  }
}

Gimbal::~Gimbal()
{
  quit_ = true;
  rx_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::mutex> lock(serial_mutex_);
  try {
    if (serial_.isOpen()) serial_.close();
  } catch (...) {
  }
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

bool Gimbal::latest(GimbalSnapshot & out) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (rx_seq_ == 0 || history_.empty()) return false;
  out.q = history_.back().second;
  out.state = state_;
  out.mode = mode_;
  out.rx_time = last_rx_time_;
  out.rx_seq = rx_seq_;
  out.rx_hz = rx_hz_;
  return true;
}

bool Gimbal::query_q_locked(
  std::chrono::steady_clock::time_point t, Eigen::Quaterniond & out, double max_age_s,
  double max_extrap_s) const
{
  if (rx_seq_ == 0 || history_.empty()) return false;

  const auto now = std::chrono::steady_clock::now();
  if (max_age_s > 0.0 && tools::delta_time(now, last_rx_time_) > max_age_s) return false;

  if (history_.size() == 1) {
    out = history_.front().second;
    return true;
  }

  if (t <= history_.front().first) {
    out = history_.front().second;
    return true;
  }

  if (t >= history_.back().first) {
    const auto & back = history_.back();
    const double dt = tools::delta_time(t, back.first);
    if (dt <= 1e-6 || max_extrap_s <= 0.0) {
      out = back.second;
      return true;
    }

    const auto & prev = history_[history_.size() - 2];
    const double dt_ab = tools::delta_time(back.first, prev.first);
    if (dt_ab < 5e-4 || dt_ab > 0.05) {
      out = back.second;
      return true;
    }

    // 用最近两帧四元数的相对旋转做短时恒角速度外推，并限制最大外推角度防止毛刺放大
    Eigen::Quaterniond dq = (prev.second.conjugate() * back.second).normalized();
    if (dq.w() < 0.0) dq.coeffs() = -dq.coeffs();
    Eigen::AngleAxisd aa(dq);
    const double dt_extrap = std::min(dt, max_extrap_s);
    const double extrap_angle = std::min(aa.angle() * (dt_extrap / dt_ab), 0.15);
    if (extrap_angle > 1e-9 && aa.axis().allFinite()) {
      out =
        (back.second * Eigen::Quaterniond(Eigen::AngleAxisd(extrap_angle, aa.axis()))).normalized();
    } else {
      out = back.second;
    }
    return true;
  }

  // 二分查找第一个 timestamp >= t 的点 b，其前驱 a 满足 a.first < t <= b.first
  auto it = std::lower_bound(
    history_.begin(), history_.end(), t,
    [](const auto & item, const auto & target_t) { return item.first < target_t; });
  if (it == history_.begin()) {
    out = it->second;
    return true;
  }
  const auto & b = *it;
  const auto & a = *std::prev(it);
  const double t_ab = tools::delta_time(b.first, a.first);
  if (!(t_ab > 1e-9)) {
    out = b.second;
    return true;
  }

  const double alpha = std::clamp(tools::delta_time(t, a.first) / t_ab, 0.0, 1.0);
  out = a.second.slerp(alpha, b.second).normalized();
  return true;
}

bool Gimbal::query_q(
  std::chrono::steady_clock::time_point t, Eigen::Quaterniond & out, double max_age_s,
  double max_extrap_s) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return query_q_locked(t, out, max_age_s, max_extrap_s);
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [q_a, t_a] = queue_.pop();
    auto [q_b, t_b] = queue_.front();
    if (t <= t_a) return q_a.normalized();
    if (t > t_b) continue;

    const double t_ab = tools::delta_time(t_b, t_a);
    if (!(t_ab > 1e-9)) return q_b.normalized();
    const double alpha = std::clamp(tools::delta_time(t, t_a) / t_ab, 0.0, 1.0);
    return q_a.slerp(alpha, q_b).normalized();
  }
}

bool Gimbal::try_q(
  Eigen::Quaterniond & out, std::chrono::steady_clock::time_point t, int timeout_ms)
{
  std::unique_lock<std::mutex> lock(mutex_);
  const uint64_t prev_seq = rx_seq_;
  const bool updated = rx_cv_.wait_for(
    lock, std::chrono::milliseconds(std::max(1, timeout_ms)),
    [&] { return quit_.load() || rx_seq_ != prev_seq; });
  if (!updated || rx_seq_ == prev_seq || history_.empty()) return false;

  if (!query_q_locked(t, out, 0.0, 0.02)) {
    out = history_.back().second;
  }
  return true;
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = sanitize_float(VisionToGimbal.yaw);
  tx_data_.yaw_vel = sanitize_float(VisionToGimbal.yaw_vel);
  tx_data_.yaw_acc = sanitize_float(VisionToGimbal.yaw_acc);
  tx_data_.pitch = sanitize_float(VisionToGimbal.pitch);
  tx_data_.pitch_vel = sanitize_float(VisionToGimbal.pitch_vel);
  tx_data_.pitch_acc = sanitize_float(VisionToGimbal.pitch_acc);
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    warn_write_failed(e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = sanitize_float(yaw);
  tx_data_.yaw_vel = sanitize_float(yaw_vel);
  tx_data_.yaw_acc = sanitize_float(yaw_acc);
  tx_data_.pitch = sanitize_float(pitch);
  tx_data_.pitch_vel = sanitize_float(pitch_vel);
  tx_data_.pitch_acc = sanitize_float(pitch_acc);
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    warn_write_failed(e.what());
  }
}

void Gimbal::send_nav(uint8_t mode, float vx, float wz)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_nav_data_.mode = mode;
  tx_nav_data_.vx = sanitize_float(vx);
  tx_nav_data_.wz = sanitize_float(wz);
  tx_nav_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_nav_data_), sizeof(tx_nav_data_) - sizeof(tx_nav_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_nav_data_), sizeof(tx_nav_data_));
  } catch (const std::exception & e) {
    warn_write_failed(e.what());
  }
}

void Gimbal::send_combined(const VisionToGimbal & g, uint8_t nav_mode, float vx, float wz)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_van_data_.mode = g.mode;
  tx_van_data_.yaw = sanitize_float(g.yaw);
  tx_van_data_.yaw_vel = sanitize_float(g.yaw_vel);
  tx_van_data_.yaw_acc = sanitize_float(g.yaw_acc);
  tx_van_data_.pitch = sanitize_float(g.pitch);
  tx_van_data_.pitch_vel = sanitize_float(g.pitch_vel);
  tx_van_data_.pitch_acc = sanitize_float(g.pitch_acc);
  tx_van_data_.nav_mode = nav_mode;
  tx_van_data_.vx = sanitize_float(vx);
  tx_van_data_.wz = sanitize_float(wz);
  tx_van_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_van_data_),
    sizeof(tx_van_data_) - sizeof(tx_van_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_van_data_), sizeof(tx_van_data_));
  } catch (const std::exception & e) {
    warn_write_failed(e.what());
  }
}

void Gimbal::send_combined_omni(
  const VisionToGimbal & g, uint8_t nav_mode, float vx, float vy, float wz)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_van_omni_data_.mode = g.mode;
  tx_van_omni_data_.yaw = sanitize_float(g.yaw);
  tx_van_omni_data_.yaw_vel = sanitize_float(g.yaw_vel);
  tx_van_omni_data_.yaw_acc = sanitize_float(g.yaw_acc);
  tx_van_omni_data_.pitch = sanitize_float(g.pitch);
  tx_van_omni_data_.pitch_vel = sanitize_float(g.pitch_vel);
  tx_van_omni_data_.pitch_acc = sanitize_float(g.pitch_acc);
  tx_van_omni_data_.nav_mode = nav_mode;
  tx_van_omni_data_.vx = sanitize_float(vx);
  tx_van_omni_data_.vy = sanitize_float(vy);
  tx_van_omni_data_.wz = sanitize_float(wz);
  tx_van_omni_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_van_omni_data_),
    sizeof(tx_van_omni_data_) - sizeof(tx_van_omni_data_.crc16));

  try {
    serial_.write(
      reinterpret_cast<uint8_t *>(&tx_van_omni_data_), sizeof(tx_van_omni_data_));
  } catch (const std::exception & e) {
    warn_write_failed(e.what());
  }
}

size_t Gimbal::read(uint8_t * buffer, size_t size, bool & io_error)
{
  io_error = false;
  try {
    return serial_.read(buffer, size);
  } catch (const std::exception & e) {
    io_error = true;
    return 0;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");

  // 自同步累积缓冲：
  // 每次只请求补齐一帧（最多 47 字节），避免 serial::read 等满大块缓冲把多帧攒到一起
  // 导致 500Hz 下连续多帧共享同一个接收时刻。
  constexpr size_t kFrame = sizeof(GimbalToVision);
  std::vector<uint8_t> acc;
  acc.reserve(256);
  uint8_t chunk[kFrame];

  // MCU 微秒时间戳 -> 主机 steady_clock 最小延迟偏移跟踪器（消除 USB 批量抖动）
  // 使用 int64 基准偏移 + double 残差（始终在毫秒级），避免长时间运行后 double 精度退化。
  bool mcu_ts_synced = false;
  uint32_t last_mcu_ts_us = 0;
  int64_t mcu_us_unwrapped = 0;
  int64_t mcu_base_offset_ns = 0;
  double mcu_offset_err_ns = 0.0;

  auto last_ok = std::chrono::steady_clock::now();
  auto hz_win = last_ok;
  int hz_count = 0;
  int io_err_streak = 0;
  constexpr double link_timeout_s = 2.0;  // 连续 2s 收不到合法帧才认为链路断了
  constexpr int kIoErrReconnectThreshold = 5;

  while (!quit_) {
    // ---- 看门狗：连续 IO 异常（USB 热拔插断开）或超过 2s 无合法帧时立即重连
    auto now = std::chrono::steady_clock::now();
    if (io_err_streak >= kIoErrReconnectThreshold || tools::delta_time(now, last_ok) > link_timeout_s) {
      tools::logger()->warn(
        "[Gimbal] Link lost ({}), attempting to reconnect...",
        io_err_streak >= kIoErrReconnectThreshold ? "serial I/O error" : "no valid frame for 2.0s");
      reconnect();
      acc.clear();
      mcu_ts_synced = false;
      io_err_streak = 0;
      last_ok = std::chrono::steady_clock::now();
      continue;
    }

    // ---- 按需单帧读（最多阻塞 kReadTimeoutMs）
    const size_t want = (acc.size() < kFrame) ? (kFrame - acc.size()) : kFrame;
    bool io_error = false;
    const size_t n = read(chunk, want, io_error);
    if (io_error) {
      io_err_streak++;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    io_err_streak = 0;
    if (n == 0) continue;

    // 防止长期垃圾数据把缓冲撑大
    if (acc.size() > kFrame * 8) {
      acc.erase(acc.begin(), acc.end() - static_cast<std::ptrdiff_t>(kFrame));
    }
    acc.insert(acc.end(), chunk, chunk + n);

    // ---- 从缓冲里切出完整帧
    while (acc.size() >= kFrame) {
      if (!(acc[0] == 'S' && acc[1] == 'P')) {
        // 没对齐：滑到下一个可能的帧头（可能是 'S'，也可能是 'P' 后紧跟 'S'）
        auto it = std::find(acc.begin() + 1, acc.end(), static_cast<uint8_t>('S'));
        acc.erase(acc.begin(), it);
        continue;
      }

      std::memcpy(&rx_data_, acc.data(), kFrame);
      if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), kFrame)) {
        // 假帧头：只滑 1 字节重新找同步，不能整帧丢（真帧头可能在里面）
        acc.erase(acc.begin());
        continue;
      }
      acc.erase(acc.begin(), acc.begin() + kFrame);

      const auto rx_t = std::chrono::steady_clock::now();
      last_ok = rx_t;

      // 将 MCU 32 位微秒时间戳映射到主机 steady_clock（抗 71 分钟回绕、抗 MCU 重启、消 USB 抖动）
      auto imu_t = rx_t;
      bool duplicate_mcu_ts = false;
      if (rx_data_.timestamp_us != 0U) {
        const int64_t rx_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(rx_t.time_since_epoch()).count();
        if (!mcu_ts_synced) {
          last_mcu_ts_us = rx_data_.timestamp_us;
          mcu_us_unwrapped = static_cast<int64_t>(rx_data_.timestamp_us);
          mcu_base_offset_ns = rx_ns - mcu_us_unwrapped * 1000LL;
          mcu_offset_err_ns = 0.0;
          mcu_ts_synced = true;
        } else {
          const uint32_t delta_us = rx_data_.timestamp_us - last_mcu_ts_us;
          if (delta_us == 0U) {
            // 同一 IMU 采样时刻重发（IMU 尚未更新）：不触发重同步，也不重复写入历史姿态
            duplicate_mcu_ts = true;
          } else if (delta_us > 5000000U) {
            // 超过 5s 或 MCU 重启：重新对齐时钟偏移
            last_mcu_ts_us = rx_data_.timestamp_us;
            mcu_us_unwrapped = static_cast<int64_t>(rx_data_.timestamp_us);
            mcu_base_offset_ns = rx_ns - mcu_us_unwrapped * 1000LL;
            mcu_offset_err_ns = 0.0;
          } else {
            last_mcu_ts_us = rx_data_.timestamp_us;
            mcu_us_unwrapped += static_cast<int64_t>(delta_us);
            const double sample_err_ns =
              static_cast<double>((rx_ns - mcu_us_unwrapped * 1000LL) - mcu_base_offset_ns);
            const double diff_ns = sample_err_ns - mcu_offset_err_ns;
            if (std::abs(diff_ns) > 100e6) {
              // 偏离超过 100ms：硬重同步
              mcu_base_offset_ns = rx_ns - mcu_us_unwrapped * 1000LL;
              mcu_offset_err_ns = 0.0;
            } else if (sample_err_ns < mcu_offset_err_ns) {
              // 更低延迟的包：快速向下贴合最小传输延迟包络
              mcu_offset_err_ns = sample_err_ns;
            } else {
              // 极慢向上漂移，跟踪晶振频偏而不跟随 USB 抖动
              mcu_offset_err_ns += diff_ns * 0.0005;
            }
          }
        }
        const int64_t est_ns =
          mcu_us_unwrapped * 1000LL + mcu_base_offset_ns + static_cast<int64_t>(mcu_offset_err_ns);
        imu_t = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(est_ns));
      }

      // 校验四元数有限性与模长范围（与电控 vision_task.c 一致）
      const double qw = rx_data_.q[0];
      const double qx = rx_data_.q[1];
      const double qy = rx_data_.q[2];
      const double qz = rx_data_.q[3];
      const double norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
      const bool q_ok = std::isfinite(norm_sq) && norm_sq >= 0.25 && norm_sq <= 4.0;
      Eigen::Quaterniond q =
        q_ok ? Eigen::Quaterniond(qw, qx, qy, qz).normalized() : Eigen::Quaterniond::Identity();

      hz_count++;
      double measured_hz = -1.0;
      const double hz_dt = tools::delta_time(rx_t, hz_win);
      if (hz_dt >= 1.0) {
        measured_hz = hz_count / hz_dt;
        hz_count = 0;
        hz_win = rx_t;
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);

        // 保持四元数半球符号连续，避免 slerp 在 q 与 -q 之间绕大圈
        if (q_ok && !history_.empty() && q.dot(history_.back().second) < 0.0) {
          q.coeffs() = -q.coeffs();
        }
        if (q_ok && !duplicate_mcu_ts) {
          // 保证 history_ 时间严格递增（若重同步瞬间相等则顺延 1us）
          if (!history_.empty() && imu_t <= history_.back().first) {
            imu_t = history_.back().first + std::chrono::microseconds(1);
          }
          history_.emplace_back(imu_t, q);
          if (history_.size() > kHistoryMaxSize) history_.pop_front();
        } else if (history_.empty()) {
          history_.emplace_back(imu_t, q);
        }

        last_rx_time_ = rx_t;
        rx_seq_++;
        if (measured_hz >= 0.0) rx_hz_ = measured_hz;

        state_.yaw = sanitize_float(rx_data_.yaw);
        state_.yaw_vel = sanitize_float(rx_data_.yaw_vel);
        state_.pitch = sanitize_float(rx_data_.pitch);
        state_.pitch_vel = sanitize_float(rx_data_.pitch_vel);
        state_.bullet_speed = sanitize_float(rx_data_.bullet_speed);
        state_.bullet_count = rx_data_.bullet_count;
        state_.timestamp_us = rx_data_.timestamp_us;

        switch (rx_data_.mode) {
          case 0:
            mode_ = GimbalMode::IDLE;
            break;
          case 1:
            mode_ = GimbalMode::AUTO_AIM;
            break;
          case 2:
            mode_ = GimbalMode::SMALL_BUFF;
            break;
          case 3:
            mode_ = GimbalMode::BIG_BUFF;
            break;
          default:
            mode_ = GimbalMode::IDLE;
            tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
            break;
        }
      }

      if (q_ok && !duplicate_mcu_ts) queue_.push({q, imu_t});
      rx_cv_.notify_all();
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  constexpr int kMaxRetry = 10;
  for (int i = 0; i < kMaxRetry && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, kMaxRetry);

    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      try {
        serial_.close();
      } catch (...) {
      }

      // 关键：不要在 open 之前 sleep。
      // 原实现在 close 后无条件 sleep(1s) 再 open，等于每秒有 1 秒窗口
      // 既不能读也不能写——主线程 send 全抛 PortNotOpenedException，
      // 姿态队列也被顺带清空，于是 serial_live 恒 false。
      try {
        serial_.setBaudrate(baudrate_);
        serial_.open();
        auto timeout = serial::Timeout::simpleTimeout(kReadTimeoutMs);
        serial_.setTimeout(timeout);
        try {
          serial_.setDTR(true);
        } catch (...) {
        }
        // 不要清空 history_ / queue_：避免打断正在进行的姿态插值区间。
        tools::logger()->info("[Gimbal] Reconnected serial successfully.");
        return;
      } catch (const std::exception & e) {
        tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
}

}  // namespace io
