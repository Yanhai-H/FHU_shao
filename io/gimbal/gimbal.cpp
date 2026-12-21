#include "gimbal.hpp"

#include <algorithm>
#include <cstring>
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
  const long long prev = g_last_write_warn_ms.load();
  if (t - prev < 1000) return;
  g_last_write_warn_ms.store(t);
  tools::logger()->warn("[Gimbal] Failed to write serial: {}", what);
}

/// read 的超时时间。设成 20ms 有两个作用：
/// 1. 让 read 变成"阻塞但有限"——没数据时线程睡觉，而不是空转烧 CPU；
/// 2. 10Hz 下位机一包 43B 约 97ms 到齐，20ms 只能拿到部分字节，
///    所以上层必须用自同步累积缓冲解析，不能指望一次 read 读满一帧。
constexpr uint32_t kReadTimeoutMs = 20;
}  // namespace

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");

  try {
    serial_.setPort(com_port);
    serial_.open();
    // 必须显式设超时！serial 库默认 Timeout() 全 0 → VMIN=0/VTIME=0
    // → read() 立即返回 0（完全非阻塞），read_thread 会空转数万次/秒。
    auto timeout = serial::Timeout::simpleTimeout(kReadTimeoutMs);
    serial_.setTimeout(timeout);
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  queue_.pop();
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  serial_.close();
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

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [q_a, t_a] = queue_.pop();
    auto [q_b, t_b] = queue_.front();
    auto t_ab = tools::delta_time(t_a, t_b);
    auto t_ac = tools::delta_time(t_a, t);
    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;

    return q_c;
  }
}

bool Gimbal::try_q(
  Eigen::Quaterniond & out, std::chrono::steady_clock::time_point t, int timeout_ms)
{
  using namespace std::chrono;
  const auto to = milliseconds(timeout_ms);

  std::tuple<Eigen::Quaterniond, steady_clock::time_point> a, b;

  if (!queue_.pop_for(a, to)) return false;
  // 短时间内只有一帧，没法定区间插值，直接用最新那帧
  if (!queue_.pop_for(b, to)) {
    out = std::get<0>(a).normalized();
    return true;
  }

  const auto & q_a = std::get<0>(a);
  const auto & q_b = std::get<0>(b);
  const auto t_ab = tools::delta_time(std::get<1>(b), std::get<1>(a));
  if (!(t_ab > 1e-9)) {
    out = q_b.normalized();
    return true;
  }

  const double alpha = std::clamp(tools::delta_time(t, std::get<1>(a)) / t_ab, 0.0, 1.0);
  out = q_a.slerp(alpha, q_b).normalized();
  return true;
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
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
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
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
  tx_nav_data_.vx = vx;
  tx_nav_data_.wz = wz;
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
  tx_van_data_.yaw = g.yaw;
  tx_van_data_.yaw_vel = g.yaw_vel;
  tx_van_data_.yaw_acc = g.yaw_acc;
  tx_van_data_.pitch = g.pitch;
  tx_van_data_.pitch_vel = g.pitch_vel;
  tx_van_data_.pitch_acc = g.pitch_acc;
  tx_van_data_.nav_mode = nav_mode;
  tx_van_data_.vx = vx;
  tx_van_data_.wz = wz;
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
  tx_van_omni_data_.mode = g.mode;
  tx_van_omni_data_.yaw = g.yaw;
  tx_van_omni_data_.yaw_vel = g.yaw_vel;
  tx_van_omni_data_.yaw_acc = g.yaw_acc;
  tx_van_omni_data_.pitch = g.pitch;
  tx_van_omni_data_.pitch_vel = g.pitch_vel;
  tx_van_omni_data_.pitch_acc = g.pitch_acc;
  tx_van_omni_data_.nav_mode = nav_mode;
  tx_van_omni_data_.vx = vx;
  tx_van_omni_data_.vy = vy;
  tx_van_omni_data_.wz = wz;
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

size_t Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size);
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return 0;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");

  // 自同步累积缓冲：read 只保证"读到多少算多少"，
  // 一帧 43B 在 10Hz 下要 97ms 才到齐，绝不可能一次 read 读满。
  // 原实现把"读到的字节数 != 请求字节数"当失败直接丢，
  // 只要有一次半包，后续就会永久错位 1 字节（帧头再也对不上）。
  std::vector<uint8_t> acc;
  acc.reserve(512);
  uint8_t chunk[128];

  auto last_ok = std::chrono::steady_clock::now();
  constexpr double link_timeout_s = 2.0;  // 连续 2s 收不到合法帧才认为链路断了

  while (!quit_) {
    // ---- 看门狗：按"多久没收到合法帧"判断，不再按失败次数
    auto now = std::chrono::steady_clock::now();
    if (tools::delta_time(now, last_ok) > link_timeout_s) {
      tools::logger()->warn(
        "[Gimbal] No valid frame for {:.1f}s, attempting to reconnect...", link_timeout_s);
      reconnect();
      acc.clear();
      last_ok = std::chrono::steady_clock::now();
      continue;
    }

    // ---- 有多少读多少（最多阻塞 kReadTimeoutMs）
    const size_t n = read(chunk, sizeof(chunk));
    if (n == 0) continue;
    acc.insert(acc.end(), chunk, chunk + n);

    // ---- 从缓冲里切出完整帧
    constexpr size_t kFrame = sizeof(GimbalToVision);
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

      last_ok = std::chrono::steady_clock::now();

      Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
      queue_.push({q, last_ok});

      std::lock_guard<std::mutex> lock(mutex_);

      state_.yaw = rx_data_.yaw;
      state_.yaw_vel = rx_data_.yaw_vel;
      state_.pitch = rx_data_.pitch;
      state_.pitch_vel = rx_data_.pitch_vel;
      state_.bullet_speed = rx_data_.bullet_speed;
      state_.bullet_count = rx_data_.bullet_count;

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
        serial_.open();
        auto timeout = serial::Timeout::simpleTimeout(kReadTimeoutMs);
        serial_.setTimeout(timeout);
        // 不要 queue_.clear()：清空会打断插值区间，把刚收到的好数据也一起丢掉。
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