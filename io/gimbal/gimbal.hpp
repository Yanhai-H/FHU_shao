#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4];    // wxyz顺序
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;  // 子弹累计发送次数
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) <= 64);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint16_t crc16;
};

static_assert(sizeof(VisionToGimbal) <= 64);

/// 独立的导航帧（我方 → 底盘），**不替代也不修改** 上面的 29 字节云台帧。
///
/// 为什么另起一帧而不是往 VisionToGimbal 尾部加字段：
///   电控是按"固定 29 字节"切帧的，长度一变它整条链接就错位。
/// 为什么只有 13 字节：
///   底盘只需要"走多快 + 转多快 + 停不停"，序号/时间戳对电控无用（它永远按最新帧走）。
///
/// 帧头故意用 'S','N'（Nav），和云台帧的 'S','P' 区分开，
/// 接收端可以只凭前两字节分流，不必先知道长度。
struct __attribute__((packed)) NavToChassis
{
  uint8_t head[2] = {'S', 'N'};
  uint8_t mode;  // 0: 停车（默认安全态）, 1: 按 vx/wz 走, 2: 急停
  float vx;      // 前进速度，m/s（正=前进）
  float wz;      // 转向角速度，rad/s（正=左转，右手系绕 z）
  uint16_t crc16;
};

static_assert(sizeof(NavToChassis) == 13, "NavToChassis 必须是 13 字节（协议固定）");

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  /// 带超时的取姿态：timeout_ms 内没有新数据就返回 false（不永久阻塞）。
  /// q() 内部是死等队列，后台线程一旦卡在里面，退出时 join 就会永远等下去。
  bool try_q(
    Eigen::Quaterniond & out, std::chrono::steady_clock::time_point t, int timeout_ms);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(io::VisionToGimbal VisionToGimbal);

  /// 发一帧导航速度（13 字节，帧头 'S','N'）。
  /// 与 send() 共用同一个串口句柄，都在主循环里同步调用，所以不会交错。
  /// mode=0 表示停车（电控应忽略 vx/wz 并刹停）。
  void send_nav(uint8_t mode, float vx, float wz);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  VisionToGimbal tx_data_;
  NavToChassis tx_nav_data_;   // 独立缓冲：导航帧与云台帧各自算 CRC，互不影响

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  /// 返回实际读到的字节数（不保证等于 size）。
  /// 调用方必须用累积缓冲自己拼帧，不能把"读不满"当失败。
  size_t read(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();};

}  // namespace io

#endif  // IO__GIMBAL_HPP