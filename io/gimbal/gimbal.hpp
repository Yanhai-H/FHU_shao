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

/// 合并帧（云台指令 + 底盘导航，**一次 write 发完**），38 字节，帧头 'S','X'。
///
/// 为什么是 38 而不是 29+13=42：
///   两帧各有 2 B 帧头和 2 B CRC，合并后这三段只留一份 → 42 - 4 = 38。
///
/// ⚠ 帧头必须换新（'S','X'），不能继续用 'S','P' + 42 字节：
///   电控旧固件按"固定 29 字节"切帧，长度一变它会把第 30 字节起当成下一帧帧头，
///   整条链接永久错位。换帧头则旧固件是"不认识就丢"，不会错位。
///
/// 云台 6 个 float 的顺序与 VisionToGimbal 完全一致（偏移都后移 0 字节，
/// 只有帧头/crc 的位置变了），电控改起来只需要改长度常量和导航字段解析。
struct __attribute__((packed)) VisionNavFrame
{
  uint8_t head[2] = {'S', 'X'};
  uint8_t mode;  // 云台：0: 不控制, 1: 控制云台但不开火, 2: 控制云台且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint8_t nav_mode;  // 底盘：0: 停车, 1: 按 vx/wz 走, 2: 急停
  float vx;          // 前进速度，m/s（正=前进）
  float wz;          // 转向角速度，rad/s（正=左转）
  uint16_t crc16;    // CRC-16/MCRF4XX，覆盖 0..35，小端
};

static_assert(sizeof(VisionNavFrame) == 38, "VisionNavFrame 必须是 38 字节（协议固定）");

/// 全向底盘合并帧（42 字节，帧头 'S','Y'）：在 38 B 的 vx/wz 之间插入 vy。
///
/// 4 轮全向轮（正方形四顶点）底盘需要 (vx, vy, wz) 三自由度，才能边走边保持车体
/// 朝向不旋转；必须新增帧头 'S','Y'（长度 38→42 变了，继续用 'S','X' 会让旧固件
/// 永久错位）。布局：0..26 与 'S','X' 完全一致，27 nav_mode，28 vx，32 vy，36 wz，
/// 40..41 CRC（覆盖 0..39）。
struct __attribute__((packed)) VisionNavOmniFrame
{
  uint8_t head[2] = {'S', 'Y'};
  uint8_t mode;  // 云台：0 不控制 / 1 控云台 / 2 控云台+开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint8_t nav_mode;  // 底盘：0 停车 / 1 按 vx/vy/wz 走 / 2 急停
  float vx;          // 前进 m/s（正=车体前）
  float vy;          // 横移 m/s（正=车体左；全向轮）
  float wz;          // 转向 rad/s（正=左转；不旋转模式恒 0）
  uint16_t crc16;    // CRC-16/MCRF4XX，覆盖 0..39，小端
};

static_assert(sizeof(VisionNavOmniFrame) == 42, "VisionNavOmniFrame 必须是 42 字节（协议固定）");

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

  /// 发一帧**合并帧**（38 字节，帧头 'S','X'）：云台指令 + 底盘导航一次 write。
  ///
  /// 与 send()+send_nav() 二选一：合并模式下每拍只写一次串口，下位机永远不会
  /// 在一次 read 里拿到"29 B 之后紧跟 13 B"这种半包情形。
  /// g 里的 head/crc16 字段不参与打包（合并帧有自己的帧头和 CRC）。
  void send_combined(const VisionToGimbal & g, uint8_t nav_mode, float vx, float wz);

  /// 全向底盘合并帧（42 字节，帧头 'S','Y'）：云台 + 导航(vx, vy, wz) 一次 write。
  void send_combined_omni(
    const VisionToGimbal & g, uint8_t nav_mode, float vx, float vy, float wz);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;
  std::mutex serial_mutex_;

  GimbalToVision rx_data_;
  VisionToGimbal tx_data_;
  NavToChassis tx_nav_data_;   // 独立缓冲：导航帧与云台帧各自算 CRC，互不影响
  VisionNavFrame tx_van_data_;  // 合并帧缓冲（与上面两个互不干扰，可同时存在）
  VisionNavOmniFrame tx_van_omni_data_;  // 全向 42 B 合并帧缓冲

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