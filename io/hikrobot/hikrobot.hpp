#ifndef IO__HIKROBOT_HPP
#define IO__HIKROBOT_HPP

#include <atomic>
#include <chrono>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>

#include "MvCameraControl.h"
#include "io/camera.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class HikRobot : public CameraBase
{
public:
  HikRobot(double exposure_ms, double gain, const std::string & vid_pid);
  ~HikRobot() override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;
  bool try_read(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms) override;

  void set_exposure_ms(double ms) override;
  void set_gain(double gain) override;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  std::mutex param_mutex_;  // exposure_us_ / gain_ 同时被 daemon 线程与调参线程访问
  double exposure_us_;
  double gain_;

  std::thread daemon_thread_;
  std::atomic<bool> daemon_quit_;

  void * handle_;
  std::thread capture_thread_;
  std::atomic<bool> capturing_;
  std::atomic<bool> capture_quit_;
  // 队列深度 1。第二个模板参数 PopWhenFull=true 表示"满了就丢最旧的、留最新的"。
  // 默认的 false 是"丢新帧、留旧帧"，消费端拿到的永远是上一帧，自瞄会多一帧延迟。
  tools::ThreadSafeQueue<CameraData, true> queue_;
  int vid_, pid_;
  // 连续重开失败的次数。只有连设备都打不开时才值得做 USB 复位；
  // 单纯"取不到帧"就复位会让设备反复重新枚举、MVS 客户端掉线，还要求 root。
  int reopen_count_ = 0;

  void capture_start();
  void capture_stop();

  void set_float_value(const std::string & name, double value);
  void set_enum_value(const std::string & name, unsigned int value);

  void set_vid_pid(const std::string & vid_pid);
  void reset_usb() const;
};

}  // namespace io

#endif  // IO__HIKROBOT_HPP