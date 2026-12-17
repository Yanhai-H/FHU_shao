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
  /// usb_throughput_mbs / usb_max_fps: -1 = 不改（沿用相机当前值），
  /// 0 = 最大（关闭吞吐限制 / 自动最大帧率），>0 = 指定值（吞吐单位 MB/s）。
  /// usb_pixel_format: 空 = 不改；例如 "BayerRG8"（开流前设置）。
  /// usb_roi_width / usb_roi_height: 0 = 全幅；>0 = 居中裁切到该宽高（开流前设置，提高帧率）。
  HikRobot(
    double exposure_ms, double gain, const std::string & vid_pid,
    double usb_throughput_mbs = -1.0, double usb_max_fps = -1.0,
    const std::string & usb_pixel_format = "", int usb_roi_width = 0, int usb_roi_height = 0);
  ~HikRobot() override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;
  bool try_read(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms) override;

  void set_exposure_ms(double ms) override;
  void set_gain(double gain) override;

  // 功能13：传输速率热调（真正的 MV_CC_Set* 在采集线程里执行，避免跨线程调 SDK）
  void set_throughput_limit(double limit) override;
  void set_max_fps(double fps) override;
  void set_roi(int w, int h) override;
  bool stats(CameraStats & s) override;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  std::mutex param_mutex_;  // exposure_us_ / gain_ / 传输参数 同时被 daemon 线程与调参线程访问
  double exposure_us_;
  double gain_;
  double throughput_limit_mbs_;  // -1 不改；0 最大；>0 上限（MB/s）
  double max_fps_;           // -1 不改；0 最大；>0 上限
  std::string pixel_format_;
  int roi_width_;            // ROI 宽：0 = 全幅；>0 = 指定宽（居中裁切）
  int roi_height_;           // ROI 高：0 = 全幅；>0 = 指定高
  std::atomic<bool> tune_dirty_{false};
  double applied_tp_ = -2;
  double applied_fps_ = -2;
  int applied_roi_w_ = -2;   // 最近一次已下发给相机的 ROI 请求值（与 roi_width_ 比较判断是否需要重设）
  int applied_roi_h_ = -2;
  int full_w_ = 0;           // 传感器全幅（Width/Height 节点的 nMax），只读一次
  int full_h_ = 0;

  std::mutex stats_mutex_;
  CameraStats stats_;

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

  // ---- 功能13：USB 链路 / 吞吐 / 帧率
  void read_usb_sysfs();            // 读 sysfs 协商速率与代际
  void apply_throughput(double limit_mbs);  // <=0 关闭限制；>0 设上限（MB/s）
  void apply_max_fps(double fps);       // <=0 最大帧率；>0 设帧率
  void apply_roi_nodes(int w, int h);   // 只改 Width/Height/Offset 节点（调用方负责停流）
  void apply_roi(int w, int h);         // 热调 ROI：停流 → 改节点 → 清旧帧 → 开流
  void refresh_stats();             // 读回相机当前状态到 stats_
  void log_link_info();             // 开流前打印一行链路信息
};

}  // namespace io

#endif  // IO__HIKROBOT_HPP
