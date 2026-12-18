#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

namespace io
{
/// 相机链路 / 传输状态快照（功能13：USB 速率与吞吐调试用）。
/// 只有实现了该接口的后端（海康）会填有效值；其它后端 stats() 返回 false。
struct CameraStats
{
  bool valid = false;
  int usb_speed_mbps = 0;       // sysfs 协商速率：480 / 5000 / 10000 / 20000
  std::string usb_gen;          // "USB 3.2 Gen1 / 3.0 (5 Gbps)" 之类
  int link_speed_mbps = 0;      // DeviceLinkSpeed 节点（Mbps）
  double tp_limit_mbs = 0;      // DeviceLinkThroughputLimit 当前值（MB/s）
  double tp_min_mbs = 0;        // 可设下限（MB/s）
  double tp_max_mbs = 0;        // 可设上限（MB/s）
  int tp_mode = -1;             // DeviceLinkThroughputLimitMode 枚举原始值
  std::string tp_mode_str;      // "On" / "Off"
  std::string tp_unit = "Mbps"; // 设备原始节点单位（Mbps 或 B/s，按 nMax 量级判断）
  double fps_set = 0;           // AcquisitionFrameRate（设定值）
  double fps_min = 0;
  double fps_max = 0;           // AcquisitionFrameRate 最大可设值
  double fps_result = 0;        // ResultingFrameRate（相机实际生效上限）
  bool fps_enable = false;      // AcquisitionFrameRateEnable
  int payload_bytes = 0;        // PayloadSize（每帧字节）
  int width = 0;
  int height = 0;
  unsigned int pixel_format = 0;
  double capture_fps = 0;       // 采集线程实测帧率
  double bandwidth_mbps = 0;    // capture_fps * payload_bytes / 1e6（MB/s）
  double exposure_ms = 0;       // ExposureTime 当前值（ms，功能13 调参回显用）
  double gain_db = 0;           // Gain 当前值（dB，功能13 调参回显用）
};

class CameraBase
{
public:
  virtual ~CameraBase() = default;
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;

  // 带超时的取帧：timeout_ms 内没拿到新帧就返回 false，不永久阻塞。
  // 后台线程靠它做"可被打断的循环"，否则退出时 join 会永远等下去。
  // 默认实现退化成阻塞 read，只有实现了超时的后端（海康）才真正生效。
  virtual bool try_read(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int /*timeout_ms*/)
  {
    read(img, timestamp);
    return true;
  }

  // 运行时改曝光/增益：默认空实现，支持的实现（海康）覆盖它。
  // 用于调参面板热更新，不必重建相机对象。
  virtual void set_exposure_ms(double /*ms*/) {}
  virtual void set_gain(double /*gain*/) {}

  // 功能13：相机传输速率热调。
  //   set_throughput_limit: <=0 = 取消限制（最大带宽）；>0 = 指定上限（MB/s）
  //   set_max_fps:          <=0 = 最大帧率；>0 = 指定帧率上限
  //   set_roi:              ROI 分辨率热调（只支持 ROI 裁切的后端，如海康）
  //                         w/h <= 0 = 该维全幅；>0 = 指定宽高，居中裁切。
  //                         裁切缩小视场（不是像素合并），但行数/每帧字节数减少 → 帧率提高
  //                         （MV-CS060-10UC-PRO 实测 3072x2048 59.6fps → 1920x1080 113fps）。
  virtual void set_throughput_limit(double /*limit*/) {}
  virtual void set_max_fps(double /*fps*/) {}
  virtual void set_roi(int /*w*/, int /*h*/) {}
  virtual bool stats(CameraStats & /*s*/) { return false; }
};

class Camera
{
public:
  Camera(const std::string & config_path);
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  bool try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms);

  void set_exposure_ms(double ms);
  void set_gain(double gain);
  void set_throughput_limit(double limit);
  void set_max_fps(double fps);
  void set_roi(int w, int h);
  bool stats(CameraStats & s);

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
