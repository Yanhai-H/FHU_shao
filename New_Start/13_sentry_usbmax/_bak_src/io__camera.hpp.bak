#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

namespace io
{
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
};

class Camera
{
public:
  Camera(const std::string & config_path);
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  bool try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms);

  void set_exposure_ms(double ms);
  void set_gain(double gain);

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP