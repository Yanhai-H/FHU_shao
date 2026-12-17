#include "camera.hpp"

#include <stdexcept>

#include "hikrobot/hikrobot.hpp"
#ifdef SP_ENABLE_MINDVISION
#include "mindvision/mindvision.hpp"
#endif
#include "tools/yaml.hpp"

namespace io
{
Camera::Camera(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");

  if (camera_name == "mindvision") {
#ifdef SP_ENABLE_MINDVISION
    auto gamma = tools::read<double>(yaml, "gamma");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<MindVision>(exposure_ms, gamma, vid_pid);
#else
    // 本工程默认是"海康专用构建"：不编迈德威视后端，二进制里没有 libMVSDK.so，
    // 这样即使系统装过大华 MVviewer（同名库、缺 CameraSetAeState）也不会冲突。
    throw std::runtime_error(
      "camera_name=mindvision，但本次构建未启用迈德威视后端（默认只编海康）。\n"
      "  原因：大华的 libMVSDK.so 与迈德威视同名，会导致 "
      "undefined symbol: CameraSetAeState。\n"
      "  解决：把配置里的 camera_name 改成 hikrobot；\n"
      "        或 cmake -DSP_ENABLE_MINDVISION=ON .. 后重新编译。");
#endif
  }

  else if (camera_name == "hikrobot") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<HikRobot>(exposure_ms, gain, vid_pid);
  }

  else {
    throw std::runtime_error("Unknow camera_name: " + camera_name + "!");
  }
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  camera_->read(img, timestamp);
}

bool Camera::try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms)
{
  return camera_->try_read(img, timestamp, timeout_ms);
}

void Camera::set_exposure_ms(double ms) { camera_->set_exposure_ms(ms); }

void Camera::set_gain(double gain) { camera_->set_gain(gain); }

}  // namespace io