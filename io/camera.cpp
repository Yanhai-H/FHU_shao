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

    // ---- 功能13：可选的 USB 传输参数（不写这些键时行为与以前完全一致）
    //   usb_throughput_limit_mbs: 缺省不改；0 = 最大(关闭限制)；>0 = 指定上限（MB/s）
    //   usb_max_fps:               缺省不改；0 = 最大帧率；>0 = 指定帧率上限
    //   usb_pixel_format:          空 = 不改；例如 "BayerRG8"（1 字节/像素，最省带宽）
    //   usb_roi_width / usb_roi_height: 0/缺省 = 全幅；>0 = 居中裁切到该宽高（提高帧率）
    double usb_tp = -1.0;
    double usb_fps = -1.0;
    std::string usb_pix;
    int usb_roi_w = 0, usb_roi_h = 0;
    if (yaml["usb_throughput_limit_mbs"]) usb_tp = yaml["usb_throughput_limit_mbs"].as<double>();
    if (yaml["usb_max_fps"]) usb_fps = yaml["usb_max_fps"].as<double>();
    if (yaml["usb_pixel_format"]) usb_pix = yaml["usb_pixel_format"].as<std::string>();
    if (yaml["usb_roi_width"]) usb_roi_w = yaml["usb_roi_width"].as<int>();
    if (yaml["usb_roi_height"]) usb_roi_h = yaml["usb_roi_height"].as<int>();

    camera_ = std::make_unique<HikRobot>(
      exposure_ms, gain, vid_pid, usb_tp, usb_fps, usb_pix, usb_roi_w, usb_roi_h);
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

void Camera::set_throughput_limit(double limit) { camera_->set_throughput_limit(limit); }

void Camera::set_max_fps(double fps) { camera_->set_max_fps(fps); }

void Camera::set_roi(int w, int h) { camera_->set_roi(w, h); }

bool Camera::stats(CameraStats & s) { return camera_->stats(s); }

}  // namespace io
