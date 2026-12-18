#include "hikrobot.hpp"

#include <dirent.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

#include <libusb-1.0/libusb.h>

#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace
{
/// 从 sysfs 读一个文本文件并去掉首尾空白；失败返回空串
std::string read_sysfs(const std::string & path)
{
  std::ifstream in(path);
  if (!in) return {};
  std::string s;
  std::getline(in, s);
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
  return s;
}

/// USB 协商速率(Mbps) → 代际文字。sysfs speed: 480 / 5000 / 10000 / 20000
std::string usb_gen_label(int speed_mbps, int ver_x100)
{
  std::string label;
  if (speed_mbps >= 20000)
    label = "USB 3.2 Gen2x2 (20 Gbps)";
  else if (speed_mbps >= 10000)
    label = "USB 3.2 Gen2 (10 Gbps)";
  else if (speed_mbps >= 5000)
    label = "USB 3.2 Gen1 / USB 3.0 (5 Gbps)";
  else if (speed_mbps >= 480)
    label = "USB 2.0 (480 Mbps)";
  else if (speed_mbps > 0)
    label = "USB " + std::to_string(speed_mbps) + " Mbps";
  else
    label = "未检测到";

  if (ver_x100 > 0) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), " · bcdUSB %.2f", ver_x100 / 100.0);
    label += buf;
  }
  return label;
}
}  // namespace

namespace io
{
HikRobot::HikRobot(
  double exposure_ms, double gain, const std::string & vid_pid,
  double usb_throughput_mbs, double usb_max_fps, const std::string & usb_pixel_format,
  int usb_roi_width, int usb_roi_height)
: exposure_us_(exposure_ms * 1e3),
  gain_(gain),
  throughput_limit_mbs_(usb_throughput_mbs),
  max_fps_(usb_max_fps),
  pixel_format_(usb_pixel_format),
  roi_width_(usb_roi_width),
  roi_height_(usb_roi_height),
  daemon_quit_(false),
  handle_(nullptr),
  queue_(1),
  vid_(-1),
  pid_(-1)
{
  set_vid_pid(vid_pid);
  if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (capturing_) continue;

      capture_stop();
      // 已经要求退出就别再复位/重开设备了：
      // reset_usb() 会让设备重新枚举，紧接着的 MV_CC_OpenDevice 可能卡上很久，
      // 而 ~HikRobot 正在 join 这个线程 → 表现为 Ctrl+C 之后进程"退不掉"。
      if (daemon_quit_) break;

      // 重开策略：前两次只歇一会儿重开流，连续失败到第 3 次才做 USB 复位。
      // 单纯"取不到帧"（NODATA）并不需要复位 USB —— 复位会让设备重新枚举、
      // MVS 客户端掉线，还要 root 权限，日志上还会刷 "Reset usb successfully"。
      // 但相机真卡死时又只有复位能救，所以保留"每 3 次兜底复位一次"。
      if (++reopen_count_ >= 3) {
        reopen_count_ = 0;
        reset_usb();
        // 复位会让设备重新枚举，通常需要 1~2 s 才会重新出现。
        // 若立刻重试 MV_CC_EnumDevices，设备仍在枚举过程中，必然返回
        // 0x80000006 (MV_E_RESOURCE)，于是 100ms 一轮地反复复位自己，
        // 永远等不到枚举完成（日志表现为 Reset usb successfully 刷屏）。
        for (int i = 0; i < 15 && !daemon_quit_; ++i) std::this_thread::sleep_for(100ms);
      } else {
        for (int i = 0; i < 5 && !daemon_quit_; ++i) std::this_thread::sleep_for(100ms);
      }
      if (daemon_quit_) break;
      capture_start();
    }

    capture_stop();

    tools::logger()->info("HikRobot's daemon thread stopped.");
  }};
}

HikRobot::~HikRobot()
{
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("HikRobot destructed.");
}

void HikRobot::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  CameraData data;
  queue_.pop(data);

  img = data.img;
  timestamp = data.timestamp;
}

bool HikRobot::try_read(
  cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, int timeout_ms)
{
  CameraData data;
  if (!queue_.pop_for(data, std::chrono::milliseconds(timeout_ms))) return false;

  img = data.img;
  timestamp = data.timestamp;
  return true;
}

void HikRobot::set_exposure_ms(double ms)
{
  std::lock_guard<std::mutex> lock(param_mutex_);
  exposure_us_ = ms * 1e3;
  // 设备还没打开时只记住，等 capture_start 里统一生效
  if (capturing_) set_float_value("ExposureTime", exposure_us_);
}

void HikRobot::set_gain(double gain)
{
  std::lock_guard<std::mutex> lock(param_mutex_);
  gain_ = gain;
  if (capturing_) set_float_value("Gain", gain_);
}

void HikRobot::capture_start()
{
  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list;
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  ret = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[0]);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
    return;
  }

  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  // 必须显式关触发。若相机上一次被 MVS 客户端设成软触发并保存，开流后
  // 一帧都不会来，MV_CC_GetImageBuffer 永远返回 0x80000007 (MV_E_NODATA)，
  // 症状就是"相机明明打开了，但取不到图"。
  set_enum_value("TriggerMode", MV_TRIGGER_MODE_OFF);
  // 同理：单帧采集模式下开流只出一帧就停，之后一直 NODATA。
  // 相机被 MVS 设成 SingleFrame 并掉电保存时，同样表现为"打开了却取不到图"。
  set_enum_value("AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
  {
    std::lock_guard<std::mutex> lock(param_mutex_);
    set_float_value("ExposureTime", exposure_us_);
    set_float_value("Gain", gain_);
  }

  // ---- 功能13：ROI 分辨率（必须在 StartGrabbing 之前设置）
  //   yaml usb_roi_width / usb_roi_height：0 = 全幅；>0 = 居中裁切到指定宽高。
  //   ROI 裁切会缩小视场，但行数 / 每帧字节数减少 → 帧率显著提高
  //   （MV-CS060-10UC-PRO 实测 3072x2048 59.6fps → 1920x1080 113fps / 1280x720 165fps）。
  //   默认（0,0）也显式写一次全幅，避免相机残留上次的 ROI 导致帧尺寸与配置不一致。
  {
    std::lock_guard<std::mutex> lock(param_mutex_);
    full_w_ = 0;
    full_h_ = 0;  // 每次开流重读 Sensor 尺寸（防换型号/相机残留 ROI 干扰）
    apply_roi_nodes(roi_width_, roi_height_);
    applied_roi_w_ = roi_width_;
    applied_roi_h_ = roi_height_;
  }

  // ---- 功能13：USB 传输速率最大化（必须在 StartGrabbing 之前设置）
  // 1) 像素格式：BayerRG8 每像素 1 字节（BGR8 是 3 字节），同带宽下帧率可达 ×3
  if (!pixel_format_.empty()) {
    unsigned int r = MV_CC_SetEnumValueByString(handle_, "PixelFormat", pixel_format_.c_str());
    if (r != MV_OK)
      tools::logger()->warn(
        "[相机] 设置像素格式 {} 失败: {:#x}（沿用相机当前格式）", pixel_format_, r);
    else
      tools::logger()->info("[相机] 像素格式已设为 {}", pixel_format_);
  }
  // 2) 吞吐上限 / 帧率上限（初始值来自 yaml 的 usb_throughput_limit_mbs / usb_max_fps）
  {
    std::lock_guard<std::mutex> lock(param_mutex_);
    if (throughput_limit_mbs_ >= 0) apply_throughput(throughput_limit_mbs_);
    if (max_fps_ >= 0) apply_max_fps(max_fps_);
  }
  read_usb_sysfs();
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.capture_fps = 0;
    stats_.bandwidth_mbps = 0;
  }
  refresh_stats();
  log_link_info();

  // 不再强设 150 fps。sentry 用的 1280×1024 USB 相机跑不到 150 fps，
  // 部分型号会"返回成功但内部状态异常"，随后一直 NODATA。
  // 这里只把相机实际生效的帧率读出来，方便判断是不是被限速了。
  // 开流前把现场参数打一行出来。以后凡是"取不到帧"，这行日志就够定位
  // （格式不认识 / 采集模式不是连续 / 曝光过长 / 带宽不足），不用再单独跑 probe。
  {
    MVCC_ENUMVALUE ev{};
    MVCC_INTVALUE iv{};
    MVCC_FLOATVALUE fv{};

    unsigned int fmt = 0, acq = 0, payload = 0;
    double fps = -1, exp = -1;

    if (MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &fv) == MV_OK) fps = fv.fCurValue;
    if (MV_CC_GetFloatValue(handle_, "ExposureTime", &fv) == MV_OK) exp = fv.fCurValue;
    if (MV_CC_GetEnumValue(handle_, "PixelFormat", &ev) == MV_OK) fmt = ev.nCurValue;
    if (MV_CC_GetEnumValue(handle_, "AcquisitionMode", &ev) == MV_OK) acq = ev.nCurValue;
    if (MV_CC_GetIntValue(handle_, "PayloadSize", &iv) == MV_OK) payload = iv.nCurValue;

    tools::logger()->info(
      "[相机] 格式={:#x} 采集模式={} 曝光={:.2f}ms 实际帧率={:.1f}fps 每帧={}B 增益={:.1f}", fmt,
      acq, exp / 1e3, fps, payload, gain_);
    if (acq != 0 && acq != 2)
      tools::logger()->warn("[相机] 采集模式不是 Continuous，开流后会只出一帧或不出帧");
    if (payload > 5 * 1024 * 1024) {
      CameraStats cs;
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        cs = stats_;
      }
      // 已确认 USB3（>=5000Mbps）就不要再报"确认接的是 USB3"；只有 USB2/读不到速率时才提醒
      if (cs.usb_speed_mbps == 0 || cs.usb_speed_mbps < 5000)
        tools::logger()->warn(
          "[相机] 每帧 {}B 偏大，USB 协商速率 {}Mbps（USB2 约 40MB/s，会一直丢帧）",
          payload, cs.usb_speed_mbps);
    }
  }

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    return;
  }

  // 先置位再起线程：daemon 每 100ms 检查一次 capturing_，若线程还没被调度
  // 就先被判成失败，会白跑一轮 capture_stop + reset_usb。
  capturing_ = true;

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    MV_FRAME_OUT raw;

    int nodata = 0;             // 连续"没拿到可用帧"的次数
    long long dropped_fmt = 0;  // 取到帧但像素格式转不了的次数
    bool first_frame = false;
    auto last_wait_log = std::chrono::steady_clock::now();

    // 功能13：采集线程实测帧率 / 带宽，并定期刷新相机状态
    auto fps_win = std::chrono::steady_clock::now();
    int fps_n = 0;
    auto stats_win = fps_win;

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);

      // 调参面板改了吞吐上限 / 帧率上限 / ROI → 在采集线程里应用（同一线程调 SDK）
      if (tune_dirty_.exchange(false)) {
        int rw, rh;
        double tp, fps;
        {
          std::lock_guard<std::mutex> lock(param_mutex_);
          rw = roi_width_;
          rh = roi_height_;
          tp = throughput_limit_mbs_;
          fps = max_fps_;
        }
        if (rw != applied_roi_w_ || rh != applied_roi_h_) apply_roi(rw, rh);
        if (tp >= 0 && tp != applied_tp_) apply_throughput(tp);
        if (fps >= 0 && fps != applied_fps_) apply_max_fps(fps);
        refresh_stats();
      }

      unsigned int ret;
      unsigned int nMsec = 100;

      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        // 0x80000007 = MV_E_NODATA：这次 100ms 内没等到帧。
        // 刚开流时相机往往要几百毫秒才出第一帧，**单次超时绝不能当致命错误**，
        // 否则会退化成「抓图线程退出 → daemon 复位 USB → 重开流 → 又超时」的
        // 死循环，用户看到的现象就是"相机永远连不上"。
        if (ret == MV_E_NODATA) {
          ++nodata;
          // 按时间限流，不按次数：一旦出现"帧取到了但被丢弃"，nodata 会被
          // 反复清零，按次数打印就会变成每 165ms 一条，日志直接刷屏。
          auto now = std::chrono::steady_clock::now();
          const double since = std::chrono::duration<double>(now - last_wait_log).count();
          if (nodata <= 30 && since >= 2.0) {
            last_wait_log = now;
            if (dropped_fmt > 0)
              tools::logger()->info(
                "等待首帧…（已有 {} 帧因像素格式不支持被丢弃）", dropped_fmt);
            else
              tools::logger()->info("等待首帧…（MV_E_NODATA，{:.1f}s / 3s）", nodata * 0.1);
          }
          if (nodata <= 30) continue;
          tools::logger()->warn("连续 3 秒没有可用帧，放弃本次采集（查触发模式 / 曝光 / 线缆）");
          break;
        }
        tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x}", ret);
        break;
      }
      // ⚠ 这里不能清 nodata。只有真正产出一帧（push 成功）才算"取到帧"。
      // 以前写在取帧成功后，导致"取到帧→格式不支持→continue"把计数清零，
      // 既刷屏"等待首帧"，又永远到不了"放弃本次采集"的分支。

      auto timestamp = std::chrono::steady_clock::now();

      const auto & frame_info = raw.stFrameInfo;
      auto pixel_type = frame_info.enPixelType;

      // 通道数必须跟着像素格式走：BGR8/RGB8 是 3 通道，Bayer/Mono 是 1 通道。
      // 以前一律按 CV_8U 建 Mat，相机若输出 BGR8 会把图按半宽解析，图像错乱。
      const int channels =
        (pixel_type == PixelType_Gvsp_BGR8_Packed || pixel_type == PixelType_Gvsp_RGB8_Packed) ? 3
                                                                                              : 1;
      cv::Mat img(
        cv::Size(frame_info.nWidth, frame_info.nHeight), CV_8UC(channels), raw.pBufAddr);

      cv::Mat dst_image;
      switch (pixel_type) {
        case PixelType_Gvsp_BayerGR8:
          cv::cvtColor(img, dst_image, cv::COLOR_BayerGR2RGB);
          break;
        case PixelType_Gvsp_BayerRG8:
          cv::cvtColor(img, dst_image, cv::COLOR_BayerRG2RGB);
          break;
        case PixelType_Gvsp_BayerGB8:
          cv::cvtColor(img, dst_image, cv::COLOR_BayerGB2RGB);
          break;
        case PixelType_Gvsp_BayerBG8:
          cv::cvtColor(img, dst_image, cv::COLOR_BayerBG2RGB);
          break;
        case PixelType_Gvsp_BGR8_Packed:
          // 相机已经给 BGR，OpenCV 也是 BGR，直接用
          dst_image = img.clone();
          break;
        case PixelType_Gvsp_RGB8_Packed:
          cv::cvtColor(img, dst_image, cv::COLOR_RGB2BGR);
          break;
        case PixelType_Gvsp_Mono8:
          cv::cvtColor(img, dst_image, cv::COLOR_GRAY2BGR);
          break;
        default: {
          // 兜底：让 MVS 自己转成 BGR8。原来这里直接丢帧，相机若输出
          // YUV422 / Bayer10/12 / Mono10 等，就会"每帧都取到、每帧都丢掉"，
          // 表现正是反复打印"等待首帧"却永远没有图。
          cv::Mat dst(frame_info.nHeight, frame_info.nWidth, CV_8UC3);
          MV_CC_PIXEL_CONVERT_PARAM_EX cvt{};
          cvt.nWidth = frame_info.nWidth;
          cvt.nHeight = frame_info.nHeight;
          cvt.enSrcPixelType = pixel_type;
          cvt.pSrcData = raw.pBufAddr;
          // 个别型号不填 nFrameLen，按像素字节数兜底估一个
          cvt.nSrcDataLen = frame_info.nFrameLen != 0
                              ? frame_info.nFrameLen
                              : frame_info.nWidth * frame_info.nHeight * 2;
          cvt.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
          cvt.pDstBuffer = dst.data;
          cvt.nDstBufferSize = static_cast<unsigned int>(dst.total() * dst.elemSize());

          auto cvt_ret = MV_CC_ConvertPixelTypeEx(handle_, &cvt);
          if (cvt_ret != MV_OK) {
            ++dropped_fmt;
            if (dropped_fmt == 1)
              tools::logger()->warn(
                "像素格式 {:#x} 连 SDK 也转不了（{:#x}），该帧丢弃。"
                "请把相机像素格式改成 Bayer8 / BGR8 / Mono8",
                static_cast<unsigned int>(pixel_type), cvt_ret);
            MV_CC_FreeImageBuffer(handle_, &raw);
            continue;
          }
          // 注意这里要写 dst_image，不能写 img —— switch 之后统一有
          // 一句 img = dst_image，写 img 会被立刻覆盖成空图。
          dst_image = dst;
          break;
        }
      }
      img = dst_image;

      // 到这里才算真正产出一帧可用图像，此时才该清零失败计数
      nodata = 0;
      if (!first_frame) {
        first_frame = true;
        tools::logger()->info(
          "首帧 OK：{}×{} 像素格式 {:#x}（字节数 {}）", frame_info.nWidth, frame_info.nHeight,
          static_cast<unsigned int>(pixel_type), frame_info.nFrameLen);
      }

      queue_.push({img, timestamp});

      // 功能13：实测采集帧率与带宽（每秒统计一次）
      ++fps_n;
      auto now_fps = std::chrono::steady_clock::now();
      const double fdt = std::chrono::duration<double>(now_fps - fps_win).count();
      if (fdt >= 1.0) {
        const double cfps = fps_n / fdt;
        {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          stats_.capture_fps = cfps;
          stats_.bandwidth_mbps = cfps * stats_.payload_bytes / 1e6;
        }
        fps_n = 0;
        fps_win = now_fps;
        if (std::chrono::duration<double>(now_fps - stats_win).count() >= 1.0) {
          stats_win = now_fps;
          refresh_stats();
        }
      }

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        break;
      }
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();

  // 从没成功 CreateHandle（枚举失败/无设备）时 handle_ 还是空，
  // 直接拿它去 StopGrabbing 会返回 0x80000000，刷一堆无意义的告警。
  if (handle_ == nullptr) return;

  unsigned int ret;

  ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
    return;
  }

  ret = MV_CC_CloseDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
    return;
  }

  ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
    return;
  }
  handle_ = nullptr;
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret;

  ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret;

  ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
  }
}

void HikRobot::reset_usb() const
{
  if (vid_ == -1 || pid_ == -1) return;

  // https://github.com/ralight/usb-reset/blob/master/usb-reset.c
  auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
  if (!handle) {
    tools::logger()->warn("Unable to open usb!");
    return;
  }

  if (libusb_reset_device(handle))
    tools::logger()->warn("Unable to reset usb!");
  else
    tools::logger()->info("Reset usb successfully :)");

  libusb_close(handle);
}

// ============================================================================
// 功能13：USB 传输速率 / 帧率上限 热调与状态回读
// ============================================================================

namespace
{
/// 判断 DeviceLinkThroughputLimit 节点单位：nMax 很大(>=1e5) 按 B/s，否则按 Mbps。
/// 海康不同型号/固件这个节点单位不一致（Feature XML 标 Mbps，老固件给 B/s），
/// 所以统一按 nMax 量级判断，对外一律换算成 MB/s。
bool tp_node_is_bytes(const MVCC_INTVALUE & iv) { return iv.nMax >= 100000u; }

double tp_dev_to_mbs(double dev, const MVCC_INTVALUE & iv)
{
  return tp_node_is_bytes(iv) ? dev / 1e6 : dev / 8.0;
}

unsigned int tp_mbs_to_dev(double mbs, const MVCC_INTVALUE & iv)
{
  double dev = tp_node_is_bytes(iv) ? mbs * 1e6 : mbs * 8.0;
  dev = std::clamp(dev, double(iv.nMin), double(iv.nMax));
  return static_cast<unsigned int>(std::lround(dev));
}
}  // namespace

void HikRobot::set_throughput_limit(double limit)
{
  std::lock_guard<std::mutex> lock(param_mutex_);
  throughput_limit_mbs_ = limit;
  tune_dirty_ = true;
}

void HikRobot::set_max_fps(double fps)
{
  std::lock_guard<std::mutex> lock(param_mutex_);
  max_fps_ = fps;
  tune_dirty_ = true;
}

void HikRobot::set_roi(int w, int h)
{
  std::lock_guard<std::mutex> lock(param_mutex_);
  roi_width_ = w;
  roi_height_ = h;
  tune_dirty_ = true;
}

bool HikRobot::stats(CameraStats & s)
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  s = stats_;
  return s.valid;
}

void HikRobot::apply_throughput(double limit_mbs)
{
  if (!handle_) return;
  applied_tp_ = limit_mbs;

  if (limit_mbs <= 0) {
    // 关闭限制：DeviceLinkThroughputLimitMode = Off，让底层传输层跑到链路极限
    unsigned int r = MV_CC_SetEnumValueByString(handle_, "DeviceLinkThroughputLimitMode", "Off");
    if (r == MV_OK) {
      tools::logger()->info("[相机] 吞吐上限 → 关闭限制（最大带宽，Mode=Off）");
      return;
    }
    // 不支持 Mode 节点：退回把上限设到 nMax
    MVCC_INTVALUE iv{};
    if (MV_CC_GetIntValue(handle_, "DeviceLinkThroughputLimit", &iv) == MV_OK) {
      unsigned int r2 = MV_CC_SetIntValue(handle_, "DeviceLinkThroughputLimit", iv.nMax);
      tools::logger()->info(
        "[相机] 吞吐上限 Mode=Off 不支持({:#x})，改设上限=最大 {:.1f} MB/s → {:#x}",
        r, tp_dev_to_mbs(iv.nMax, iv), r2);
    } else {
      tools::logger()->info(
        "[相机] 该相机没有 DeviceLinkThroughputLimit 节点（{:#x}）：自动跑满 USB 带宽，无需限速",
        r);
    }
    return;
  }

  MVCC_INTVALUE iv{};
  if (MV_CC_GetIntValue(handle_, "DeviceLinkThroughputLimit", &iv) != MV_OK) {
    tools::logger()->warn("[相机] 读不到 DeviceLinkThroughputLimit，忽略吞吐上限 {:.1f} MB/s", limit_mbs);
    return;
  }
  const double min_mbs = tp_dev_to_mbs(iv.nMin, iv);
  const double max_mbs = tp_dev_to_mbs(iv.nMax, iv);
  const double want = std::clamp(limit_mbs, min_mbs, max_mbs);
  const unsigned int dev = tp_mbs_to_dev(want, iv);
  unsigned int r1 = MV_CC_SetEnumValueByString(handle_, "DeviceLinkThroughputLimitMode", "On");
  unsigned int r2 = MV_CC_SetIntValue(handle_, "DeviceLinkThroughputLimit", dev);
  tools::logger()->info(
    "[相机] 吞吐上限 → {:.1f} MB/s（可设 {:.1f}~{:.1f} MB/s，设备原始值 {}，mode:{:#x} limit:{:#x}）",
    want, min_mbs, max_mbs, dev, r1, r2);
}

void HikRobot::apply_max_fps(double fps)
{
  if (!handle_) return;
  applied_fps_ = fps;

  if (fps <= 0) {
    // 不限制：AcquisitionFrameRateEnable=false 时相机自动跑到曝光/带宽允许的最大帧率
    unsigned int r = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", false);
    tools::logger()->info("[相机] 帧率上限 → 最大（AcquisitionFrameRateEnable=false，{:#x}）", r);
    return;
  }

  MVCC_FLOATVALUE fv{};
  double want = fps;
  if (MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fv) == MV_OK) {
    want = std::clamp(fps, double(fv.fMin), double(fv.fMax));
  }
  unsigned int r1 = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
  unsigned int r2 = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", want);
  tools::logger()->info(
    "[相机] 帧率上限 → {:.1f} fps（enable:{:#x} rate:{:#x}）", want, r1, r2);
}

void HikRobot::apply_roi_nodes(int w, int h)
{
  if (!handle_) return;

  MVCC_INTVALUE iw{}, ih{};
  if (MV_CC_GetIntValue(handle_, "Width", &iw) != MV_OK ||
      MV_CC_GetIntValue(handle_, "Height", &ih) != MV_OK) {
    tools::logger()->warn("[相机] 该相机没有 Width/Height 节点，忽略 ROI 设置");
    return;
  }
  // 全幅必须取 SensorWidth/SensorHeight 的当前值（恒定 3072x2048）。
  // 不能拿 Width/Height 的 nMax 当全幅：它是动态的（= 传感器全幅 - 当前 OffsetX/Y），
  // 相机残留居中 ROI 时（如 OffsetX=896）nMax 只有 2176，会误把 2176x1384 当全幅。
  if (full_w_ <= 0 || full_h_ <= 0) {
    MVCC_INTVALUE isw{}, ish{};
    if (MV_CC_GetIntValue(handle_, "SensorWidth", &isw) == MV_OK && isw.nCurValue > 0)
      full_w_ = static_cast<int>(isw.nCurValue);
    else
      full_w_ = static_cast<int>(iw.nMax);
    if (MV_CC_GetIntValue(handle_, "SensorHeight", &ish) == MV_OK && ish.nCurValue > 0)
      full_h_ = static_cast<int>(ish.nCurValue);
    else
      full_h_ = static_cast<int>(ih.nMax);
  }

  auto align_down = [](int v, int inc) { return (inc > 1) ? (v / inc) * inc : v; };
  auto pick_dim = [&](int want, const MVCC_INTVALUE & iv, int full) {
    int v = (want <= 0) ? full : std::clamp(want, static_cast<int>(iv.nMin), full);
    v = align_down(v, static_cast<int>(iv.nInc));
    if (v < static_cast<int>(iv.nMin)) v = static_cast<int>(iv.nMin);
    return v;
  };
  const int ww = pick_dim(w, iw, full_w_);
  const int hh = pick_dim(h, ih, full_h_);

  // 居中裁切；OffsetX/OffsetY 同样要满足节点增量
  int ox = 0, oy = 0;
  MVCC_INTVALUE iox{}, ioy{};
  if (MV_CC_GetIntValue(handle_, "OffsetX", &iox) == MV_OK)
    ox = align_down((full_w_ - ww) / 2, static_cast<int>(iox.nInc));
  if (MV_CC_GetIntValue(handle_, "OffsetY", &ioy) == MV_OK)
    oy = align_down((full_h_ - hh) / 2, static_cast<int>(ioy.nInc));

  // 设置顺序（踩过的坑）：OffsetX/Y 的合法上限 = 全幅 - 当前 Width/Height，
  // 若直接从大 Offset 改大 Width（例如 720p 居中 → 全幅），Width 会被相机静默 clamp 成
  // 全幅 - 旧 Offset（3072-896=2176）且返回成功。所以先缩到节点最小尺寸把 Offset 上限
  // 放到最大，归零 Offset，再设目标尺寸，最后设目标 Offset；并读回校验。
  const int min_w = static_cast<int>(iw.nMin);
  const int min_h = static_cast<int>(ih.nMin);
  bool ok = false;
  for (int attempt = 0; attempt < 2 && !ok; ++attempt) {
    MV_CC_SetIntValue(handle_, "Width", static_cast<unsigned int>(min_w));
    MV_CC_SetIntValue(handle_, "Height", static_cast<unsigned int>(min_h));
    MV_CC_SetIntValue(handle_, "OffsetX", 0);
    MV_CC_SetIntValue(handle_, "OffsetY", 0);
    MV_CC_SetIntValue(handle_, "Width", static_cast<unsigned int>(ww));
    MV_CC_SetIntValue(handle_, "Height", static_cast<unsigned int>(hh));
    MV_CC_SetIntValue(handle_, "OffsetX", static_cast<unsigned int>(ox));
    MV_CC_SetIntValue(handle_, "OffsetY", static_cast<unsigned int>(oy));

    MVCC_INTVALUE cw{}, ch{}, cox{}, coy{};
    MV_CC_GetIntValue(handle_, "Width", &cw);
    MV_CC_GetIntValue(handle_, "Height", &ch);
    MV_CC_GetIntValue(handle_, "OffsetX", &cox);
    MV_CC_GetIntValue(handle_, "OffsetY", &coy);
    ok = (static_cast<int>(cw.nCurValue) == ww && static_cast<int>(ch.nCurValue) == hh &&
          static_cast<int>(cox.nCurValue) == ox && static_cast<int>(coy.nCurValue) == oy);
    if (ok) {
      tools::logger()->info(
        "[相机] ROI → {}x{}（偏移 {},{}，全幅 {}x{}）", ww, hh, ox, oy, full_w_, full_h_);
    } else {
      tools::logger()->warn(
        "[相机] ROI 设置未生效（读回 {}x{} 偏移 {},{}，期望 {}x{} 偏移 {},{}），{}",
        cw.nCurValue, ch.nCurValue, cox.nCurValue, coy.nCurValue, ww, hh, ox, oy,
        attempt == 0 ? "重试" : "放弃");
    }
  }
}

void HikRobot::apply_roi(int w, int h)
{
  if (!handle_) return;
  applied_roi_w_ = w;
  applied_roi_h_ = h;

  // 改 Width/Height 必须停流（多数海康固件在出流状态下拒绝改 ROI）
  unsigned int r_stop = MV_CC_StopGrabbing(handle_);
  apply_roi_nodes(w, h);
  // 旧分辨率的残帧留在队列里会让下游拿到尺寸不匹配的图，清掉
  queue_.clear();
  unsigned int r_start = MV_CC_StartGrabbing(handle_);
  if (r_stop != MV_OK || r_start != MV_OK)
    tools::logger()->warn(
      "[相机] ROI 热调停/开流异常: stop={:#x} start={:#x}", r_stop, r_start);
  refresh_stats();
}

void HikRobot::read_usb_sysfs()
{
  int speed = 0, ver_x100 = 0;
  std::string chain;

  DIR * d = opendir("/sys/bus/usb/devices");
  if (d) {
    char want[16];
    std::snprintf(want, sizeof(want), "%04x", vid_ >= 0 ? vid_ : 0x2bdf);
    std::string wlow = want;
    for (auto & c : wlow) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));

    struct dirent * e;
    while ((e = readdir(d))) {
      if (e->d_name[0] == '.') continue;
      const std::string base = std::string("/sys/bus/usb/devices/") + e->d_name;
      std::string vendor = read_sysfs(base + "/idVendor");
      if (vendor.empty()) continue;
      std::string vlow = vendor;
      for (auto & c : vlow) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      if (vlow != wlow && vlow != "2bdf") continue;

      const std::string sp = read_sysfs(base + "/speed");
      const std::string vv = read_sysfs(base + "/version");
      if (!sp.empty()) speed = static_cast<int>(std::lround(std::atof(sp.c_str())));
      if (!vv.empty()) ver_x100 = static_cast<int>(std::lround(std::atof(vv.c_str()) * 100));

      // 向上看父 hub 的速率，判断瓶颈在相机口、转接板还是根口
      char real[4096];
      if (realpath(base.c_str(), real)) {
        std::string p(real);
        chain = std::string(e->d_name) + "(" + sp + "Mbps)";
        for (int depth = 0; depth < 6; ++depth) {
          auto pos = p.find_last_of('/');
          if (pos == std::string::npos || pos == 0) break;
          p = p.substr(0, pos);
          auto name_pos = p.find_last_of('/');
          std::string name = (name_pos == std::string::npos) ? p : p.substr(name_pos + 1);
          const std::string ps = read_sysfs(p + "/speed");
          if (!ps.empty()) chain += " <- " + name + "(" + ps + "Mbps)";
          if (name.rfind("usb", 0) == 0) break;  // 到根 hub
        }
      }
      break;
    }
    closedir(d);
  }

  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.usb_speed_mbps = speed;
    stats_.usb_gen = usb_gen_label(speed, ver_x100);
  }
  if (!chain.empty()) tools::logger()->info("[相机] USB 链路: {}", chain);
}

void HikRobot::refresh_stats()
{
  if (!handle_) return;

  CameraStats s;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    s = stats_;
  }
  s.valid = true;

  MVCC_INTVALUE iv{};
  MVCC_FLOATVALUE fv{};
  MVCC_ENUMVALUE ev{};
  bool b = false;

  s.link_speed_mbps = 0;
  s.tp_limit_mbs = 0;
  s.tp_min_mbs = 0;
  s.tp_max_mbs = 0;
  s.tp_mode = -1;
  s.tp_mode_str.clear();
  s.tp_unit.clear();

  if (MV_CC_GetIntValue(handle_, "DeviceLinkSpeed", &iv) == MV_OK)
    s.link_speed_mbps = static_cast<int>(iv.nCurValue);

  if (MV_CC_GetIntValue(handle_, "DeviceLinkThroughputLimit", &iv) == MV_OK) {
    s.tp_limit_mbs = tp_dev_to_mbs(iv.nCurValue, iv);
    s.tp_min_mbs = tp_dev_to_mbs(iv.nMin, iv);
    s.tp_max_mbs = tp_dev_to_mbs(iv.nMax, iv);
    s.tp_unit = tp_node_is_bytes(iv) ? "B/s" : "Mbps";
  }

  if (MV_CC_GetEnumValue(handle_, "DeviceLinkThroughputLimitMode", &ev) == MV_OK) {
    s.tp_mode = static_cast<int>(ev.nCurValue);
    MVCC_ENUMENTRY en{};
    en.nValue = ev.nCurValue;
    if (MV_CC_GetEnumEntrySymbolic(handle_, "DeviceLinkThroughputLimitMode", &en) == MV_OK)
      s.tp_mode_str = en.chSymbolic;
  }

  if (MV_CC_GetBoolValue(handle_, "AcquisitionFrameRateEnable", &b) == MV_OK)
    s.fps_enable = b;

  if (MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fv) == MV_OK) {
    s.fps_set = fv.fCurValue;
    s.fps_min = fv.fMin;
    s.fps_max = fv.fMax;
  }

  if (MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &fv) == MV_OK)
    s.fps_result = fv.fCurValue;

  // 曝光/增益当前值（调参页面回显「当前数值」用，避免只显示 control.json 的 -1）
  if (MV_CC_GetFloatValue(handle_, "ExposureTime", &fv) == MV_OK)
    s.exposure_ms = fv.fCurValue / 1e3;
  if (MV_CC_GetFloatValue(handle_, "Gain", &fv) == MV_OK)
    s.gain_db = fv.fCurValue;

  if (MV_CC_GetIntValue(handle_, "PayloadSize", &iv) == MV_OK)
    s.payload_bytes = static_cast<int>(iv.nCurValue);

  if (MV_CC_GetEnumValue(handle_, "PixelFormat", &ev) == MV_OK)
    s.pixel_format = ev.nCurValue;

  if (MV_CC_GetIntValue(handle_, "Width", &iv) == MV_OK)
    s.width = static_cast<int>(iv.nCurValue);
  if (MV_CC_GetIntValue(handle_, "Height", &iv) == MV_OK)
    s.height = static_cast<int>(iv.nCurValue);

  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    // 保留采集线程并发刷新的实测帧率/带宽
    const double cfps = stats_.capture_fps;
    const double bw = stats_.bandwidth_mbps;
    stats_ = s;
    stats_.capture_fps = cfps;
    stats_.bandwidth_mbps = bw;
  }
}

void HikRobot::log_link_info()
{
  CameraStats s;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    s = stats_;
  }
  tools::logger()->info(
    "[相机] USB={} | 协商={}Mbps | DeviceLinkSpeed={}Mbps | 吞吐上限={:.1f}/{:.1f} MB/s"
    " (mode={} {}) | 帧率 设定={:.1f} 生效={:.1f} 最大={:.1f} enable={} | "
    "每帧={}B ({:.2f} MB) {}x{} 格式={:#x}",
    s.usb_gen, s.usb_speed_mbps, s.link_speed_mbps, s.tp_limit_mbs, s.tp_max_mbs,
    s.tp_mode_str.empty() ? "不支持" : s.tp_mode_str, s.tp_mode, s.fps_set, s.fps_result,
    s.fps_max, s.fps_enable ? 1 : 0, s.payload_bytes, s.payload_bytes / 1048576.0, s.width,
    s.height, s.pixel_format);

  if (s.usb_speed_mbps > 0 && s.usb_speed_mbps < 5000)
    tools::logger()->warn(
      "[相机] USB 只协商到 {} Mbps（USB2.0，实际带宽约 40MB/s）—— "
      "换 USB3 口 / USB3 线 / USB3 转接板才能跑满 3072x2048",
      s.usb_speed_mbps);
  if (s.fps_result > 0 && s.payload_bytes > 0)
    tools::logger()->info(
      "[相机] 相机理论上限 {:.1f} fps × {:.2f} MB/帧 = {:.0f} MB/s",
      s.fps_result, s.payload_bytes / 1048576.0, s.fps_result * s.payload_bytes / 1e6);
  if (s.tp_mode_str == "On" && s.tp_max_mbs > 0 && s.tp_limit_mbs > 0 &&
      s.tp_limit_mbs < s.tp_max_mbs * 0.98)
    tools::logger()->warn(
      "[相机] 吞吐上限被限制在 {:.1f} MB/s（最大 {:.1f} MB/s）—— "
      "UI 点「最大性能」或把 camera.throughput_mbs 设为 0 可解除",
      s.tp_limit_mbs, s.tp_max_mbs);
}

}  // namespace io