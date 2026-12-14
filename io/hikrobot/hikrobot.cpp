#include "hikrobot.hpp"

#include <libusb-1.0/libusb.h>

#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, const std::string & vid_pid)
: exposure_us_(exposure_ms * 1e3),
  gain_(gain),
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
    if (payload > 5 * 1024 * 1024)
      tools::logger()->warn(
        "[相机] 每帧 {}B 偏大，确认接的是 USB3 口与 USB3 线（USB2 约 40MB/s，会一直丢帧）",
        payload);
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

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);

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

}  // namespace io