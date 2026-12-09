// 海康相机枚举探针
//
// 用途：在不启动 GUI、不加载 YOLO 的前提下，单独验证 MVS SDK 能否拿到相机，
// 并把错误码翻译成人能看懂的名字（MV_E_RESOURCE / MV_E_NODATA 等）。
//
// 编译：
//   g++ -O2 -o build/camera_probe tools/camera_probe.cpp \
//       -I/opt/MVS/include -L/opt/MVS/lib/64 -lMvCameraControl \
//       -Wl,-rpath,/opt/MVS/lib/64
//
// 用法：
//   ./build/camera_probe          # 只枚举
//   ./build/camera_probe -o       # 枚举后尝试打开设备再关闭
//   ./build/camera_probe -g       # 枚举 → 打开 → 打印参数 → 真取几帧
//                                 #（专治 "0x80000007 MV_E_NODATA 取不到图"）
//   ./build/camera_probe -r /dev/bus/usb/003/004   # 对该节点做一次 USB 复位

#include <MvCameraControl.h>

#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>

namespace
{
// 对指定设备节点做一次 USB 端口复位（等价于拔插一次），需要对该节点有写权限。
int usb_reset(const char *path)
{
  int fd = ::open(path, O_WRONLY);
  if (fd < 0) {
    std::perror("open");
    return -1;
  }
  int r = ::ioctl(fd, USBDEVFS_RESET, 0);
  if (r < 0) std::perror("USBDEVFS_RESET");
  ::close(fd);
  return r;
}
}  // namespace

namespace
{
const char *err_name(unsigned int ret)
{
  switch (ret) {
    case 0x00000000: return "MV_OK";
    case 0x80000000: return "MV_E_HANDLE 句柄无效";
    case 0x80000001: return "MV_E_SUPPORT 不支持的功能";
    case 0x80000002: return "MV_E_BUFOVER 缓存溢出";
    case 0x80000003: return "MV_E_CALLORDER 调用顺序错误";
    case 0x80000004: return "MV_E_PARAMETER 参数错误";
    case 0x80000006: return "MV_E_RESOURCE 申请资源失败（拿不到 USB 接口）";
    case 0x80000007: return "MV_E_NODATA 无数据";
    case 0x80000008: return "MV_E_PRECONDITION 前提条件错误/环境已变化";
    case 0x80000009: return "MV_E_VERSION 版本不匹配";
    case 0x8000000A: return "MV_E_NOENOUGH_BUF 内存不足";
    case 0x8000000B: return "MV_E_ABNORMAL_IMAGE 图像异常";
    case 0x8000000C: return "MV_E_LOAD_LIBRARY 加载库失败";
    case 0x800000FF: return "MV_E_UNKNOW 未知错误";
    default: return "未知错误码";
  }
}
}  // namespace

namespace
{
const char *pixel_name(unsigned int t)
{
  switch (t) {
    case PixelType_Gvsp_Mono8: return "(Mono8)";
    case PixelType_Gvsp_Mono10: return "(Mono10)";
    case PixelType_Gvsp_Mono12: return "(Mono12)";
    case PixelType_Gvsp_BayerGR8: return "(BayerGR8)";
    case PixelType_Gvsp_BayerRG8: return "(BayerRG8)";
    case PixelType_Gvsp_BayerGB8: return "(BayerGB8)";
    case PixelType_Gvsp_BayerBG8: return "(BayerBG8)";
    case PixelType_Gvsp_BayerGR10: return "(BayerGR10)";
    case PixelType_Gvsp_BayerRG10: return "(BayerRG10)";
    case PixelType_Gvsp_BayerGB10: return "(BayerGB10)";
    case PixelType_Gvsp_BayerBG10: return "(BayerBG10)";
    case PixelType_Gvsp_BayerGR12: return "(BayerGR12)";
    case PixelType_Gvsp_BayerRG12: return "(BayerRG12)";
    case PixelType_Gvsp_BayerGB12: return "(BayerGB12)";
    case PixelType_Gvsp_BayerBG12: return "(BayerBG12)";
    case PixelType_Gvsp_BGR8_Packed: return "(BGR8)";
    case PixelType_Gvsp_RGB8_Packed: return "(RGB8)";
    case PixelType_Gvsp_RGB8_Planar: return "(RGB8_Planar)";
    case PixelType_Gvsp_YUV422_Packed: return "(YUV422)";
    case PixelType_Gvsp_YUV422_YUYV_Packed: return "(YUV422_YUYV)";
    default: return "(未知格式)";
  }
}

// 开流取帧自检：把 0x80000007 (MV_E_NODATA) 的常见根因一次性排掉
int grab_test(void *handle)
{
  std::printf("\n--- 取帧自检 ---\n");

  MVCC_ENUMVALUE e{};
  bool triggered = false;
  if (MV_CC_GetEnumValue(handle, "TriggerMode", &e) == MV_OK) {
    triggered = (e.nCurValue != 0);
    std::printf(
      "  TriggerMode      : %u %s\n", e.nCurValue,
      triggered ? "← 触发模式开着，不触发就永远没帧" : "(Off 连续采集)");
  }

  e = MVCC_ENUMVALUE{};
  if (MV_CC_GetEnumValue(handle, "PixelFormat", &e) == MV_OK)
    std::printf("  PixelFormat      : 0x%08x %s\n", e.nCurValue, pixel_name(e.nCurValue));

  MVCC_FLOATVALUE f{};
  if (MV_CC_GetFloatValue(handle, "ExposureTime", &f) == MV_OK)
    std::printf(
      "  ExposureTime(us) : %.1f  [%.1f, %.1f]\n", f.fCurValue, f.fMin, f.fMax);

  f = MVCC_FLOATVALUE{};
  if (MV_CC_GetFloatValue(handle, "Gain", &f) == MV_OK)
    std::printf("  Gain(dB)         : %.1f\n", f.fCurValue);

  f = MVCC_FLOATVALUE{};
  if (MV_CC_GetFloatValue(handle, "AcquisitionFrameRate", &f) == MV_OK)
    std::printf("  FrameRate        : %.1f fps（设定值）\n", f.fCurValue);

  f = MVCC_FLOATVALUE{};
  if (MV_CC_GetFloatValue(handle, "ResultingFrameRate", &f) == MV_OK)
    std::printf("  ResultingFrameRate: %.1f fps（实际生效）\n", f.fCurValue);

  e = MVCC_ENUMVALUE{};
  if (MV_CC_GetEnumValue(handle, "AcquisitionMode", &e) == MV_OK)
    std::printf(
      "  AcquisitionMode  : %u %s\n", e.nCurValue,
      e.nCurValue == 2 ? "(Continuous 连续采集)" : "← 不是连续模式，开流只会出一帧");

  // 每帧字节数 × 帧率 就是需要的带宽。USB2 实际可用约 40MB/s，
  // 超了就会一直丢帧 / NODATA，而 SDK 不会明确告诉你"带宽不够"。
  MVCC_INTVALUE iv{};
  if (MV_CC_GetIntValue(handle, "PayloadSize", &iv) == MV_OK) {
    double mbps = iv.nCurValue / 1024.0 / 1024.0;
    std::printf("  PayloadSize      : %u 字节/帧 (%.1f MB/帧)\n", iv.nCurValue, mbps);
    if (mbps > 5.0)
      std::printf(
        "                     → 务必接 USB3 口+USB3 线（USB2 约 40MB/s，容易带宽不足）\n");
  }

  if (triggered) {
    unsigned int r = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
    std::printf("  → 已尝试关闭触发模式: 0x%08x  %s\n", r, err_name(r));
  }

  unsigned int r = MV_CC_StartGrabbing(handle);
  std::printf("\nStartGrabbing    : 0x%08x  %s\n", r, err_name(r));
  if (r != MV_OK) return 7;

  MV_FRAME_OUT frame{};
  int got = 0;
  for (int i = 0; i < 20 && got < 3; ++i) {
    r = MV_CC_GetImageBuffer(handle, &frame, 500);
    if (r == MV_OK) {
      ++got;
      std::printf(
        "  第 %d 帧        : %ux%u  pixel=0x%08x %s  len=%u\n", got, frame.stFrameInfo.nWidth,
        frame.stFrameInfo.nHeight, static_cast<unsigned int>(frame.stFrameInfo.enPixelType),
        pixel_name(static_cast<unsigned int>(frame.stFrameInfo.enPixelType)),
        frame.stFrameInfo.nFrameLen);
      MV_CC_FreeImageBuffer(handle, &frame);
    } else {
      std::printf("  取帧失败        : 0x%08x  %s\n", r, err_name(r));
    }
  }

  if (got == 0) {
    // 像素格式只能在停流时改
    MV_CC_StopGrabbing(handle);

    // 自动换格式重试：相机的"默认格式"经常是 Mono10 / YUV422 这类，
    // 老版本自瞄代码不认识就直接丢帧，表现就是"每帧都来、每帧都丢"。
    std::printf("\n一个可用帧都没拿到，自动换像素格式重试…\n");
    const unsigned int candidates[] = {
      PixelType_Gvsp_BayerRG8, PixelType_Gvsp_Mono8, PixelType_Gvsp_BGR8_Packed};
    for (unsigned int fmt : candidates) {
      unsigned int sr = MV_CC_SetEnumValue(handle, "PixelFormat", fmt);
      if (sr != MV_OK) {
        std::printf("  切到 %-16s 失败: 0x%08x %s\n", pixel_name(fmt), sr, err_name(sr));
        continue;
      }
      std::printf("  切到 %-16s … ", pixel_name(fmt));
      std::fflush(stdout);
      if (MV_CC_StartGrabbing(handle) != MV_OK) {
        std::printf("开流失败\n");
        continue;
      }
      int n = 0;
      for (int i = 0; i < 10 && n < 3; ++i) {
        MV_FRAME_OUT fr{};
        if (MV_CC_GetImageBuffer(handle, &fr, 500) == MV_OK) {
          ++n;
          MV_CC_FreeImageBuffer(handle, &fr);
        }
      }
      MV_CC_StopGrabbing(handle);
      if (n > 0) {
        std::printf("取到 %d 帧！\n", n);
        std::printf("\n结论: 根因是**像素格式**（原格式在这里识别不了）。\n");
        std::printf("      自瞄程序现在会把不认识的格式交给 SDK 兜底转码，\n");
        std::printf("      直接重跑就能出图，不用手动改相机设置。\n");
        return 0;
      }
      std::printf("仍然取不到\n");
    }

    std::printf("\n结论: 能打开、能开流、换遍常见格式也拿不到帧。按顺序排查：\n");
    std::printf("      1) 触发模式：本工具已强制关过，仍失败说明不是它\n");
    std::printf("      2) 曝光时间是否远大于帧间隔（上面 ExposureTime 与帧率对照）\n");
    std::printf("      3) USB3 线材/供电/口：换线换口，别用集线器\n");
    std::printf("      4) 是否有别的进程开着相机（MVS 客户端、没退干净的旧进程）\n");
    std::printf("      5) 相机是否只支持 GigE 却按 USB 枚举（看上面的 model 名）\n");
    return 8;
  }

  MV_CC_StopGrabbing(handle);

  std::printf(
    "\n结论: 取帧正常%s。\n",
    triggered ? "，而且根因就是触发模式被打开（自瞄程序已改为开流前强制关触发）" : "");
  return 0;
}
}  // namespace

int main(int argc, char **argv)
{
  bool try_open = false;
  bool want_grab = false;
  const char *reset_node = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "-h") || !std::strcmp(argv[i], "--help")) {
      std::printf(
        "用法: camera_probe [-o] [-g] [-r <usb 节点>]\n"
        "  (无参数)  只枚举设备并翻译错误码\n"
        "  -o        枚举后尝试打开/关闭（验证是否被占用）\n"
        "  -g        打开后打印 TriggerMode/PixelFormat/曝光/帧率，并真取 3 帧\n"
        "            —— 用来定位 0x80000007 (MV_E_NODATA)\n"
        "  -r PATH   对 /dev/bus/usb/BBB/DDD 做一次 USB 端口复位\n");
      return 0;
    }
    if (!std::strcmp(argv[i], "-o") || !std::strcmp(argv[i], "--open")) try_open = true;
    if (!std::strcmp(argv[i], "-g") || !std::strcmp(argv[i], "--grab")) want_grab = true;
    if (!std::strcmp(argv[i], "-r") && i + 1 < argc) reset_node = argv[++i];
  }

  if (reset_node) {
    std::printf("USB 端口复位 : %s\n", reset_node);
    if (usb_reset(reset_node) != 0) {
      std::printf("复位失败（需要对该节点有写权限，通常是 root 或用 udev 放开 0666）\n");
      return 6;
    }
    std::printf("复位指令已下发，等待设备重新枚举…\n");
    return 0;
  }

  MV_CC_DEVICE_INFO_LIST list;
  std::memset(&list, 0, sizeof(list));

  unsigned int ret = MV_CC_EnumDevices(MV_USB_DEVICE, &list);
  std::printf("EnumDevices : ret=0x%08x  %s\n", ret, err_name(ret));
  std::printf("nDeviceNum  : %u\n", list.nDeviceNum);

  if (ret != MV_OK) {
    std::printf("\n结论: SDK 拿不到 USB 设备资源。按下面顺序排查：\n");
    std::printf("      1) 设备节点是否映射进来  ./run_test.sh camera-check\n");
    std::printf("      2) 是否有进程占着相机    ./run_test.sh camera-fix\n");
    std::printf("      3) 端口状态异常          ./run_test.sh camera-fix 会自动复位\n");
    return 2;
  }
  if (list.nDeviceNum == 0) {
    std::printf("\n结论: 枚举成功但数量为 0。多为设备被占用或 USB 未透传。\n");
    return 3;
  }

  for (unsigned int i = 0; i < list.nDeviceNum; ++i) {
    auto *info = list.pDeviceInfo[i];
    if (!info) continue;
    if (info->nTLayerType == MV_USB_DEVICE) {
      auto &usb = info->SpecialInfo.stUsb3VInfo;
      std::printf("\n设备 %u:\n", i);
      std::printf("  model      : %s\n", usb.chModelName);
      std::printf("  serial     : %s\n", usb.chSerialNumber);
      std::printf("  vendor/pid : %04x:%04x\n", usb.idVendor, usb.idProduct);
      std::printf("  user name  : %s\n", usb.chUserDefinedName);
    }
  }

  if (try_open && list.nDeviceNum > 0) {
    void *handle = nullptr;
    unsigned int r = MV_CC_CreateHandle(&handle, list.pDeviceInfo[0]);
    std::printf("\nCreateHandle: 0x%08x  %s\n", r, err_name(r));
    if (r != MV_OK) return 4;

    r = MV_CC_OpenDevice(handle);
    std::printf("OpenDevice  : 0x%08x  %s\n", r, err_name(r));
    if (r == MV_OK) {
      std::printf("结论: 相机可以正常打开。\n");
      MV_CC_CloseDevice(handle);
    } else {
      std::printf("结论: 枚举到了但打不开，通常是占用或驱动状态异常。\n");
    }
    MV_CC_DestroyHandle(handle);
    return r == MV_OK ? 0 : 5;
  }

  if (want_grab && list.nDeviceNum > 0) {
    void *handle = nullptr;
    unsigned int r = MV_CC_CreateHandle(&handle, list.pDeviceInfo[0]);
    std::printf("\nCreateHandle     : 0x%08x  %s\n", r, err_name(r));
    if (r != MV_OK) return 4;

    r = MV_CC_OpenDevice(handle);
    std::printf("OpenDevice       : 0x%08x  %s\n", r, err_name(r));
    if (r != MV_OK) {
      MV_CC_DestroyHandle(handle);
      std::printf("结论: 枚举到了但打不开，通常是设备被占用。\n");
      return 5;
    }

    int rc = grab_test(handle);
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    return rc;
  }

  std::printf("\n结论: 枚举正常。\n");
  return 0;
}
