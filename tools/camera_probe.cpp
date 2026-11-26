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

int main(int argc, char **argv)
{
  bool try_open = false;
  const char *reset_node = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "-o") || !std::strcmp(argv[i], "--open")) try_open = true;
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

  std::printf("\n结论: 枚举正常。\n");
  return 0;
}
