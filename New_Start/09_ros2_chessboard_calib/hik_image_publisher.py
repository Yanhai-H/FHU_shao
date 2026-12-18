#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""海康工业相机 → ROS2 图像流（/image_raw），给 camera_calibration 用

配合另一个终端里的标定节点：
  ros2 run camera_calibration cameracalibrator --size 11x8 --square 0.015 \
      image:=/image_raw camera:=/camera --no-service-check

要点
----
* 必须用 /usr/bin/python3 运行：rclpy 只给系统 python3.10 编过，PATH 里
  的 python3 可能是 3.13，import rclpy 会报 _rclpy_pybind11.cpython-313 不存在。
* 发布话题名可改（--topic，默认 /image_raw），编码 bgr8。
* QoS 用 RELIABLE/VOLATILE/depth=1：cameracalibrator 先起时会拿系统默认
  QoS（RELIABLE）订阅 —— 如果发布端图省事用 BEST_EFFORT，会永远收不到图
  （RELIABLE 订阅不能收 BEST_EFFORT 发布）。这个组合两种启动顺序都通。
* 不需要发布 camera_info：cameracalibrator 只订阅 Image，--no-service-check
  跳过 set_camera_info 服务检查。

无相机自检（不需要真相机）
--------------------------
  /usr/bin/python3 hik_image_publisher.py --image /path/to/chessboard.png
  另一个终端：ros2 topic hz /image_raw
"""

import argparse
import os
import math
import sys
import time

import numpy as np


# ---------------------------------------------------------------- ROS2 导入

def import_ros():
    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image
    except ImportError as exc:
        print("[错误] import rclpy 失败: %s" % exc)
        print("       先 source /opt/ros/humble/setup.bash，并用 /usr/bin/python3 运行；")
        print("       不要用 PATH 里的 python3（可能是 3.13，rclpy 导入不了）。")
        sys.exit(2)
    return rclpy, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, Image


# ---------------------------------------------------------------- 海康取流

MVS_HOME = "/opt/MVS"


def load_mvs():
    sdk_lib = os.path.join(MVS_HOME, "lib/64")
    sdk_py = os.path.join(MVS_HOME, "Samples/64/Python")
    if not os.path.isdir(sdk_lib):
        print("[错误] 没找到 %s，无法使用海康相机。" % sdk_lib)
        print("       无相机测试请传 --image 某张图片。")
        sys.exit(2)
    os.environ["LD_LIBRARY_PATH"] = sdk_lib + ":" + os.environ.get("LD_LIBRARY_PATH", "")
    import ctypes
    try:
        ctypes.CDLL(os.path.join(sdk_lib, "libMvCameraControl.so"), mode=ctypes.RTLD_GLOBAL)
    except OSError as exc:
        print("[错误] 加载 libMvCameraControl.so 失败: %s" % exc)
        sys.exit(2)
    sys.path.insert(0, os.path.join(sdk_py, "MvImport"))
    import MvCameraControl_class as mvs
    return mvs


class HikSource:
    """连续取流，read() 阻塞返回 BGR ndarray（失败 None）。"""

    def __init__(self, index=0, exposure_us=15000.0, gain=None):
        self.mvs = load_mvs()
        m = self.mvs
        if not os.path.isdir("/dev/bus/usb"):
            print("[警告] /dev/bus/usb 不存在：usbfs 未挂载，SDK 大概率枚举不到相机。")
            print("       修复: sudo mount -t usbfs usbfs /dev/bus/usb")
        self.cam = m.MvCamera()
        dev_list = m.MV_CC_DEVICE_INFO_LIST()
        ret = m.MvCamera.MV_CC_EnumDevices(m.MV_GIGE_DEVICE | m.MV_USB_DEVICE, dev_list)
        if ret != 0:
            raise RuntimeError("枚举设备失败 ret=0x%x" % ret)
        if dev_list.nDeviceNum == 0:
            raise RuntimeError("SDK 枚举到 0 台相机（检查USB连接、MVS客户端是否占用、usbfs挂载）")
        if index >= dev_list.nDeviceNum:
            raise RuntimeError("相机序号 %d 越界，共 %d 台" % (index, dev_list.nDeviceNum))
        info = m.cast(dev_list.pDeviceInfo[index],
                      m.POINTER(m.MV_CC_DEVICE_INFO)).contents
        self.model = "".join(chr(c) for c in info.SpecialInfo.stUsb3VInfo.chModelName if c)

        if self.cam.MV_CC_CreateHandle(info) != 0:
            raise RuntimeError("创建句柄失败")
        if self.cam.MV_CC_OpenDevice(m.MV_ACCESS_Exclusive, 0) != 0:
            self.cam.MV_CC_DestroyHandle()
            raise RuntimeError("打开设备失败：多半被 MVS 客户端独占，先关掉 MVS")

        # 关外触发、开连续采集 —— "连上了却没图" 的最常见根因
        self.cam.MV_CC_SetEnumValue("TriggerMode", m.MV_TRIGGER_MODE_OFF)
        if exposure_us and exposure_us > 0:
            self.cam.MV_CC_SetFloatValue("ExposureTime", float(exposure_us))
        if gain is not None:
            self.cam.MV_CC_SetFloatValue("Gain", float(gain))

        if self.cam.MV_CC_StartGrabbing() != 0:
            self.cam.MV_CC_CloseDevice()
            self.cam.MV_CC_DestroyHandle()
            raise RuntimeError("开始取流失败")

        payload = m.MVCC_INTVALUE()
        m.memset(m.byref(payload), 0, m.sizeof(m.MVCC_INTVALUE))
        self.payload = 0
        if self.cam.MV_CC_GetIntValue("PayloadSize", payload) == 0:
            self.payload = payload.nCurValue
        self._conv = None
        # ★ 必须保留 ctypes 数组对象本身。
        #   conv.pDstBuffer 是 POINTER(c_ubyte)，取出来的 memoryview 只有 1 个元素，
        #   np.frombuffer(conv.pDstBuffer, count=need) 会报
        #   "buffer is smaller than requested size"。
        self._dst = None
        self._conv_warned = False

    def read(self, timeout_ms=1500):
        m = self.mvs
        frame = m.MV_FRAME_OUT()
        m.memset(m.byref(frame), 0, m.sizeof(m.MV_FRAME_OUT))
        if self.cam.MV_CC_GetImageBuffer(frame, timeout_ms) != 0:
            return None
        try:
            fi = frame.stFrameInfo
            w, h = fi.nWidth, fi.nHeight
            need = w * h * 3
            # 若相机本身就配成 BGR8，直接搬运，省一次转换（有些固件同格式转换会报错）
            if fi.enPixelType == m.PixelType_Gvsp_BGR8_Packed:
                arr = np.ctypeslib.as_array(
                    m.cast(frame.pBufAddr, m.POINTER(m.c_ubyte)), shape=(need,))
                return arr.reshape(h, w, 3).copy()
            if self._dst is None or len(self._dst) < need:
                self._dst = (m.c_ubyte * need)()
            if self._conv is None:
                self._conv = m.MV_CC_PIXEL_CONVERT_PARAM()
                m.memset(m.byref(self._conv), 0, m.sizeof(self._conv))
            conv = self._conv
            conv.nWidth = w
            conv.nHeight = h
            conv.enSrcPixelType = fi.enPixelType
            conv.pSrcData = m.cast(frame.pBufAddr, m.POINTER(m.c_ubyte))
            conv.nSrcDataLen = fi.nFrameLen
            conv.enDstPixelType = m.PixelType_Gvsp_BGR8_Packed
            conv.pDstBuffer = m.cast(self._dst, m.POINTER(m.c_ubyte))
            conv.nDstLen = 0
            conv.nDstBufferSize = need
            ret = self.cam.MV_CC_ConvertPixelType(conv)
            if ret != 0:
                if not self._conv_warned:
                    print("[警告] 像素转换失败 ret=0x%x srcPixelType=0x%x（%dx%d）"
                          % (ret, fi.enPixelType, w, h), flush=True)
                    self._conv_warned = True
                return None
            arr = np.frombuffer(self._dst, dtype=np.uint8, count=need)
            return arr.reshape(h, w, 3).copy()
        finally:
            self.cam.MV_CC_FreeImageBuffer(frame)

    # ---- 运行时热调曝光/增益（功能10 标定采集预览的滑块用；功能9 也复用）

    def set_exposure_us(self, us):
        """热改曝光时间（微秒）；返回 MV_CC_SetFloatValue 返回码，0=成功。"""
        return self.cam.MV_CC_SetFloatValue("ExposureTime", float(us))

    def set_gain(self, db):
        """热改增益（dB）；返回 MV_CC_SetFloatValue 返回码，0=成功。"""
        return self.cam.MV_CC_SetFloatValue("Gain", float(db))

    def get_float_range(self, name):
        """读相机 float 节点的 [min, max, cur]；读失败返回 None。"""
        m = self.mvs
        st = m.MVCC_FLOATVALUE()
        m.memset(m.byref(st), 0, m.sizeof(st))
        if self.cam.MV_CC_GetFloatValue(name, st) != 0:
            return None
        return [float(st.fMin), float(st.fMax), float(st.fCurValue)]

    def close(self):
        try:
            self.cam.MV_CC_StopGrabbing()
            self.cam.MV_CC_CloseDevice()
            self.cam.MV_CC_DestroyHandle()
        except Exception:
            pass


# ---------------------------------------------------------------- 文件源（自检）

class ImageFileSource:
    """循环发布同一张图片，用于无相机时验证话题链路。"""

    def __init__(self, path):
        import cv2
        img = cv2.imread(path)
        if img is None:
            raise RuntimeError("读不到图片: %s" % path)
        self.img = img

    def read(self, timeout_ms=1500):
        return self.img

    def close(self):
        pass


# ---------------------------------------------------------------- 消息构造

def make_image_msg(Image, node, bgr, frame_id):
    """构造 sensor_msgs/Image 消息。

    ★ 性能陷阱（本机实测，3072x2048 BGR = 18.9MB）：
      先 msg = Image() 再 msg.data = bgr.tobytes() 的赋值会走生成代码里
      array.array 的逐元素路径，单次赋值 ~1.1s（发布循环被压到 0.9fps）；
      而一次性构造 Image(..., data=bytes) 只做一次底层 memcpy，~7ms。
      因此这里必须用构造参数一次性赋值，禁止分步赋值。
    """
    h, w = bgr.shape[:2]
    msg = Image(height=h, width=w, encoding="bgr8", is_bigendian=0,
                step=w * 3, data=bgr.tobytes())
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    return msg


# ---------------------------------------------------------------- 调参窗口（UI）

class CameraTuner:
    """OpenCV 调参窗口：增益 / 曝光(=亮度) / Brightness（相机支持才有）。

    拖动滑块 → 立即 MV_CC_SetFloatValue 改相机，预览缩略图不走 ROS。
    - Gain (dB)       线性映射
    - Exposure (ms)   对数映射（曝光跨度常是 15us~1s，线性根本没法拖）
    - Brightness      相机不支持就不显示这第三条滑块
    画面左上叠加当前值 + 画面均值(0..255)，一眼判断过曝/过暗。
    """

    WIN = "camera tuner  [q] close  [s] save"
    N = 1000

    def __init__(self, cam, mvs, preview_width=960):
        import cv2
        self.cv2 = cv2
        self.cam = cam
        self.mvs = mvs
        self.preview_width = preview_width
        self.status = ""
        self.slv = {}

        self.gain = self._q_float("Gain")
        self.exp = self._q_float("ExposureTime")
        self.bright = self._q_int("Brightness")

        cv2.namedWindow(self.WIN, cv2.WINDOW_NORMAL)
        if self.gain:
            s = self._lin(self.gain[2], self.gain[0], self.gain[1])
            cv2.createTrackbar("Gain (dB)", self.WIN, s, self.N, lambda v: None)
            self.slv["gain"] = s
        if self.exp:
            s = self._log(self.exp[2], self.exp[0], self.exp[1])
            cv2.createTrackbar("Exposure (ms)", self.WIN, s, self.N, lambda v: None)
            self.slv["exp"] = s
        if self.bright:
            s = self._lin(self.bright[2], self.bright[0], self.bright[1])
            cv2.createTrackbar("Brightness", self.WIN, s, self.N, lambda v: None)
            self.slv["bright"] = s

        parts = []
        if self.gain:
            parts.append("Gain %.2f dB" % self.gain[2])
        if self.exp:
            parts.append("Exposure %.2f ms" % (self.exp[2] / 1000.0))
        if self.bright:
            parts.append("Brightness %d" % int(self.bright[2]))
        print("[调参] 初始: %s%s" % ("  ".join(parts),
                                    "" if self.bright else "  (相机不支持 Brightness，只给 Gain/曝光)"))

    # ---- 参数查询 / 滑块映射

    def _q_float(self, name):
        m = self.mvs
        st = m.MVCC_FLOATVALUE()
        m.memset(m.byref(st), 0, m.sizeof(st))
        if self.cam.MV_CC_GetFloatValue(name, st) != 0:
            return None
        return [float(st.fMin), float(st.fMax), float(st.fCurValue)]

    def _q_int(self, name):
        m = self.mvs
        st = m.MVCC_INTVALUE()
        m.memset(m.byref(st), 0, m.sizeof(st))
        if self.cam.MV_CC_GetIntValue(name, st) != 0:
            return None
        return [float(st.nMin), float(st.nMax), float(st.nCurValue)]

    def _lin(self, v, lo, hi):
        if hi <= lo:
            return 0
        return max(0, min(self.N, int(round((v - lo) / (hi - lo) * self.N))))

    def _unlin(self, s, lo, hi):
        return lo + (hi - lo) * s / self.N

    def _log(self, v, lo, hi):
        lo = max(lo, 1e-6)
        if hi <= lo or v <= 0:
            return 0
        return max(0, min(self.N, int(round(math.log(max(v, lo) / lo) / math.log(hi / lo) * self.N))))

    def _unlog(self, s, lo, hi):
        lo = max(lo, 1e-6)
        return lo * (hi / lo) ** (s / self.N)

    # ---- 每帧调用：应用滑块变化 + 显示预览

    def tick(self, bgr):
        cv2 = self.cv2
        try:
            if cv2.getWindowProperty(self.WIN, cv2.WND_PROP_VISIBLE) < 1:
                return False
        except cv2.error:
            return False

        if self.gain:
            s = cv2.getTrackbarPos("Gain (dB)", self.WIN)
            if s >= 0 and s != self.slv["gain"]:
                v = self._unlin(s, self.gain[0], self.gain[1])
                ret = self.cam.MV_CC_SetFloatValue("Gain", float(v))
                if ret == 0:
                    self.slv["gain"] = s
                    self.gain[2] = v
                    self.status = ""
                else:
                    self.status = "Gain set failed ret=0x%x" % ret
        if self.exp:
            s = cv2.getTrackbarPos("Exposure (ms)", self.WIN)
            if s >= 0 and s != self.slv["exp"]:
                v = self._unlog(s, self.exp[0], self.exp[1])
                ret = self.cam.MV_CC_SetFloatValue("ExposureTime", float(v))
                if ret == 0:
                    self.slv["exp"] = s
                    self.exp[2] = v
                    self.status = ""
                else:
                    self.status = "Exposure set failed ret=0x%x" % ret
        if self.bright:
            s = cv2.getTrackbarPos("Brightness", self.WIN)
            if s >= 0 and s != self.slv["bright"]:
                v = int(round(self._unlin(s, self.bright[0], self.bright[1])))
                ret = self.cam.MV_CC_SetIntValue("Brightness", v)
                if ret == 0:
                    self.slv["bright"] = s
                    self.bright[2] = float(v)
                    self.status = ""
                else:
                    self.status = "Brightness set failed ret=0x%x" % ret

        h, w = bgr.shape[:2]
        if w > self.preview_width:
            k = self.preview_width / float(w)
            view = cv2.resize(bgr, (int(w * k), int(h * k)), interpolation=cv2.INTER_AREA)
        else:
            view = bgr.copy()

        lines = []
        if self.gain:
            lines.append("Gain %.2f dB" % self.gain[2])
        if self.exp:
            lines.append("Exposure %.2f ms" % (self.exp[2] / 1000.0))
        if self.bright:
            lines.append("Brightness %d" % int(self.bright[2]))
        lines.append("mean %.0f/255" % float(view.mean()))
        txt = "   ".join(lines)
        cv2.putText(view, txt, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 4)
        cv2.putText(view, txt, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 1)
        if self.status:
            cv2.putText(view, self.status, (8, view.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)

        cv2.imshow(self.WIN, view)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            return False
        if key == ord("s"):
            self.save_params()
        return True

    def save_params(self):
        import json
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_tune.json")
        d = {"saved": time.strftime("%Y-%m-%d %H:%M:%S")}
        if self.gain:
            d["gain_db"] = round(self.gain[2], 4)
        if self.exp:
            d["exposure_ms"] = round(self.exp[2] / 1000.0, 4)
        if self.bright:
            d["brightness"] = int(self.bright[2])
        try:
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(d, fh, ensure_ascii=False, indent=2)
            print("[保存] %s  %s" % (path, d), flush=True)
        except OSError as exc:
            print("[警告] 保存失败: %s" % exc, flush=True)

    def close(self):
        try:
            self.cv2.destroyWindow(self.WIN)
            self.cv2.waitKey(1)
        except Exception:
            pass


# ---------------------------------------------------------------- 入口

def parse_args(argv):
    ap = argparse.ArgumentParser(description="海康相机 → ROS2 /image_raw")
    ap.add_argument("--topic", default="/image_raw", help="发布话题（默认 /image_raw）")
    ap.add_argument("--fps", type=float, default=10.0, help="发布帧率上限（默认 10）")
    ap.add_argument("--camera", type=int, default=0, help="海康相机索引（默认 0）")
    ap.add_argument("--exposure-ms", type=float, default=15.0, help="曝光 ms（默认 15）")
    ap.add_argument("--gain", type=float, default=None, help="增益 dB（默认不动）")
    ap.add_argument("--image", default=None, help="不连相机：循环发布这张图片（自检用）")
    ap.add_argument("--size", default="11x8", help="仅用于打印标定命令（内角点，默认 11x8）")
    ap.add_argument("--square", default="0.015", help="仅用于打印标定命令（米，默认 0.015）")
    ap.add_argument("--frame-id", default="camera", help="header.frame_id（默认 camera）")
    ap.add_argument("--ui", action="store_true", help="打开调参窗口（实时调 Gain/曝光/Brightness）")
    ap.add_argument("--preview-width", type=int, default=960, help="调参窗口预览宽度（默认 960）")
    ap.add_argument("--pub-scale", type=int, default=1,
                    help="发布前降采样倍数：1=满分辨率（默认 1），2=半分辨率，3=1/3")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    rclpy, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, Image = import_ros()

    src = None
    try:
        if args.image:
            src = ImageFileSource(args.image)
            print("[信息] 自检模式：循环发布 %s" % args.image)
        else:
            try:
                src = HikSource(args.camera, exposure_us=args.exposure_ms * 1000.0,
                                gain=args.gain)
            except Exception as exc:
                print("[错误] %s" % exc)
                return 1
            print("[信息] 已连接 %s" % src.model)

        rclpy.init()
        node = rclpy.create_node("hik_image_publisher")
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        pub = node.create_publisher(Image, args.topic, qos)

        tuner = None
        if args.ui:
            if hasattr(src, "cam"):
                try:
                    tuner = CameraTuner(src.cam, src.mvs, args.preview_width)
                    print("[信息] 调参窗口已打开：拖滑块实时改 Gain/曝光/Brightness；q 关窗口；s 保存当前值")
                except Exception as exc:
                    print("[警告] 调参窗口打开失败: %s（继续发布图像流）" % exc)
                    tuner = None
            else:
                print("[提示] 自检模式（--image）没有相机，忽略 --ui")

        print("[信息] 发布 %s  @ %.0f fps（Ctrl+C 结束）" % (args.topic, args.fps))
        print("[提示] 另开一个终端执行：")
        print("  source /opt/ros/humble/setup.bash")
        print("  ros2 run camera_calibration cameracalibrator --size %s --square %s \\"
              % (args.size, args.square))
        print("      image:=%s camera:=/camera --no-service-check" % args.topic)

        period = 1.0 / max(1e-3, args.fps)
        last_print = time.time()
        print_count = 0
        count = 0
        try:
            while rclpy.ok():
                t0 = time.time()
                bgr = src.read()
                if bgr is None:
                    time.sleep(0.02)
                    continue
                if tuner is not None:
                    try:
                        if not tuner.tick(bgr):
                            print("[信息] 调参窗口已关闭，继续发布图像流")
                            tuner.close()
                            tuner = None
                    except Exception as exc:
                        print("[警告] 调参窗口异常已关闭: %s（继续发布图像流）" % exc)
                        try:
                            tuner.close()
                        except Exception:
                            pass
                        tuner = None
                pub_bgr = bgr
                if args.pub_scale and args.pub_scale > 1:
                    pub_bgr = bgr[::args.pub_scale, ::args.pub_scale]
                    if not pub_bgr.flags["C_CONTIGUOUS"]:
                        pub_bgr = np.ascontiguousarray(pub_bgr)
                pub.publish(make_image_msg(Image, node, pub_bgr, args.frame_id))
                count += 1
                now = time.time()
                if now - last_print >= 5.0:
                    h, w = pub_bgr.shape[:2]
                    fps = (count - print_count) / (now - last_print)
                    print("[发布] %dx%d  累计 %d 帧，近 %.1f fps" % (w, h, count, fps))
                    last_print, print_count = now, count
                rest = period - (time.time() - t0)
                if rest > 0:
                    time.sleep(rest)
        except KeyboardInterrupt:
            pass
        except Exception as exc:
            # Ctrl+C / kill 时 rclpy 的 context 可能已失效，publish 会抛 RCLError；
            # 这属于正常退出路径，不要吐一堆 traceback 吓用户。
            if rclpy.ok():
                print("[错误] 运行异常: %s" % exc)
                raise
            print("[信息] 收到退出信号")
        finally:
            if tuner is not None:
                tuner.close()
            print("\n[信息] 退出，共发布 %d 帧" % count)
            node.destroy_node()
            rclpy.try_shutdown()
        return 0
    finally:
        if src is not None:
            src.close()


if __name__ == "__main__":
    sys.exit(main())
