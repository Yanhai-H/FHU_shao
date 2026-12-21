#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""drive_x_nav.py —— 按「导航仓 /home/feihu/shaobing」的底盘协议只发 x 轴速度

参考实现（只读，未改导航仓）：
  cod_-rm2026_-navigation/src/feihu_decision/rm_serial_driver/
      src/rm_serial_driver.cpp      sendData(): 导航速度 → 底盘字段
      include/rm_serial_driver/packet.hpp   SendPacketVision (59 B, 头 0xA5)
  cod_-rm2026_-navigation/src/ros2_simple_serial/src/cod_serial.cpp
      [0xA5][float vx][float vy][float vz][uint16 累加和] (15 B)

本脚本只往底盘发 x 方向速度，**vy 恒 0、wz 恒 0**（y 轴不动、不旋转）。

  --proto rm （默认）: SendPacketVision 59 B（rm_serial_driver 当前真实导航用）
      off 0 header 0xA5
      off 45 float linear_x  = vx * 8.0      （与 sendDataTwist / sendData 一致）
      off 49 float linear_y  = 0
      off 53 float angular_z = -wz * 8.0 = 0 （电控约定与 ROS 相反，wz=0 时无影响）
      off 57 uint16 CRC16(0..56)             （rm_serial_driver crc.cpp，MCRF4XX）
      默认串口 /dev/ttyUSB0 @115200
  --proto cod: 15 B 简易包（ros2_simple_serial）
      [0xA5][float vx][float vy][float vz=0][uint16 sum(bytes[0:13])]
      默认串口 /dev/ttyACM0 @115200（--scale 可再放大）

注意：运行前先停掉占用串口的程序（nav2 的 rm_serial_driver / cod_serial / 13.x 的
      start.sh / drive_x_only.py 等）；先 --print-only 核对字节；先小速度 0.05~0.10。

用法：
  /usr/bin/python3 drive_x_nav.py --print-only --vx 0.10
  /usr/bin/python3 drive_x_nav.py --proto rm  --vx 0.10 --sec 3
  /usr/bin/python3 drive_x_nav.py --proto cod --port /dev/ttyACM0 --vx 0.10 --sec 3
"""
import argparse
import os
import select
import struct
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

RM_LEN = 59
RM_HEAD = 0xA5
RM_OFF_LX, RM_OFF_LY, RM_OFF_AZ, RM_OFF_CRC = 45, 49, 53, 57
COD_LEN = 15
COD_HEAD = 0xA5


def crc16_mcrf4xx(data: bytes) -> int:
    """CRC-16/MCRF4XX（poly 0x8408 反射、init 0xFFFF），与 rm_serial_driver/crc.cpp 一致"""
    import elec_protocol as ep
    return ep.crc16(data)


def encode_rm_packet(vx, vy, wz, scale=8.0):
    """SendPacketVision 59 B：云台/视觉/开火字段均 0，仅填 navigation 三个 float。"""
    packet = bytearray(RM_LEN)
    packet[0] = RM_HEAD
    # fire_cmd bitfield = 0、tracking/id/armors_num/瞄准数据全 0
    if wz == 0.0:
        angular_z = 0.0            # 正零，避免 -0.0 写成 0x80000000（数值同为 0，只是字节不直观）
    elif 0.0 < wz < 0.0348:
        angular_z = -2.1
    elif -0.0348 < wz < 0.0:
        angular_z = 2.1
    else:
        angular_z = -wz * scale
    struct.pack_into("<f", packet, RM_OFF_LX, float(vx) * scale)
    struct.pack_into("<f", packet, RM_OFF_LY, float(vy) * scale)
    struct.pack_into("<f", packet, RM_OFF_AZ, float(angular_z))
    crc = crc16_mcrf4xx(bytes(packet[:RM_LEN - 2]))
    struct.pack_into("<H", packet, RM_OFF_CRC, crc)
    return bytes(packet)


def encode_cod_packet(vx, vy, vz, scale=1.0):
    """cod_serial.cpp 15 B：[0xA5][float vx][float vy][float vz][uint16 累加和]。"""
    packet = bytearray(COD_LEN)
    packet[0] = COD_HEAD
    struct.pack_into("<f", packet, 1, float(vx) * scale)
    struct.pack_into("<f", packet, 5, float(vy) * scale)
    struct.pack_into("<f", packet, 9, float(vz) * scale)
    checksum = sum(packet[:13]) & 0xFFFF
    struct.pack_into("<H", packet, 13, checksum)
    return bytes(packet)


def encode(proto, vx, vy, wz, scale):
    if proto == "rm":
        return encode_rm_packet(vx, vy, wz, scale)
    return encode_cod_packet(vx, vy, 0.0, scale)


def open_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attr = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag = attr[0], attr[1], attr[2], attr[3]
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
               termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
    attr[0], attr[1], attr[2], attr[3] = iflag, oflag, cflag, lflag
    attr[4] = termios.B115200
    attr[5] = termios.B115200
    attr[6][termios.VMIN] = 0
    attr[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    return fd


def main():
    ap = argparse.ArgumentParser(description="按导航仓协议只发 x 轴速度（vy=0, wz=0）")
    ap.add_argument("--proto", choices=("rm", "cod"), default="rm",
                    help="rm=rm_serial_driver 59B SendPacketVision（默认）；cod=15B 简易包")
    ap.add_argument("--port", default="",
                    help="串口设备；默认 rm→/dev/ttyUSB0，cod→/dev/ttyACM0")
    ap.add_argument("--vx", type=float, default=0.10,
                    help="x 轴速度 m/s（rm 协议发 vx*scale；建议先 0.05~0.10）")
    ap.add_argument("--scale", type=float, default=None,
                    help="速度倍率；默认 rm=8.0（同 rm_serial_driver sendData），cod=1.0")
    ap.add_argument("--sec", type=float, default=3.0, help="运行秒数，结束后自动发停车帧")
    ap.add_argument("--rate", type=float, default=20.0, help="下发频率 Hz")
    ap.add_argument("--print-only", action="store_true", help="只打印报文，不打开串口")
    a = ap.parse_args()

    scale = a.scale if a.scale is not None else (8.0 if a.proto == "rm" else 1.0)
    port = a.port or ("/dev/ttyUSB0" if a.proto == "rm" else "/dev/ttyACM0")
    f_go = encode(a.proto, a.vx, 0.0, 0.0, scale)
    f_stop = encode(a.proto, 0.0, 0.0, 0.0, scale)

    msg = "协议=%s 长度=%d 运行 %.1fs @%.0fHz  vx=%+.3f m/s (×%.1f => %+.3f)  vy=0  wz=0"
    print(msg % (a.proto, len(f_go), a.sec, a.rate, a.vx, scale, a.vx * scale))
    print("go  :", f_go.hex())
    print("stop:", f_stop.hex())
    if a.print_only:
        print("[print-only] 未打开串口 / 未发送")
        return 0

    if not os.path.exists(port):
        print("[错误] 串口 %s 不存在（先确认 USB 线/udev，并停掉占用它的导航或视觉程序）" % port)
        return 2
    try:
        fd = open_serial(port)
    except Exception as e:
        print("[错误] 打开 %s 失败: %s（确认没有其它进程占用）" % (port, e))
        return 2

    period = 1.0 / max(1.0, a.rate)
    sent = 0
    try:
        t0 = time.monotonic()
        nxt = t0
        while True:
            now = time.monotonic()
            if now - t0 >= a.sec:
                break
            try:
                r, _, _ = select.select([fd], [], [], 0)
                if r:
                    os.read(fd, 4096)
            except OSError:
                pass
            if now >= nxt:
                os.write(fd, f_go)
                sent += 1
                nxt = now + period
            else:
                time.sleep(min(0.005, nxt - now))
        t_stop = time.monotonic()
        while time.monotonic() - t_stop < 0.4:
            os.write(fd, f_stop)
            time.sleep(period)
        print("已发送 %d 帧 x 速度（vy=wz=0），随后 0.4s 停车帧，退出" % sent)
    finally:
        try:
            os.close(fd)
        except OSError:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
