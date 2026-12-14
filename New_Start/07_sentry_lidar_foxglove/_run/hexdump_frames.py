import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import elec_protocol as ep

def dump(name, b, fields):
    print("%s  共 %d 字节" % (name, len(b)))
    for off in range(0, len(b), 8):
        chunk = b[off:off+8]
        print("  %3d | %-23s | %s" % (off, " ".join("%02X" % c for c in chunk),
                                      " ".join("%3d" % c for c in chunk)))
    print("  字段: " + fields)
    print()

down = ep.encode_vision(True, False, 0.350, 0.0, 0.0, 0.120, 0.0, 0.0)
nav  = ep.encode_nav(1, 0.375, 0.479)
up   = ep.encode_gimbal(1, (1.0, 0.0, 0.0, 0.0), 0.352, 0.010, 0.121, 0.002, 22.0, 7)

dump("① 下行云台帧 VisionToGimbal（29 B, head='SP'）", down,
     "head SP | mode=1 | yaw=0.350 | yaw_vel=0 | yaw_acc=0 | pitch=0.120 | pitch_vel=0 | pitch_acc=0 | crc")
dump("② 下行导航帧 NavToChassis（13 B, head='SN'）", nav,
     "head SN | mode=1 | vx=0.375 | wz=0.479 | crc")
dump("③ 上行状态帧 GimbalToVision（43 B, head='SP'）", up,
     "head SP | mode=1 | q=w1 x0 y0 z0 | yaw=0.352 | yaw_vel=0.010 | pitch=0.121 | pitch_vel=0.002 | 弹速=22.0 | 弹量=7 | crc")

print("④ 串口上连续两个 write() 之后的实际字节流（29+13 = 42 B）")
print("  " + " ".join("%02X" % c for c in down + nav))
print("  拆帧只看前两字节: 53 50 → 29 B 云台帧；53 4E → 13 B 导航帧")
print()

print("⑤ 接错位演示：电控若死按 29 字节切，第 2 块会从 13 B 帧中间开始")
stream = down + nav + down
print("  正确: [53 50 ..29..] [53 4E ..13..] [53 50 ..29..]")
print("  错误: 前 29 B 正常，第 30 字节起是 53 4E ... → 当成 yaw 的低字节，CRC 必然失败")
print("  流长度 %d = 29+13+29" % len(stream))
