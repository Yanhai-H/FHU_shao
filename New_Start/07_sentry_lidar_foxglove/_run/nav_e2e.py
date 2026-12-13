"""真实建图→规划→nav-out 的端到端（进程内，不需硬件）。"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import json, threading, time
import numpy as np
import lidar_bridge as lb
import lidar_selftest as st

hub = st.FakeHub()
o = st.Opts(); o.nav_port = 9877; o.nav_send = True
pub = lb.LidarPublisher(hub, o)
for i in range(24):
    pos = np.array([0.08 * i, 0.02 * i, np.radians(3.0) * min(i, 10) / 10])
    f = {"gen": 1, "stamp_ns": time.time_ns(), "pts3d": st.room_scan(pos, seed=i),
         "pts2d": None, "raw_n": 0}
    f["pts2d"] = f["pts3d"][:, :2]
    pub._on_frame(f)
g = (pub.mapper.pose[0] + 0.80, pub.mapper.pose[1] + 0.30)
print("位姿 %.2f,%.2f 目标 %.2f,%.2f  规划=%s" %
      (pub.mapper.pose[0], pub.mapper.pose[1], g[0], g[1], pub.set_goal_text('{"x":%f,"y":%f}' % g)))
pub.receiver = object()          # 只有"非 None"判定，_nav_command 不调用它
pub.nav.tick(pub.mapper)
print("nav.vx=%.3f nav.w=%.3f path=%d 点  guide=%s" %
      (pub.nav.vx, pub.nav.w, len(pub.nav.path), pub.nav.guide))
print("本拍判定:", pub._nav_command())
th = threading.Thread(target=pub._nav_out, daemon=True); th.start()
time.sleep(3.0)
pub.stop.set(); time.sleep(0.3)
print("nav_out 实发 %.1f Hz，seq=%d，mode=%d vx=%+.2f wz=%+.2f，why=%s" %
      (pub.nav_out_hz, pub.nav_out_seq, pub.nav_out_mode, pub.nav_out_vx,
       pub.nav_out_wz, pub.nav_out_why))
