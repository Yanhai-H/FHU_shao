#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
cat > _run/11_dump.py <<'PY'
import socket, json, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", 9877)); s.settimeout(0.3)
t0 = time.time(); n = 0; last = None
while time.time() - t0 < 30:
    try:
        d, _ = s.recvfrom(2048)
    except socket.timeout:
        continue
    n += 1; p = json.loads(d)
    k = (p["mode"], round(p["vx"], 2), round(p["wz"], 2))
    if k != last:
        print("t=%5.1fs mode=%d vx=%+.2f wz=%+.2f" % (time.time() - t0, *k), flush=True)
        last = k
print("总包数 %d" % n, flush=True)
PY
rm -f _run/11_dump.log _run/11_fox.log
/usr/bin/python3 _run/11_dump.py > _run/11_dump.log 2>&1 &
DUMP=$!
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8768 --plot-port 9882 --img-port 9888 --ann-port 9889 > _run/11_fox.log 2>&1 &
FOX=$!
sleep 10
echo "===== go.py 目标 (0.8, 0.0) ====="
/usr/bin/python3 go.py 0.8 0.0 --ws-port 8768 --goal-port 9879 --timeout 12 --period 1.5
echo "===== 退出码 $? ====="
sleep 1
kill $FOX $DUMP 2>/dev/null
sleep 0.5
echo "===== 9877 指令 ====="; cat _run/11_dump.log
echo "===== 服务端目标日志 ====="; grep -a "\[nav\] 目标\|\[nav\] 已" _run/11_fox.log | head -4
