#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
mkdir -p _run
cat > _run/10_dump.py <<'PY'
import socket, json, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("127.0.0.1", 9877)); s.settimeout(0.3)
t0 = time.time(); n = 0; last = None
while time.time() - t0 < 12:
    try:
        d, _ = s.recvfrom(2048)
    except socket.timeout:
        continue
    n += 1; p = json.loads(d)
    k = (p["mode"], round(p["vx"], 3), round(p["wz"], 3))
    if k != last:
        print("t=%5.2fs mode=%d vx=%+.3f wz=%+.3f" % (time.time() - t0, *k), flush=True)
        last = k
print("总包数 %d" % n, flush=True)
PY
rm -f _run/10_dump.log _run/10_fox.log
/usr/bin/python3 _run/10_dump.py > _run/10_dump.log 2>&1 &
DUMP=$!
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8767 --plot-port 9881 --img-port 9886 --ann-port 9887 > _run/10_fox.log 2>&1 &
FOX=$!
sleep 3
/usr/bin/python3 - <<'EOF'
import json, socket, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
print("--- 点动 vx=0.25 wz=-0.15 ttl=400ms，发 12 次(1.2s)")
for _ in range(12):
    s.sendto(json.dumps({"vx": 0.25, "wz": -0.15, "ttl_ms": 400}).encode(), ("127.0.0.1", 9879))
    time.sleep(0.1)
print("--- 停发 1.5s")
time.sleep(1.5)
print("--- 超大速度 vx=9 wz=-9（看限幅）")
for _ in range(4):
    s.sendto(json.dumps({"vx": 9, "wz": -9, "ttl_ms": 300}).encode(), ("127.0.0.1", 9879))
    time.sleep(0.1)
time.sleep(0.6)
print("--- stop")
s.sendto(json.dumps({"stop": True}).encode(), ("127.0.0.1", 9879))
EOF
sleep 4
kill $FOX $DUMP 2>/dev/null
sleep 0.5
echo "=== 9877 指令变化 ==="
cat _run/10_dump.log
echo "=== 手动日志（去重）==="
grep -a "手动" _run/10_fox.log | sort | uniq -c | head -6
