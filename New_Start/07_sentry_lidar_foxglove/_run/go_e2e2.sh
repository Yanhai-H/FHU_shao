#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
rm -f _run/12_fox.log
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8769 --plot-port 9883 --img-port 9890 --ann-port 9891 > _run/12_fox.log 2>&1 &
FOX=$!
sleep 10
echo "===== 1) 目标就是当前原点 → 应立即到达 ====="
/usr/bin/python3 go.py 0.0 0.0 --ws-port 8769 --goal-port 9879 --timeout 15 --period 1.0
echo "退出码=$?"
echo
echo "===== 2) --stop ====="
/usr/bin/python3 go.py --stop --goal-port 9879
echo
echo "===== 3) 交互模式：先 0,0 再 q ====="
printf '0 0\nq\n' | /usr/bin/python3 go.py -i --ws-port 8769 --goal-port 9879 --timeout 10 --period 1.5
echo "退出码=$?"
kill $FOX 2>/dev/null
sleep 0.5
echo "===== 服务端目标日志 ====="
grep -a "\[nav\] 目标\|\[nav\] 已" _run/12_fox.log | tail -6
