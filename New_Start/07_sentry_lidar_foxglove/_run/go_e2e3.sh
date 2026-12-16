#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8772 --plot-port 9886 --img-port 9896 --ann-port 9897 > _run/15_fox.log 2>&1 &
FOX=$!
sleep 10
echo "===== A) 巡逻两点：先到原点，再走 0.8m（车不会真动 → 第二条超时） ====="
/usr/bin/python3 go.py --tour 0,0 0.8,0 --ws-port 8772 --goal-port 9879 --timeout 6 --period 2
echo "退出码=$?"
echo
echo "===== B) 走到一半被 --stop 打断 → 应报[取消] ====="
/usr/bin/python3 go.py 2.0 0.0 --ws-port 8772 --goal-port 9879 --timeout 20 --period 2 &
GO=$!
sleep 3
/usr/bin/python3 go.py --stop --goal-port 9879 >/dev/null
wait $GO
echo "退出码=$?"
kill $FOX 2>/dev/null
