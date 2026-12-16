#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8771 --plot-port 9885 --img-port 9894 --ann-port 9895 > _run/14_fox.log 2>&1 &
FOX=$!
sleep 10
/usr/bin/python3 - <<'EOF'
import time, go
feed = go.StatusFeed("127.0.0.1", 8771)
print("订阅:", feed._sub)
time.sleep(1.0); feed.pump(0.3)
print("设目标前 goal=%r guide=%r" % (feed.latest.get("goal"), feed.latest.get("guide")))
go.send_goal(0.0, 0.0, 9879)
t0 = time.time()
while time.time() - t0 < 4:
    feed.pump(0.3)
    st = feed.latest
    print("t=%4.1f goal=%r dist=%r guide=%r" % (time.time()-t0, st.get("goal"),
          st.get("goal_dist"), st.get("guide")))
    time.sleep(0.5)
EOF
kill $FOX 2>/dev/null
