#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
/usr/bin/python3 foxglove_sentry.py --lidar --nav-send --nav-port=9877 --goal-port=9879 \
  --ws-port 8770 --plot-port 9884 --img-port 9892 --ann-port 9893 > _run/13_fox.log 2>&1 &
FOX=$!
sleep 10
/usr/bin/python3 - <<'EOF'
import json, time, go
go.send_goal(0.0, 0.0, 9879)
feed = go.StatusFeed("127.0.0.1", 8770)
print("ok=", feed.ok, "err=", feed.err, "sub=", feed._sub)
t0 = time.time()
while time.time() - t0 < 5:
    feed.pump(0.3)
    st = feed.latest
    if st:
        print("goal=%r pose=%r goal_dist=%r guide=%r" % (
            st.get("goal"), st.get("pose"), st.get("goal_dist"), st.get("guide")))
        print("  goal_match=%s pose_dist=%s is_arrived=%s" % (
            go.goal_match(st, (0.0, 0.0)), go.pose_dist(st, (0.0, 0.0)),
            go.is_arrived(st, (0.0, 0.0), 0.35)))
        break
EOF
kill $FOX 2>/dev/null
