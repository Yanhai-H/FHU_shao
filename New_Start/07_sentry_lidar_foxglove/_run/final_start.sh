#!/bin/bash
cd /home/feihu/sp_vision_25/New_Start/07_sentry_lidar_foxglove
timeout -s INT -k 5 26 ./start.sh --no-camera --no-serial > _run/16_start.log 2>&1
grep -aE "定点移动|手动点动|目的地|底盘下发|雷达" _run/16_start.log | head -8
