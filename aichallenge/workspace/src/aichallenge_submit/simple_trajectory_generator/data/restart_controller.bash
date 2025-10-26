#!/bin/bash
source ../../../../install/setup.bash

# control_container の PID を取得
PID=$(ps aux ww| grep '[c]ontrol_container' | awk '{print $2}')

# PID が空でない場合に kill
if [ -n "$PID" ]; then
    kill -s SIGKILL $PID
    echo "control_container killed (PID: $PID)"
else
    echo "control_container not running"
fi

nohup ros2 launch aichallenge_submit_launch trajectory_follower.launch.xml > /dev/null 2>&1 &

echo "restart control"
