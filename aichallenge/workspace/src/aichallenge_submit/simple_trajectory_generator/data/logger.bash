#!/bin/bash
set -e
source ../../../../install/setup.bash
ros2 run logger logger &
NODE_PID=$!

# Ctrl+Cを押した時に子プロセスも殺す
trap "echo 'Killing node...'; kill -INT $NODE_PID; wait $NODE_PID" SIGINT

# 子プロセスが終了するまで待機
wait $NODE_PID
echo "Node stopped."