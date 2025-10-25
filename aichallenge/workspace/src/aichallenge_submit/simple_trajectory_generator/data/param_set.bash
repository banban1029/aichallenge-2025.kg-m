#!/bin/bash

arg="$1"

IFS='=' read -r name value <<< "$arg"

source ../../../../install/setup.bash

if [[ $name == "traj" ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=$name -p file:=$value
elif [[ $name == acc* || $name == steer* ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=$name -p value:=$value
elif [[ $name == street ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=acc0 -p value:=$value
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=acc2 -p value:=$value
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=acc4 -p value:=$value
elif [[ $arg == preset ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=steer5 -p value:=1.4
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=steer9 -p value:=1.3
else
    echo "$name is invalid"
fi
