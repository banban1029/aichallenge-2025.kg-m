#!/bin/bash

arg="$1"

IFS='=' read -r name value <<< "$arg"

source ../../../../install/setup.bash

if [[ $name == "traj" ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=$name -p file:=$value
elif [[ $name == acc* || $name == steer* ]]; then
    ros2 run trajectory_changer trajectory_changer --ros-args -p name:=$name -p value:=$value
else
    echo "$name is invalid"
fi
