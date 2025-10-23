#!/bin/bash
source /aichallenge/workspace/install/setup.bash

# change steer
ros2 run trajectory_changer trajectory_changer --ros-args -p name:=steer -p value:=1.639
