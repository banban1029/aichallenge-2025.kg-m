#!/bin/bash
source /aichallenge/workspace/install/setup.bash

# get 
ros2 run trajectory_changer trajectory_changer --ros-args -p file_name:=start_line.csv