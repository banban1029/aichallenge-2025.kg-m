#!/bin/bash
source /aichallenge/workspace/install/setup.bash

# change traj
ros2 run trajectory_changer trajectory_changer --ros-args -p name:=traj -p file:=banban_trajectory_sim_25_35_safety_1G.csv







