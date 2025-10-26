#!/bin/bash
source /aichallenge/workspace/install/setup.bash

# get 
COMP_ID=$(ros2 component list /control/control_container | grep controller_node_exe | awk '{print $1}')
echo "Controller component ID: $COMP_ID"

# unload
ros2 component unload /control/control_container "$COMP_ID"

# restart
ros2 launch aichallenge_submit_launch trajectory_follower.launch.xml