#!/bin/bash

source /opt/ros/humble/setup.bash
source ~/Workspace/feather_ros2_ws/install/setup.bash

ros2 launch feather_ros2 feather_robot.launch.py config_path:=/home/feather/Workspace/justin_featheros/feathersdk/src/feathersdk/ros2/configs/robot_conf.py