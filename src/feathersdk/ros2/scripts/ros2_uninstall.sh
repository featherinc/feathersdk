#!/bin/bash

sudo apt remove --purge ros-humble-* python3-colcon-core -y
sudo apt autoremove -y

/usr/bin/pip3 uninstall -y colcon-cmake colcon-ros colcon-python-setup-py colcon-recursive-crawl catkin-pkg colcon-library-path colcon-pkg-config colcon-test-result

sudo dpkg -r ros2-apt-source
sudo rm -f /etc/apt/sources.list.d/ros2*.list
sudo apt update
