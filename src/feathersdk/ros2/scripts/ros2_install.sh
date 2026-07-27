#!/bin/bash

if [ $# -ne 1 ]; then
    echo "Usage: $0 <ubuntu-version>"
    echo "  22.04 -> humble"
    echo "  24.04 -> jazzy"
    exit 1
fi

case "$1" in
    24.04) ROS_DISTRO=jazzy ;;
    22.04) ROS_DISTRO=humble ;;
    *)
        echo "Error: unsupported Ubuntu version '$1'. Use 22.04 or 24.04."
        exit 1
        ;;
esac

sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo apt install -y software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update && sudo apt upgrade -y
sudo apt install -y "ros-${ROS_DISTRO}-desktop"
sudo apt install -y python3-colcon-common-extensions

