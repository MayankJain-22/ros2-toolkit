
#!/bin/bash
# this file is just for installing simple development tools for in case we shift our project to another computer 
set -e

echo "Installing ROS 2 development tools..."

sudo apt-get update

sudo apt-get install -y \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-pip \
    git

echo "Development dependencies installed!"
