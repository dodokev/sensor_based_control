# Robust Mobile Robot With Slip Disturbances

ROS 2 Humble workspace packages and setup instructions for Ubuntu 22.04.

## Install system and ROS dependencies

This assumes ROS 2 Humble is installed and its apt repository is configured. Install the workspace tools and common runtime dependencies:

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-geographic-msgs \
  ros-humble-joint-state-publisher \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-slam-toolbox \
  ros-humble-tf-transformations \
  ros-humble-xacro
```

Initialize rosdep if needed, then update its package index:

```bash
sudo rosdep init 2>/dev/null || true
rosdep update
```

## Import source dependencies and build

From the repository root, clone this project into the workspace's `src` directory (or use your existing checkout there), then import the manifest recursively:

```bash
mkdir -p ~/ros2_ws/src
# If needed, clone this repository into ~/ros2_ws/src/sensor_based_control first.
cd ~/ros2_ws
vcs import --recursive src < src/sensor_based_control/dependencies.repos
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

The `rosdep install` step resolves package-level apt dependencies from the imported packages' manifests. Run it again whenever the source dependencies change.

## Dependency branches

The manifest uses Humble branches wherever available. `geographic_info` currently has a `ros2` branch rather than a branch named `humble`; `rf2o_laser_odometry` provides a `ros2` branch. `robot_localization` uses `humble-devel`.


## Installation and Launch
source /opt/ros/humble/setup.bash

mkdir yourworkspace

cd yourworkspace

colcon build

source install/setup.sh

export ROS_DOMAIN_ID=30

export TURTLEBOT3_MODEL=burger

In simulation :
ros2 launch TP_sensor_based_control custom_world.launch.py

On the real robot :
ros2 launch TP_sensor_based_control control.launch.py
