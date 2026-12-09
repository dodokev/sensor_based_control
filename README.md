# Robust Mobile Robot With Slip Disturbances

ROS 2 Kilted workspace packages and setup instructions for Ubuntu 24.04 (Noble).

> This branch targets Kilted. The repository's `main` branch remains the existing Humble setup.

## Install system and ROS dependencies

Install ROS 2 Kilted using the [official Ubuntu deb-package instructions](https://docs.ros.org/en/kilted/Installation/Ubuntu-Install-Debs.html), then install the workspace tools and runtime dependencies:

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-colcon-common-extensions \
  python3-numpy \
  python3-pandas \
  python3-rosdep \
  python3-vcstool \
  ros-kilted-desktop \
  ros-kilted-gz-sim \
  ros-kilted-geographic-msgs \
  ros-kilted-joint-state-publisher \
  ros-kilted-navigation2 \
  ros-kilted-nav2-bringup \
  ros-kilted-robot-state-publisher \
  ros-kilted-robot-localization \
  ros-kilted-rviz2 \
  ros-kilted-slam-toolbox \
  ros-kilted-tf-transformations \
  ros-kilted-turtlebot3 \
  ros-kilted-turtlebot3-msgs \
  ros-kilted-turtlebot3-gazebo \
  ros-kilted-xacro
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
source /opt/ros/kilted/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro kilted -r -y
colcon build --symlink-install
source install/setup.bash
```

The `rosdep install` step resolves package-level apt dependencies from the imported packages' manifests. Run it again whenever the source dependencies change.

## Dependency branches

The upstream dependencies do not currently publish branches named `kilted`. This manifest uses their current `main` branches when available, and ROS 2-compatible branches (`ros2` or `rolling-devel`) for repositories without a suitable `main` branch. These upstream branches can change independently; Kilted compatibility has not been verified by building this workspace.

## Launch

```bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger

# Simulation
ros2 launch TP_sensor_based_control sim.launch.py

# Real robot
ros2 launch TP_sensor_based_control control.launch.py
```
