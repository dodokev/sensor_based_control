# Robust Mobile Robot With Slip Disturbances

ROS 2 Kilted workspace packages and setup instructions for Ubuntu 24.04 (Noble).

> This branch (`kilted-devel`) targets Kilted. Do not reuse setup instructions or source branches from `main` as if they were Kilted-compatible.

## Install ROS 2 and system dependencies

Install ROS 2 Kilted using the [official Ubuntu deb-package instructions](https://docs.ros.org/en/kilted/Installation/Ubuntu-Install-Debs.html).

```bash
sudo apt update
sudo apt install -y \
  ros-kilted-desktop \
  ros-kilted-ros-gz \
  ros-kilted-robot-localization \
  ros-kilted-turtlebot3 \
  ros-kilted-rviz2 \
  geographiclib-tools \
  libgeographiclib-dev \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-numpy \
  python3-pandas \
  build-essential \
  git
```

This project uses Gazebo Sim and the `ros_gz_sim` ROS package, so `ros-kilted-ros-gz` is required. Do not use Gazebo Classic or `gazebo-ros-pkgs` for this simulation.

Initialize rosdep once on a new machine:

```bash
sudo rosdep init
rosdep update
```

## Create the workspace and import dependencies

Clone this branch and use `vcs import` with `dependencies.repos`:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch kilted-devel https://github.com/dodokev/sensor_based_control.git
cd ~/ros2_ws
vcs import --recursive src < src/sensor_based_control/dependencies.repos
```

Install the dependencies declared by the workspace package manifests:

```bash
source /opt/ros/kilted/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro kilted --recurse --default-yes
```

## Build and launch

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
```

Simulation:

```bash
ros2 launch TP_sensor_based_control sim.launch.py
```

Real robot:

```bash
ros2 launch TP_sensor_based_control control.launch.py
```
