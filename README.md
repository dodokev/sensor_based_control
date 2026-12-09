# Robust Mobile Robot With Slip Disturbances

ROS 2 Kilted workspace packages and setup instructions for Ubuntu 24.04 (Noble).

> This branch (`kilted-devel`) targets Kilted. The repository's `main` branch remains the Humble setup.

## Install ROS 2 and system dependencies

First install ROS 2 Kilted on Ubuntu 24.04 using the [official deb-package instructions](https://docs.ros.org/en/kilted/Installation/Ubuntu-Install-Debs.html). Then install the workspace tools and the dependencies used by this project:

```bash
sudo apt update
sudo apt install -y \
  ros-kilted-ros-base \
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

`ros-kilted-ros-gz` provides the ROS/Gazebo Sim integration and its compatible Gazebo Sim dependencies. Do not install `gz-sim7` or the Gazebo Classic `gazebo-ros-pkgs` for this Kilted workspace. GeographicLib's Ubuntu package names are `geographiclib-tools` and `libgeographiclib-dev`.

## Create the workspace and import source dependencies

The repositories listed in `dependencies.repos` are built from source. From a terminal:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch kilted-devel https://github.com/dodokev/sensor_based_control.git
cd ~/ros2_ws
vcs import --recursive src < src/sensor_based_control/dependencies.repos
```

Initialize rosdep once on a new machine, then install the dependencies declared by all imported packages:

```bash
sudo rosdep init 2>/dev/null || true
rosdep update
source /opt/ros/kilted/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro kilted -r -y
```

The `vcs import` command above is also what `install_dependencies.sh` runs. If you prefer the helper script, run it after cloning; it imports the same repositories and invokes rosdep:

```bash
cd ~/ros2_ws/src/sensor_based_control
./install_dependencies.sh ~/ros2_ws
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
