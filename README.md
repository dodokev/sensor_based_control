# Robust Mobile Robot With Slip Disturbances

ROS 2 Kilted workspace packages and setup instructions for Ubuntu 24.04 (Noble).

> This branch (`kilted-devel`) targets Kilted. The repository's `main` branch remains the Humble setup.

## Install system and ROS dependencies

Install ROS 2 Kilted using the [official Ubuntu deb-package instructions](https://docs.ros.org/en/kilted/Installation/Ubuntu-Install-Debs.html), then clone this repository into your workspace and run the dependency installer. It imports the repositories in `dependencies.repos` first, then runs `rosdep` over **all** package manifests in the workspace. This installs dependencies declared by those upstream packages as well as this project.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch kilted-devel https://github.com/dodokev/sensor_based_control.git
cd sensor_based_control
./install_dependencies.sh ~/ros2_ws
```

The script installs the workspace tools (`colcon`, `rosdep`, and `vcstool`), initializes and updates rosdep, imports `dependencies.repos`, then installs build, build-export, execution, and test dependencies from every package under `src`. Re-run it whenever the repositories or their package manifests change.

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
