import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Fallback to 'burger' if TURTLEBOT3_MODEL is not set in the environment
    os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')

    pkg_tp = get_package_share_directory('TP_sensor_based_control')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    # Path to custom SDF world
    world = os.path.join(pkg_tp, 'worlds', 'custom_world.sdf')

    # Gazebo Sim (Server + GUI combined)
    # Combining them ensures that closing the GUI window cleanly shuts down the server as well.
    gz_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r -v2 ', world], 'on_exit_shutdown': 'true'}.items()
    )

    # Robot State Publisher
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # Spawn TurtleBot3
    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo, 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()
    )

    # Add TB3 model paths to Gazebo Sim resource path
    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(tb3_gazebo, 'models')
    )

    # Static TF: connects 'imu_link' -> 'burger/imu_link/tb3_imu' so EKF can transform Gazebo IMU
    node_tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_imu',
        arguments=['--frame-id', 'imu_link', '--child-frame-id', 'burger/imu_link/tb3_imu'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # Dynamic Wind Generator Node
    node_wind = Node(
        package='TP_sensor_based_control',
        executable='wind_generator',
        name='node_wind',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('use_rviz', default_value='true', description='Whether to start RViz'))
    ld.add_action(DeclareLaunchArgument('x_pose', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('y_pose', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'))
    ld.add_action(set_env_vars_resources)
    ld.add_action(gz_sim_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(spawn_turtlebot_cmd)
    ld.add_action(node_tf_imu)
    # ld.add_action(node_wind)

    return ld
