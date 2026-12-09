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
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # RF2O 2D Laser Odometry Node
    node_rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom_rf2o',
            'init_pose_from_topic': '',
            'freq': 10.0,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # EKF Filter Node (robot_localization) fusing LiDAR odometry and IMU
    ekf_config_path = os.path.join(pkg_tp, 'config', 'ekf.yaml')
    node_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # Controller Node
    node_control = Node(
        package='TP_sensor_based_control',
        executable='controler',
        name='node_control',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_topic': '/odometry/filtered',
        }],
        output='screen',
    )

    # Static TF: connects 'odom' -> 'odom_rf2o' so RViz can resolve and display odom_rf2o
    node_tf_rf2o = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_odom_rf2o',
        arguments=['--frame-id', 'odom', '--child-frame-id', 'odom_rf2o'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # RViz2 Node
    rviz_config_file = os.path.join(pkg_tp, 'rviz', 'config.rviz')
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    ld = LaunchDescription()
    ld.add_action(node_rf2o)
    ld.add_action(node_ekf)
    ld.add_action(node_control)
    #ld.add_action(node_rviz)
    ld.add_action(node_tf_rf2o)

    return ld
