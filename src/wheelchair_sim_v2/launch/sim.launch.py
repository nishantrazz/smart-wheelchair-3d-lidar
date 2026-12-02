import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('wheelchair_sim_v2')
    gazebo_pkg = get_package_share_directory('gazebo_ros')
    sim = {'use_sim_time': True}

    xacro_file = os.path.join(pkg, 'urdf', 'wheelchair_v2.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'),
                          'gui': LaunchConfiguration('gui'),
                          'verbose': 'false'}.items())

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'wheelchair_v2',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.01', '-Y', LaunchConfiguration('yaw')])

    # IMU + wheel odometry -> /odom and TF odom->base_footprint
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'ekf.yaml'), sim],
        remappings=[('odometry/filtered', '/odom')])

    # 3D point cloud -> 2D slice (/scan) for AMCL, SLAM and the safety node.
    # Heights are relative to lidar_link (1.15 m above ground): -1.0 .. 0.0 = 0.15 .. 1.15 m.
    cloud_to_scan = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='cloud_to_scan', output='screen',
        remappings=[('cloud_in', '/lidar/points'), ('scan', '/scan')],
        parameters=[{
            'use_sim_time': True,
            'min_height': -1.0, 'max_height': 0.0,
            'angle_min': -3.14159, 'angle_max': 3.14159,
            'angle_increment': 0.0174533,
            'scan_time': 0.1, 'range_min': 0.3, 'range_max': 12.0,
            'use_inf': True, 'transform_tolerance': 0.2}])

    obstacle_detection = Node(
        package='wheelchair_sim_v2', executable='obstacle_detection.py',
        name='obstacle_detection', parameters=[sim], output='screen')
    safety_controller = Node(
        package='wheelchair_sim_v2', executable='safety_controller.py',
        name='safety_controller', parameters=[sim], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'hospital_v2.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='-10.0'),
        DeclareLaunchArgument('y', default_value='-5.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gazebo, state_publisher,
        TimerAction(period=3.0, actions=[spawn]),
        ekf, cloud_to_scan, obstacle_detection, safety_controller,
    ])
