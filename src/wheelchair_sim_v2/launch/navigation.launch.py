import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('wheelchair_sim_v2')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    params_file = LaunchConfiguration('params_file')
    sim = {'use_sim_time': True}

    lifecycle_nodes = ['map_server', 'amcl', 'controller_server', 'planner_server',
                       'behavior_server', 'bt_navigator', 'velocity_smoother']

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'hospital_v2.yaml')),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[params_file, {'yaml_filename': LaunchConfiguration('map')}, sim]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params_file, sim]),
        # controller -> /cmd_vel_nav  (then velocity_smoother -> /cmd_vel_smoothed -> safety)
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen',
             parameters=[params_file, sim], remappings=[('cmd_vel', '/cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params_file, sim]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params_file, sim],
             remappings=[('cmd_vel', '/cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params_file, sim]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params_file, sim],
             remappings=[('cmd_vel', '/cmd_vel_nav'),
                         ('cmd_vel_smoothed', '/cmd_vel_smoothed')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': lifecycle_nodes, 'bond_timeout': 0.0}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(nav2_bringup, 'rviz', 'nav2_default_view.rviz')],
             parameters=[sim], output='screen'),
    ])
