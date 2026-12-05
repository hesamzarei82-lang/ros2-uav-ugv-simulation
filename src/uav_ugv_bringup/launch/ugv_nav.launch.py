import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    nav2_params = os.path.join(
        get_package_share_directory('uav_ugv_bringup'), 'config', 'nav2_params.yaml'
    )
    nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']

    return LaunchDescription([
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             namespace='ugv', output='screen', parameters=[nav2_params]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             namespace='ugv', output='screen', parameters=[nav2_params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             namespace='ugv', output='screen', parameters=[nav2_params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             namespace='ugv', output='screen', parameters=[nav2_params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace='ugv', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': nodes}]),
    ])
