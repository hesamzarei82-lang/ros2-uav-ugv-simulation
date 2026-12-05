import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    bringup_dir = get_package_share_directory('uav_ugv_bringup')
    ugv_dir = get_package_share_directory('ugv_description')

    world = os.path.join(bringup_dir, 'worlds', 'sar_world.sdf')
    bridge_cfg = os.path.join(bringup_dir, 'config', 'bridge.yaml')
    urdf = xacro.process_file(os.path.join(ugv_dir, 'urdf', 'ugv.urdf.xacro')).toxml()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world}'}.items(),
    )

    ugv_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='ugv',
        parameters=[{'robot_description': urdf, 'frame_prefix': 'ugv/', 'use_sim_time': True}],
        output='screen',
    )

    spawn_ugv = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'ugv', '-topic', '/ugv/robot_description', '-x', '0.0', '-y', '0.0', '-z', '0.1'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg}],
        output='screen',
    )

    world_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'ugv/odom'],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([gz_sim, ugv_rsp, spawn_ugv, bridge, world_to_odom])
