import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_dir = get_package_share_directory('rover_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'warehouse.sdf')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'rover.urdf.xacro')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge.yaml')

    robot_desc = xacro.process_file(urdf_file).toxml()

    # 1. Headless Gazebo Harmonic server
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', world_file],
        output='screen'
    )

    # 2. Robot State Publisher (URDF -> /robot_description & /tf_static)
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    # 3. Spawn Rover in Warehouse (facing North toward the Fire Exit)
    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'inspection_rover',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.1', '-Y', '0.0'
        ],
        output='screen'
    )

    # 4. ROS 2 <-> Gazebo Bridge
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen'
    )

    return LaunchDescription([
        gz_sim,
        robot_state_pub,
        spawn_rover,
        gz_bridge
    ])
