#!/usr/bin/env python3
#
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# TurtleBot3 Waffle Pi + OpenMANIPULATOR-X in Gazebo Sim (Harmonic), ROS 2 Jazzy.
#
#   ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py
#   ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py start_rviz:=true
#   ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py gui:=false
#   ros2 launch turtlebot3_manipulation_gazebo gazebo.launch.py \
#       world:=/opt/ros/jazzy/share/turtlebot3_gazebo/worlds/turtlebot3_world.world \
#       x_pose:=-2.0 y_pose:=-0.5

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import FindExecutable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_share = get_package_share_directory('turtlebot3_manipulation_gazebo')
    description_share = get_package_share_directory('turtlebot3_manipulation_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    declared_arguments = [
        DeclareLaunchArgument(
            'start_rviz', default_value='false',
            description='Whether execute rviz2'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Open the Gazebo window. Set false to run the server only.'),
        DeclareLaunchArgument(
            'prefix', default_value='""',
            description='Prefix of the joint and link names'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(gazebo_share, 'worlds', 'empty_world.sdf'),
            description='Full path of the Gazebo Sim world file'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Spawn x [m]'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Spawn y [m]'),
        DeclareLaunchArgument('z_pose', default_value='0.01', description='Spawn z [m]'),
        DeclareLaunchArgument('roll', default_value='0.0', description='Spawn roll [rad]'),
        DeclareLaunchArgument('pitch', default_value='0.0', description='Spawn pitch [rad]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw [rad]'),
    ]

    start_rviz = LaunchConfiguration('start_rviz')
    gui = LaunchConfiguration('gui')
    prefix = LaunchConfiguration('prefix')
    world = LaunchConfiguration('world')

    # Gazebo must find package://turtlebot3_manipulation_description/meshes/...
    # and, when a TurtleBot3 world is used, model://turtlebot3_world etc.
    resource_paths = [str(Path(description_share).parent.resolve())]
    try:
        resource_paths.append(
            os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models'))
    except PackageNotFoundError:
        pass
    set_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.pathsep.join(resource_paths))

    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -s -v2 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g -v2 '}.items(),
        condition=IfCondition(gui),
    )

    urdf_file = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([
            FindPackageShare('turtlebot3_manipulation_gazebo'),
            'urdf',
            'turtlebot3_manipulation.urdf.xacro',
        ]),
        ' ', 'prefix:=', prefix,
    ])
    robot_description = {
        'robot_description': ParameterValue(urdf_file, value_type=str)}

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': True}],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'turtlebot3_manipulation',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', LaunchConfiguration('z_pose'),
            '-R', LaunchConfiguration('roll'),
            '-P', LaunchConfiguration('pitch'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(gazebo_share, 'config', 'gazebo_bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                name,
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60',
            ],
            output='screen',
        )

    joint_state_broadcaster_spawner = spawner('joint_state_broadcaster')
    other_spawners = [
        spawner('diff_drive_controller'),
        spawner('imu_broadcaster'),
        spawner('arm_controller'),
        spawner('gripper_controller'),
    ]

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(
            get_package_share_directory('turtlebot3_manipulation_bringup'),
            'rviz', 'turtlebot3_manipulation.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(start_rviz),
    )

    # The controller manager lives inside Gazebo, so controllers are started
    # only after the robot has been spawned.
    start_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner]))
    start_other_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=other_spawners + [rviz_node]))

    return LaunchDescription(declared_arguments + [
        set_resource_path,
        gz_server,
        gz_client,
        bridge,
        robot_state_pub_node,
        spawn_robot,
        start_joint_state_broadcaster,
        start_other_controllers,
    ])
