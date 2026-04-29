"""
Gerçek Robot Launch Dosyası — omni_mission_pkg

Donanım düğümleri (omni_robot_pkg'dan):
  roboclaw_driver  — /dev/ttyAMA0, motor kontrol + enkoder
  lidar_node       — /dev/ttyUSB0, /scan yayını
  odometry_node    — wheel_ticks → /odom + TF

Görev düğümleri (omni_mission_pkg):
  lidar_analyzer   — en yakın / en uzak nokta
  quintic_planner  — 5. derece polinom yol planlama + dinamik engel kaçınma
  mission_manager  — otomatik başlayan durum makinesi

Başlatma:
  sudo chmod 666 /dev/ttyAMA0 /dev/ttyUSB0
  ros2 launch omni_mission_pkg real_robot.launch.py
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    hw_pkg   = get_package_share_directory('omni_robot_pkg')
    mis_pkg  = get_package_share_directory('omni_mission_pkg')

    hw_params  = os.path.join(hw_pkg,  'config', 'robot_params.yaml')
    mis_params = os.path.join(mis_pkg, 'config', 'params.yaml')
    urdf_file  = os.path.join(hw_pkg,  'urdf',   'omni_robot.urdf.xacro')
    rviz_cfg   = os.path.join(hw_pkg,  'rviz',   'omni_robot.rviz')

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='RViz açılsın mı?')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    # ================================================================
    # t = 0s — TF + donanım
    # ================================================================

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': False}],
        output='screen',
    )

    roboclaw_driver = Node(
        package='omni_robot_pkg',
        executable='roboclaw_driver',
        name='roboclaw_driver',
        parameters=[hw_params],
        output='screen',
    )

    lidar_node = Node(
        package='omni_robot_pkg',
        executable='lidar_node',
        name='lidar_node',
        parameters=[hw_params],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(rviz),
        arguments=['-d', rviz_cfg],
        output='screen',
    )

    # ================================================================
    # t = 3s — Odometri (RoboClaw bağlandıktan sonra enkoderleri oku)
    # ================================================================

    odometry_node = Node(
        package='omni_robot_pkg',
        executable='odometry_node',
        name='odometry_node',
        parameters=[hw_params],
        output='screen',
    )

    delayed_odom = TimerAction(period=3.0, actions=[odometry_node])

    # ================================================================
    # t = 5s — Görev düğümleri
    # ================================================================

    lidar_analyzer = Node(
        package='omni_mission_pkg',
        executable='lidar_analyzer',
        name='lidar_analyzer',
        parameters=[mis_params],
        output='screen',
    )

    quintic_planner = Node(
        package='omni_mission_pkg',
        executable='quintic_planner',
        name='quintic_planner',
        parameters=[mis_params],
        output='screen',
    )

    mission_manager = Node(
        package='omni_mission_pkg',
        executable='mission_manager',
        name='mission_manager',
        parameters=[mis_params],
        output='screen',
    )

    delayed_mission = TimerAction(period=5.0, actions=[
        lidar_analyzer,
        quintic_planner,
        mission_manager,
    ])

    return LaunchDescription([
        rviz_arg,
        robot_state_publisher,
        roboclaw_driver,
        lidar_node,
        rviz_node,
        delayed_odom,
        delayed_mission,
    ])
