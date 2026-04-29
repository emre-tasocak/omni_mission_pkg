"""
Gazebo Harmonic Simülasyon Launch Dosyası — omni_mission_pkg

Gazebo köprüleri (omni_robot_pkg dünyası + URDF kullanılır):
  /cmd_vel         ROS → Gazebo VelocityControl
  /odom            Gazebo OdometryPublisher → ROS
  /scan            Gazebo gpu_lidar → ROS

Görev düğümleri (omni_mission_pkg):
  lidar_analyzer   — en yakın / en uzak nokta
  quintic_planner  — 5. derece polinom yol planlama + dinamik engel kaçınma
  mission_manager  — otomatik başlayan durum makinesi

Başlatma:
  ros2 launch omni_mission_pkg simulation.launch.py
  ros2 launch omni_mission_pkg simulation.launch.py gui:=false rviz:=false
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    hw_pkg   = get_package_share_directory('omni_robot_pkg')
    mis_pkg  = get_package_share_directory('omni_mission_pkg')
    gz_pkg   = get_package_share_directory('ros_gz_sim')

    mis_params = os.path.join(mis_pkg, 'config', 'params.yaml')
    urdf_file  = os.path.join(hw_pkg,  'urdf',   'omni_robot.urdf.xacro')
    world_file = os.path.join(hw_pkg,  'worlds', 'robot_world.world')
    rviz_cfg   = os.path.join(hw_pkg,  'rviz',   'omni_robot.rviz')

    gui_arg  = DeclareLaunchArgument('gui',  default_value='true')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    gui  = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    # ================================================================
    # t = 0s — Gazebo + RSP + RViz
    # ================================================================

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -v 2 {world_file}',
            'on_exit_shutdown': 'True',
        }.items(),
        condition=IfCondition(gui),
    )

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -v 2 -s {world_file}',
            'on_exit_shutdown': 'True',
        }.items(),
        condition=UnlessCondition(gui),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(rviz),
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # ================================================================
    # t = 5s — Robot spawn + Gazebo köprüsü
    # ================================================================

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_omni_robot',
        arguments=[
            '-name',  'omni_robot',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.15',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/model/omni_robot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/omni_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/omni_robot/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/lidar_gz@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        remappings=[
            ('/model/omni_robot/cmd_vel',     '/cmd_vel'),
            ('/model/omni_robot/odometry',     '/odom'),
            ('/model/omni_robot/joint_states', '/joint_states'),
            ('/lidar_gz',                      '/scan'),
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    delayed_spawn = TimerAction(period=5.0, actions=[spawn_robot, bridge])

    # ================================================================
    # t = 9s — /odom TF yayıncısı (Gazebo TF yayınlamaz)
    # ================================================================

    sim_odom_tf = Node(
        package='omni_robot_pkg',
        executable='sim_odom_tf',
        name='sim_odom_tf',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    delayed_tf = TimerAction(period=9.0, actions=[sim_odom_tf])

    # ================================================================
    # t = 10s — Görev düğümleri
    # ================================================================

    lidar_analyzer = Node(
        package='omni_mission_pkg',
        executable='lidar_analyzer',
        name='lidar_analyzer',
        parameters=[mis_params, {'use_sim_time': True}],
        output='screen',
    )

    quintic_planner = Node(
        package='omni_mission_pkg',
        executable='quintic_planner',
        name='quintic_planner',
        parameters=[mis_params, {'use_sim_time': True}],
        output='screen',
    )

    mission_manager = Node(
        package='omni_mission_pkg',
        executable='mission_manager',
        name='mission_manager',
        parameters=[mis_params, {'use_sim_time': True}],
        output='screen',
    )

    delayed_mission = TimerAction(period=10.0, actions=[
        lidar_analyzer,
        quintic_planner,
        mission_manager,
    ])

    return LaunchDescription([
        gui_arg,
        rviz_arg,
        gz_sim_gui,
        gz_sim_headless,
        robot_state_publisher,
        rviz_node,
        delayed_spawn,
        delayed_tf,
        delayed_mission,
    ])
