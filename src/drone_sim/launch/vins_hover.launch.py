"""MuJoCo + the SAME real-aircraft PX4 hover manager; no XRCE agent."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = FindPackageShare('drone_sim')
    hover = FindPackageShare('px4_hover')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value=PathJoinSubstitution([sim, 'scenes', 'arena.xml'])),
        DeclareLaunchArgument('sim_config', default_value=PathJoinSubstitution([sim, 'config', 'hover_sim.yaml'])),
        DeclareLaunchArgument('vins_config_file', default_value=PathJoinSubstitution([
            FindPackageShare('vins_estimator'), 'config', 'euroc', 'euroc_config_sim.yaml'])),
        DeclareLaunchArgument('hover_config_file', default_value=PathJoinSubstitution([
            hover, 'config', 'px4_hover.yaml'])),
        DeclareLaunchArgument('hover_sim_overlay', default_value=PathJoinSubstitution([
            sim, 'config', 'hover_manager_sim.yaml'])),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('joy', default_value='true'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([sim, 'launch', 'sim.launch.py'])),
            launch_arguments={
                'scene': LaunchConfiguration('scene'),
                'config': LaunchConfiguration('sim_config'),
                'joy': LaunchConfiguration('joy')}.items()),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('vins_estimator'), 'launch', 'vins.launch.py'])), launch_arguments={
                'config_file': LaunchConfiguration('vins_config_file'), 'use_sim_time': 'true',
                'use_pose_graph': 'false', 'use_rviz': LaunchConfiguration('use_rviz')}.items()),
        Node(package='px4_hover', executable='px4_hover_node', name='px4_hover', output='screen',
             parameters=[LaunchConfiguration('hover_config_file'), LaunchConfiguration('hover_sim_overlay'),
                         {'use_sim_time': True}]),
    ])
