from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share = get_package_share_directory('drone_sim')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value=share + '/scenes/arena.xml'),
        DeclareLaunchArgument('config', default_value=share + '/config/sim.yaml'),
        DeclareLaunchArgument('sensors', default_value=share + '/config/sensors_front_stereo.yaml'),
        DeclareLaunchArgument('joy', default_value='true'),
        DeclareLaunchArgument('joy_device', default_value='0'),
        Node(package='drone_sim', executable='drone_sim', name='drone_sim',
             arguments=[LaunchConfiguration('scene')],
             parameters=[LaunchConfiguration('config'), LaunchConfiguration('sensors')], output='screen'),
        Node(package='joy', executable='joy_node', name='joy_node',
             parameters=[{'device_id': ParameterValue(LaunchConfiguration('joy_device'), value_type=int),
                          'deadzone': 0.0, 'autorepeat_rate': 50.0}],
             condition=IfCondition(LaunchConfiguration('joy')), output='screen')
    ])
