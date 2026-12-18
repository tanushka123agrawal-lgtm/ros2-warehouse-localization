from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='biased'),
        DeclareLaunchArgument('seed', default_value='7'),
        DeclareLaunchArgument('auto_drive', default_value='true'),
        Node(package='warehouse_localization', executable='localizer', output='screen'),
        Node(package='warehouse_localization', executable='simulator', output='screen',
             parameters=[{'profile':ParameterValue(LaunchConfiguration('profile'),value_type=str),
                          'seed':ParameterValue(LaunchConfiguration('seed'),value_type=int),
                          'auto_drive':ParameterValue(LaunchConfiguration('auto_drive'),value_type=bool)}]),
    ])
