from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context, *args, **kwargs):
    algo = LaunchConfiguration('algo').perform(context)
    goal_x = float(LaunchConfiguration('goal_x').perform(context))
    goal_y = float(LaunchConfiguration('goal_y').perform(context))

    exe = 'bug1' if algo.lower() in ['bug1','bug_1','bug'] else 'tangent_bug'

    return [
        Node(
            package='tb3_reactive_nav_py',
            executable=exe,
            name=exe,
            output='screen',
            parameters=[{'goal_x': goal_x, 'goal_y': goal_y}]
        )
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('algo', default_value='bug1'),
        DeclareLaunchArgument('goal_x', default_value='2.0'),
        DeclareLaunchArgument('goal_y', default_value='1.0'),
        OpaqueFunction(function=launch_setup)
    ])
