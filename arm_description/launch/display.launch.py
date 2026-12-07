"""Show the arm in RViz with joint_state_publisher_gui sliders (no simulation)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('arm_description')

    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')

    # xacro is expanded at launch time; the resulting URDF string becomes the
    # robot_description parameter of robot_state_publisher.
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg_share, 'urdf', 'arm.urdf.xacro'])]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Use joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz'),

        # Publishes TF for every link from /joint_states + the URDF.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),

        # Publishes /joint_states from GUI sliders (or zeros without GUI).
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=UnlessCondition(gui),
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([pkg_share, 'rviz', 'display.rviz'])],
            condition=IfCondition(use_rviz),
        ),
    ])
