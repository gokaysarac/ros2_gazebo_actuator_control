"""Start Gazebo Harmonic, spawn the arm and activate its ros2_control controllers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('arm_description')
    gazebo_share = FindPackageShare('arm_gazebo')
    control_share = FindPackageShare('arm_control')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('rviz')
    controller = LaunchConfiguration('controller')
    actuator_model = LaunchConfiguration('actuator_model')
    control_location = LaunchConfiguration('control_location')
    mcu_port = LaunchConfiguration('mcu_port')
    initial_shoulder = LaunchConfiguration('initial_shoulder')
    initial_elbow = LaunchConfiguration('initial_elbow')

    controllers_file = PathJoinSubstitution([control_share, 'config', 'controllers.yaml'])
    world_file = PathJoinSubstitution([gazebo_share, 'worlds', 'arm_empty.sdf'])

    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([description_share, 'urdf', 'arm.urdf.xacro']),
            ' sim_gazebo:=true',
            ' controllers_file:=', controllers_file,
            ' initial_shoulder:=', initial_shoulder,
            ' initial_elbow:=', initial_elbow,
        ]),
        value_type=str,
    )

    # With GUI: `gz sim -r` (Ruby wrapper starting server + GUI; -r = run immediately).
    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r -v 2 ', world_file],
                          'on_exit_shutdown': 'true'}.items(),
        condition=UnlessCondition(headless),
    )
    # Headless: the server runs inside the `gzserver` ROS node (started unpaused). Unlike the
    # Ruby wrapper it is the launched process itself, so stopping the launch really stops
    # Gazebo and no orphaned server keeps publishing /clock (matters for tests and scripts).
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch',
                                  'gz_server.launch.py'])),
        launch_arguments={'world_sdf_file': world_file, 'verbosity_level': '2'}.items(),
        condition=IfCondition(headless),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # Creates the model in Gazebo from the /robot_description topic.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'humanoid_arm'],
        output='screen',
    )

    # Gazebo sim time -> /clock, so all nodes use the simulation clock.
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': PathJoinSubstitution([gazebo_share, 'config',
                                                          'gz_bridge.yaml'])}],
        output='screen',
    )

    # Spawners ask the controller_manager (inside Gazebo) to load and activate controllers.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )
    # actuator_model, control_location and mcu.port are passed as parameter overrides to
    # the controller node (ignored by controllers that do not use them).
    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        # '=' form, because a value starting with '-' would be parsed as a new option;
        # one --controller-ros-args per parameter.
        arguments=[controller,
                   ['--controller-ros-args=-p actuator_model:=', actuator_model],
                   ['--controller-ros-args=-p control_location:=', control_location],
                   ['--controller-ros-args=-p mcu.port:=', mcu_port]],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([description_share, 'rviz', 'display.rviz'])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only, without GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument('controller', default_value='arm_pid_controller',
                              description='Controller to activate besides the broadcaster'),
        DeclareLaunchArgument('actuator_model', default_value='ideal',
                              description='ideal | dc_gearmotor | series_elastic | '
                                          'pneumatic_muscle'),
        DeclareLaunchArgument('control_location', default_value='pc',
                              description='pc | mcu (control law on the OpenRB-150, '
                                          'processor-in-the-loop)'),
        DeclareLaunchArgument('mcu_port', default_value='/dev/ttyACM0',
                              description='Serial port of the MCU (control_location:=mcu)'),
        DeclareLaunchArgument('initial_shoulder', default_value='0.0',
                              description='Initial shoulder angle [rad]'),
        DeclareLaunchArgument('initial_elbow', default_value='0.0',
                              description='Initial elbow angle [rad]'),
        gazebo_gui,
        gazebo_headless,
        robot_state_publisher,
        clock_bridge,
        spawn,
        joint_state_broadcaster_spawner,
        controller_spawner,
        rviz,
    ])
