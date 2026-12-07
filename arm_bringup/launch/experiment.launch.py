"""
Run one recorded experiment: simulation + rosbag2 recording + experiment runner.

  ros2 launch arm_bringup experiment.launch.py actuator_model:=series_elastic

The bag is written to <bag_dir>/<experiment>_<actuator_model>[_mcu] (must not exist yet).
With control_location:=mcu the control law runs on the OpenRB-150 (or virtual_mcu).
Everything shuts down when the experiment has finished.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

RECORDED_TOPICS = [
    '/arm_pid_controller/controller_state',
    '/arm_pid_controller/actuator_state',
    '/arm_pid_controller/reference',
    '/joint_states',
    '/experiment/event',
    '/arm_pid_controller/pil_state',   # only published with control_location:=mcu
]


def generate_launch_description():
    actuator_model = LaunchConfiguration('actuator_model')
    control_location = LaunchConfiguration('control_location')
    mcu_port = LaunchConfiguration('mcu_port')
    # Run name: <actuator_model> for PC control, <actuator_model>_mcu for the MCU.
    run_label = PythonExpression([
        "'", actuator_model, "' + ('_mcu' if '", control_location, "' == 'mcu' else '')"])
    experiment = LaunchConfiguration('experiment')
    bag_dir = LaunchConfiguration('bag_dir')
    headless = LaunchConfiguration('headless')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('arm_gazebo'), 'launch', 'sim.launch.py'])),
        launch_arguments={'headless': headless, 'actuator_model': actuator_model,
                          'control_location': control_location,
                          'mcu_port': mcu_port}.items(),
    )

    # --use-sim-time: message timestamps in the bag are simulation time, like the controller.
    recorder = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
             '-o', [bag_dir, '/', experiment, '_', run_label]] + RECORDED_TOPICS,
        output='screen',
    )

    runner = Node(
        package='arm_analysis',
        executable='experiment_runner',
        parameters=[{
            'experiment_file': PathJoinSubstitution(
                [FindPackageShare('arm_bringup'), 'config', 'experiments.yaml']),
            'experiment': experiment,
            'label': run_label,
        }],
        output='screen',
    )

    shutdown_when_done = RegisterEventHandler(OnProcessExit(
        target_action=runner,
        on_exit=[EmitEvent(event=Shutdown(reason='experiment finished'))],
    ))

    return LaunchDescription([
        DeclareLaunchArgument('actuator_model', default_value='ideal',
                              description='ideal | dc_gearmotor | series_elastic | '
                                          'pneumatic_muscle'),
        DeclareLaunchArgument('control_location', default_value='pc',
                              description='pc | mcu (processor-in-the-loop)'),
        DeclareLaunchArgument('mcu_port', default_value='/dev/ttyACM0',
                              description='Serial port of the MCU'),
        DeclareLaunchArgument('experiment', default_value='reach_and_payload',
                              description='Experiment name in '
                                          'arm_bringup/config/experiments.yaml'),
        DeclareLaunchArgument('bag_dir', default_value='bags',
                              description='Directory for recorded bags'),
        DeclareLaunchArgument('headless', default_value='true',
                              description='Run Gazebo without GUI'),
        sim,
        recorder,
        runner,
        shutdown_when_done,
    ])
