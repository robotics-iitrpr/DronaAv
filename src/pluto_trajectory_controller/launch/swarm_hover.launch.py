import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from pluto_trajectory_controller.pid_config import resolve_output_dir


def _launch_setup(context, *args, **kwargs):
    ids_text = context.perform_substitution(LaunchConfiguration('drone_ids')).replace(' ', '')
    ids = [int(v) for v in ids_text.split(',') if v]
    if not ids or len(set(ids)) != len(ids):
        raise RuntimeError(f"drone_ids must be unique integers like '1,2,3', got '{ids_text}'")
    log_enabled = context.perform_substitution(LaunchConfiguration('logging')).lower() == 'true'

    actions = []

    # One trajectory controller per drone (each drone keeps its own PID state and tuning).
    for did in ids:
        actions.append(Node(
            package='pluto_trajectory_controller',
            executable='trajectory_controller',
            name=f'pluto_trajectory_controller_d{did}',
            output='screen',
            parameters=[{
                'drone_id': did,
                'max_vel_z': ParameterValue(LaunchConfiguration('max_vel_z'), value_type=float),
            }],
        ))

    # One planner node for the whole formation.
    actions.append(Node(
        package='pluto_trajectory_controller',
        executable='swarm_hover_planner',
        name='swarm_hover_planner',
        output='screen',
        # ParameterValue(..., value_type=str) stops "1" being read as the integer 1.
        parameters=[{
            'drone_ids': ParameterValue(','.join(str(i) for i in ids), value_type=str),
            'x_spacing': ParameterValue(LaunchConfiguration('x_spacing'), value_type=float),
            'anchor_mode': ParameterValue(LaunchConfiguration('anchor_mode'), value_type=str),
            'anchor_x': ParameterValue(LaunchConfiguration('anchor_x'), value_type=float),
            'anchor_y': ParameterValue(LaunchConfiguration('anchor_y'), value_type=float),
            'align_y': ParameterValue(LaunchConfiguration('align_y'), value_type=bool),
            'in_place': ParameterValue(LaunchConfiguration('in_place'), value_type=bool),
            'z_hover': ParameterValue(LaunchConfiguration('z_hover'), value_type=float),
            'z_step': ParameterValue(LaunchConfiguration('z_step'), value_type=float),
            't_lift': ParameterValue(LaunchConfiguration('t_lift'), value_type=float),
            'transit_speed_max': ParameterValue(LaunchConfiguration('transit_speed_max'), value_type=float),
            'max_vel_z': ParameterValue(LaunchConfiguration('max_vel_z'), value_type=float),
            'min_separation': ParameterValue(LaunchConfiguration('min_separation'), value_type=float),
            'enforce_separation': ParameterValue(LaunchConfiguration('enforce_separation'), value_type=bool),
            'wave_amp': ParameterValue(LaunchConfiguration('wave_amp'), value_type=float),
            'wave_period': ParameterValue(LaunchConfiguration('wave_period'), value_type=float),
            'wave_cycles': ParameterValue(LaunchConfiguration('wave_cycles'), value_type=int),
            'wave_phase_deg': ParameterValue(LaunchConfiguration('wave_phase_deg'), value_type=float),
        }],
    ))

    # One logger (and optionally one PID tuner window) per drone.
    if log_enabled:
        logger_launch = os.path.join(
            get_package_share_directory('pluto_trajectory_controller'), 'launch', 'test_logger.launch.py')
        for did in ids:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(logger_launch),
                launch_arguments={
                    'drone_id': str(did),
                    'log_dir': LaunchConfiguration('log_dir'),
                    'pid_gui': LaunchConfiguration('pid_gui'),
                }.items(),
            ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drone_ids', default_value='1,2',
                              description='Comma-separated drone IDs, in line order along +X (e.g. 1,2,3)'),
        DeclareLaunchArgument('x_spacing', default_value='0.5',
                              description='Distance between neighbouring drones along X, in metres'),
        DeclareLaunchArgument('z_hover', default_value='0.40', description='Hover height (m)'),
        DeclareLaunchArgument('z_step', default_value='0.0',
                              description='Extra hover height per drone index (m); 0 = same height'),
        DeclareLaunchArgument('t_lift', default_value='3.2', description='Climb time (s)'),
        DeclareLaunchArgument('anchor_mode', default_value='first_drone',
                              description="'first_drone' = first drone hovers where it stands, the rest "
                                          "line up beside it; 'fixed' = first slot at anchor_x"),
        DeclareLaunchArgument('anchor_x', default_value='0.0', description='fixed mode: X of the first slot (m)'),
        DeclareLaunchArgument('anchor_y', default_value='0.0', description='fixed mode + align_y: common Y (m)'),
        DeclareLaunchArgument('align_y', default_value='false',
                              description='true = move all drones onto one Y line; false = keep each own Y'),
        DeclareLaunchArgument('in_place', default_value='false',
                              description='true = each drone hovers and waves directly above its takeoff spot'),
        DeclareLaunchArgument('transit_speed_max', default_value='0.05',
                              description='Peak speed when sliding to the slot (m/s)'),
        DeclareLaunchArgument('max_vel_z', default_value='0.50',
                              description='Maximum vertical velocity limit (m/s) for controller and speed warnings'),
        DeclareLaunchArgument('min_separation', default_value='0.3',
                              description='Minimum allowed distance between any two drones (m)'),
        DeclareLaunchArgument('enforce_separation', default_value='true',
                              description='true = disarm everything if the plan would bring drones too close'),
        DeclareLaunchArgument('wave_amp', default_value='0.0',
                              description='Vertical sine-wave amplitude in metres (0 = plain hover)'),
        DeclareLaunchArgument('wave_period', default_value='4.0', description='Wave period in seconds'),
        DeclareLaunchArgument('wave_cycles', default_value='0',
                              description='Number of wave cycles (0 = keep going until disarm)'),
        DeclareLaunchArgument('wave_phase_deg', default_value='0.0',
                              description='Phase lag between neighbouring drones in degrees (0 = automatic 360/N)'),
        DeclareLaunchArgument('logging', default_value='true', description='Start one test_logger per drone'),
        DeclareLaunchArgument('log_dir', default_value=resolve_output_dir('logger_multidrone'),
                              description='Folder for the CSV logs (defaults to <workspace>/logger_multidrone)'),
        DeclareLaunchArgument('pid_gui', default_value='true',
                              description='Open one PID tuner window per drone'),
        OpaqueFunction(function=_launch_setup),
    ])