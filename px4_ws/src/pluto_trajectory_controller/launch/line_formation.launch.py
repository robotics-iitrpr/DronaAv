from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_swarm_nodes(context):
    num_drones = int(LaunchConfiguration("num_drones").perform(context))
    start_id = int(LaunchConfiguration("start_id").perform(context))
    if not 1 <= num_drones <= 50:
        raise RuntimeError("num_drones must be between 1 and 50")
    if start_id < 0:
        raise RuntimeError("start_id must not be negative")

    vehicle_names = [f"x500_{drone_id}" for drone_id in range(start_id, start_id + num_drones)]
    nodes = [
        Node(
            package="pluto_trajectory_controller",
            executable="trajectory_controller",
            name=f"px4_trajectory_controller_{vehicle_name}",
            output="screen",
            parameters=[
                {
                    "vehicle_name": vehicle_name,
                    "auto_arm": True,
                    "hover_thrust": LaunchConfiguration("hover_thrust"),
                }
            ],
        )
        for vehicle_name in vehicle_names
    ]
    nodes.append(
        Node(
            package="pluto_trajectory_controller",
            executable="line_formation_planner",
            name="line_formation_planner",
            output="screen",
            parameters=[
                {
                    "vehicle_names": vehicle_names,
                    "z_hover": LaunchConfiguration("z_hover"),
                    "spacing": LaunchConfiguration("spacing"),
                    "move_distance": LaunchConfiguration("move_distance"),
                    "wave_amp": LaunchConfiguration("wave_amp"),
                    "wave_period": LaunchConfiguration("wave_period"),
                    "wave_cycles": LaunchConfiguration("wave_cycles"),
                    "t_lift": LaunchConfiguration("t_lift"),
                    "t_assemble": LaunchConfiguration("t_assemble"),
                    "t_move": LaunchConfiguration("t_move"),
                    "arm_warmup_sec": LaunchConfiguration("arm_warmup_sec"),
                }
            ],
        )
    )
    return nodes


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("num_drones", default_value="4"),
        DeclareLaunchArgument("start_id", default_value="0"),
        DeclareLaunchArgument("hover_thrust", default_value="0.72"),
        DeclareLaunchArgument("z_hover", default_value="1.0"),
        DeclareLaunchArgument("spacing", default_value="1.0"),
        DeclareLaunchArgument(
            "move_distance",
            default_value="0.0",
            description="Line translation distance along +Y in meters",
        ),
        DeclareLaunchArgument("wave_amp", default_value="0.15"),
        DeclareLaunchArgument("wave_period", default_value="6.0"),
        DeclareLaunchArgument("wave_cycles", default_value="20"),
        DeclareLaunchArgument("t_lift", default_value="2.5"),
        DeclareLaunchArgument("t_assemble", default_value="4.0"),
        DeclareLaunchArgument("t_move", default_value="6.0"),
        DeclareLaunchArgument("arm_warmup_sec", default_value="0.5"),
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_swarm_nodes)])
