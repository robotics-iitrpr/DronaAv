import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_sim(context, package_share):
    use_nvidia_gpu = (
        LaunchConfiguration("use_nvidia_gpu").perform(context).lower() == "true"
    )
    px4_dir = (
        Path(LaunchConfiguration("px4_dir").perform(context))
        .expanduser()
        .resolve()
    )
    if not (px4_dir / "Makefile").is_file():
        raise RuntimeError(
            f"PX4 checkout not found at {px4_dir}; expected PX4-Autopilot/."
        )

    px4_server_config = (
        px4_dir / "src" / "modules" / "simulation" / "gz_bridge" / "server.config"
    )
    if not px4_server_config.is_file():
        raise RuntimeError(
            f"PX4 Gazebo server config not found at {px4_server_config}."
        )

    px4_build_dir = px4_dir / "build" / "px4_sitl_default"
    px4_binary = px4_build_dir / "bin" / "px4"
    px4_etc = px4_build_dir / "etc"
    if not px4_binary.is_file() or not px4_etc.is_dir():
        raise RuntimeError(
            f"PX4 SITL build not found under {px4_build_dir}; build PX4 with "
            "`make px4_sitl_default` first."
        )

    gz_resource_paths = [
        package_share / "models",
        px4_dir / "Tools" / "simulation" / "gz" / "models",
        px4_dir / "Tools" / "simulation" / "gz" / "worlds",
    ]
    gz_resource_paths.extend(
        Path(path)
        for path in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep)
        if path
    )
    px4_plugin_dir = os.environ.get(
        "PX4_GZ_PLUGINS",
        str(
            px4_dir
            / "build"
            / "px4_sitl_default"
            / "src"
            / "modules"
            / "simulation"
            / "gz_plugins"
        ),
    )
    gz_plugin_paths = [Path(px4_plugin_dir)]
    gz_plugin_paths.extend(
        Path(path)
        for path in os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(
            os.pathsep
        )
        if path
    )
    gazebo_env = {
        "GZ_SIM_RESOURCE_PATH": os.pathsep.join(
            str(path) for path in gz_resource_paths
        ),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": os.pathsep.join(
            str(path) for path in gz_plugin_paths
        ),
        "GZ_SIM_SERVER_CONFIG_PATH": str(px4_server_config),
    }
    if use_nvidia_gpu:
        gazebo_env.update(
            {
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            }
        )

    actions = [
        ExecuteProcess(
            cmd=[
                "gz",
                "sim",
                "-r",
                str(package_share / "worlds" / "px4_camera_world_single.sdf"),
            ],
            additional_env=gazebo_env,
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="camera_bridge",
            arguments=[
                "/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
            output="screen",
        ),
    ]

    for drone_id in range(1):
        instance_dir = px4_build_dir / f"instance_{drone_id}"
        instance_dir.mkdir(parents=True, exist_ok=True)
        actions.append(
            ExecuteProcess(
                cmd=[
                    str(px4_binary),
                    "-i",
                    str(drone_id),
                    "-d",
                    str(px4_etc),
                ],
                cwd=str(instance_dir),
                additional_env={
                    "PX4_SYS_AUTOSTART": "4001",
                    "PX4_GZ_STANDALONE": "1",
                    "PX4_GZ_WORLD": "px4_camera_world",
                    "PX4_GZ_MODEL_NAME": f"x500_{drone_id}",
                    "PX4_UXRCE_DDS_NS": f"drone_{drone_id}",
                    "GZ_IP": "127.0.0.1",
                    "GZ_SIM_SERVER_CONFIG_PATH": str(px4_server_config),
                },
                name=f"px4_drone_{drone_id}",
                output="screen",
            )
        )

    actions.extend(
        [
            Node(
                package="px4_camera_world",
                executable="aruco_localizer.py",
                name="aruco_localizer",
                output="screen",
            ),
            Node(
                package="px4_camera_world",
                executable="camera_monitor.py",
                name="camera_monitor",
                output="screen",
            ),
        ]
    )

    return actions


def generate_launch_description():
    package_share = Path(get_package_share_directory("px4_camera_world"))
    default_px4_dir = os.environ.get("PX4_AUTOPILOT_DIR")
    if default_px4_dir is None:
        default_px4_dir = next(
            (
                str(parent / "PX4-Autopilot")
                for parent in package_share.parents
                if (parent / "PX4-Autopilot" / "Makefile").is_file()
            ),
            str(package_share.parents[4] / "PX4-Autopilot"),
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "px4_dir",
                default_value=default_px4_dir,
                description="Path to the PX4-Autopilot checkout.",
            ),
            DeclareLaunchArgument(
                "use_nvidia_gpu",
                default_value="true",
                choices=["true", "false"],
                description="Offload Gazebo rendering to the NVIDIA GPU.",
            ),
            OpaqueFunction(
                function=lambda context: _launch_sim(context, package_share)
            ),
        ]
    )
