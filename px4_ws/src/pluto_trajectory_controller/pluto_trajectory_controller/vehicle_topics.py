"""PX4 topic and system-ID mapping for the camera-world vehicle names."""

from typing import Optional


def drone_id_from_vehicle_name(vehicle_name: str) -> Optional[int]:
    """Return the numeric ID from names such as ``x500_2``."""
    name = vehicle_name.strip("/")
    prefix = "x500_"
    if not name.startswith(prefix):
        return None
    suffix = name[len(prefix):]
    return int(suffix) if suffix.isdecimal() else None


def px4_topic_prefix(vehicle_name: str, px4_namespace: str = "") -> str:
    """Build the PX4 ``fmu`` topic prefix for a camera-world vehicle."""
    namespace = px4_namespace.strip("/")
    if not namespace:
        drone_id = drone_id_from_vehicle_name(vehicle_name)
        if drone_id is not None:
            namespace = f"drone_{drone_id}"
    return f"/{namespace}/fmu" if namespace else "/fmu"


def resolve_target_system(vehicle_name: str, configured_system: int) -> int:
    """Use the configured PX4 system ID, or derive it from ``x500_<id>``."""
    system_id = configured_system
    if system_id == 0:
        drone_id = drone_id_from_vehicle_name(vehicle_name)
        system_id = drone_id + 1 if drone_id is not None else 1
    if not 1 <= system_id <= 255:
        raise ValueError("target_system must be 0 (auto) or between 1 and 255")
    return system_id
