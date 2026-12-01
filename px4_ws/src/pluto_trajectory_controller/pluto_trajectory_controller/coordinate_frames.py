"""ENU-to-NED attitude and thrust conversions for PX4."""

import math
from typing import Tuple

Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


def enu_to_ned(vector: Vector3) -> Vector3:
    """Convert an ENU vector to PX4's NED axis convention."""
    east, north, up = vector
    return north, east, -up


def acceleration_enu_to_px4_attitude(
    acceleration_enu: Vector3,
    yaw_ned: float,
    gravity: float = 9.81,
) -> Tuple[Quaternion, float]:
    """Return PX4 body-to-NED quaternion and thrust ratio for desired ENU acceleration."""
    if not all(math.isfinite(value) for value in acceleration_enu):
        raise ValueError("acceleration must contain finite values")
    if not math.isfinite(yaw_ned) or not math.isfinite(gravity) or gravity <= 0.0:
        raise ValueError("yaw must be finite and gravity must be positive")

    acceleration_ned = enu_to_ned(acceleration_enu)
    force_ned = (
        acceleration_ned[0],
        acceleration_ned[1],
        acceleration_ned[2] - gravity,
    )
    thrust_ratio = math.sqrt(sum(value * value for value in force_ned)) / gravity
    if thrust_ratio <= 1e-9:
        raise ValueError("desired acceleration produces no thrust")

    body_z = tuple(-value / (thrust_ratio * gravity) for value in force_ned)
    heading_x = (math.cos(yaw_ned), math.sin(yaw_ned), 0.0)
    body_y_raw = (
        body_z[1] * heading_x[2] - body_z[2] * heading_x[1],
        body_z[2] * heading_x[0] - body_z[0] * heading_x[2],
        body_z[0] * heading_x[1] - body_z[1] * heading_x[0],
    )
    body_y_norm = math.sqrt(sum(value * value for value in body_y_raw))
    if body_y_norm <= 1e-9:
        raise ValueError("desired attitude is singular")
    body_y = tuple(value / body_y_norm for value in body_y_raw)
    body_x = (
        body_y[1] * body_z[2] - body_y[2] * body_z[1],
        body_y[2] * body_z[0] - body_y[0] * body_z[2],
        body_y[0] * body_z[1] - body_y[1] * body_z[0],
    )

    rotation = (
        (body_x[0], body_y[0], body_z[0]),
        (body_x[1], body_y[1], body_z[1]),
        (body_x[2], body_y[2], body_z[2]),
    )
    trace = rotation[0][0] + rotation[1][1] + rotation[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = (
            0.25 * scale,
            (rotation[2][1] - rotation[1][2]) / scale,
            (rotation[0][2] - rotation[2][0]) / scale,
            (rotation[1][0] - rotation[0][1]) / scale,
        )
    elif rotation[0][0] > rotation[1][1] and rotation[0][0] > rotation[2][2]:
        scale = math.sqrt(1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        quaternion = (
            (rotation[2][1] - rotation[1][2]) / scale,
            0.25 * scale,
            (rotation[0][1] + rotation[1][0]) / scale,
            (rotation[0][2] + rotation[2][0]) / scale,
        )
    elif rotation[1][1] > rotation[2][2]:
        scale = math.sqrt(1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        quaternion = (
            (rotation[0][2] - rotation[2][0]) / scale,
            (rotation[0][1] + rotation[1][0]) / scale,
            0.25 * scale,
            (rotation[1][2] + rotation[2][1]) / scale,
        )
    else:
        scale = math.sqrt(1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
        quaternion = (
            (rotation[1][0] - rotation[0][1]) / scale,
            (rotation[0][2] + rotation[2][0]) / scale,
            (rotation[1][2] + rotation[2][1]) / scale,
            0.25 * scale,
        )
    return quaternion, thrust_ratio
