import pytest

from pluto_trajectory_controller.vehicle_topics import (
    drone_id_from_vehicle_name,
    px4_topic_prefix,
    resolve_target_system,
)


@pytest.mark.parametrize("drone_id", range(4))
def test_camera_world_vehicle_maps_to_its_px4_namespace_and_system_id(drone_id):
    vehicle_name = f"x500_{drone_id}"

    assert drone_id_from_vehicle_name(vehicle_name) == drone_id
    assert px4_topic_prefix(vehicle_name) == f"/drone_{drone_id}/fmu"
    assert resolve_target_system(vehicle_name, 0) == drone_id + 1


def test_explicit_px4_namespace_and_system_id_override_derived_values():
    assert px4_topic_prefix("x500_2", "/custom/px4") == "/custom/px4/fmu"
    assert resolve_target_system("x500_2", 42) == 42


def test_non_camera_world_vehicle_keeps_unqualified_px4_topic_prefix():
    assert drone_id_from_vehicle_name("vehicle_alpha") is None
    assert px4_topic_prefix("vehicle_alpha") == "/fmu"
    assert resolve_target_system("vehicle_alpha", 0) == 1


def test_target_system_rejects_ids_outside_mavlink_range():
    with pytest.raises(ValueError, match="target_system"):
        resolve_target_system("x500_0", 256)
