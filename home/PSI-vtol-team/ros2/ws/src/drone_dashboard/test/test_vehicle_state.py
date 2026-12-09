from drone_dashboard.telemetry.vehicle_state import VehicleState


def test_vehicle_state_round_trip_keeps_imu_fields():
    original = VehicleState(
        roll_deg=4.0,
        angular_velocity_x_deg_s=12.5,
        angular_velocity_y_deg_s=-3.5,
        angular_velocity_z_deg_s=8.25,
        linear_acceleration_x_m_s2=0.2,
        linear_acceleration_y_m_s2=-0.1,
        linear_acceleration_z_m_s2=-9.81,
    )

    restored = VehicleState.from_dict(original.to_dict())
    assert restored.angular_velocity_x_deg_s == 12.5
    assert restored.angular_velocity_y_deg_s == -3.5
    assert restored.angular_velocity_z_deg_s == 8.25
    assert restored.linear_acceleration_z_m_s2 == -9.81


def test_mission_progress_includes_stage_name():
    state = VehicleState(mission_state="GENERATOR_RETURN_ACTIVE", mission_current=3, mission_total=5)

    assert state.mission_progress_text == "3 / 5  GENERATOR_RETURN_ACTIVE"
