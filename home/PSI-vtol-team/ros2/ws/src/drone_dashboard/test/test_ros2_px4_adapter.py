from drone_dashboard.adapters.ros2_px4 import Ros2Px4Adapter


class Message:
    def __init__(self, data: str):
        self.data = data


def test_topic_candidates_include_px4_version_aliases_without_duplicates():
    adapter = Ros2Px4Adapter(
        vehicle_config={},
        dashboard_config={
            "topics": {"vehicle_status": "/fmu/out/vehicle_status_v1"},
            "topic_aliases": {
                "vehicle_status": [
                    "/fmu/out/vehicle_status_v4",
                    "/fmu/out/vehicle_status_v1",
                ]
            },
        },
        warnings_config={},
    )

    assert adapter._topic_candidates("vehicle_status", "/fallback") == [
        "/fmu/out/vehicle_status_v1",
        "/fmu/out/vehicle_status_v4",
    ]


def test_mission_status_updates_progress_and_failsafe():
    adapter = Ros2Px4Adapter({}, {}, {})

    adapter._on_mission_status(Message("GENERATOR_RETURN_ACTIVE"))
    assert adapter.state.mission_current == 3
    assert adapter.state.mission_total == 5
    assert adapter.state.mission_state == "GENERATOR_RETURN_ACTIVE"

    adapter._on_mission_status(Message("FAILSAFE_HOLD"))
    assert adapter.state.failsafe_active is True
    assert "mission_failsafe" in adapter.state.failsafe_flags
