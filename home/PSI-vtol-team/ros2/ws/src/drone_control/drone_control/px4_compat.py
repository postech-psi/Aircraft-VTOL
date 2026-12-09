"""Helpers for fields that differ between px4_msgs versions."""


def airspeed_sensor_valid(msg) -> bool:
    """True when AirspeedValidated comes from a real airspeed sensor.

    PX4 v1.17 (AirspeedValidated v1) replaced airspeed_sensor_measurement_valid and
    selected_airspeed_index with airspeed_source (1..3 = sensor, 0 = groundspeed minus
    wind, 4 = synthetic, -1 = disabled). Older messages keep the old fields.
    """
    if hasattr(msg, 'airspeed_source'):
        return 1 <= int(msg.airspeed_source) <= 3
    return bool(msg.airspeed_sensor_measurement_valid) and int(msg.selected_airspeed_index) > 0
