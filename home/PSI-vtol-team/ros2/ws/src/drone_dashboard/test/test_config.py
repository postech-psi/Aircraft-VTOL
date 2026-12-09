from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_dashboard_config_is_valid_yaml_and_contains_native_commands():
    config = yaml.safe_load((PACKAGE_ROOT / "config" / "dashboard.yaml").read_text(encoding="utf-8"))

    commands = config["process_commands"]
    assert "docker" not in commands["simulation_stack"]["command"]
    assert "simulation_mission.launch.py" in commands["integrated_simulation"]["command"]
    assert "{data: START}" in commands["mission_start"]["command"]
