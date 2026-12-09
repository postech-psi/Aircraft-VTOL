from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

try:
    import yaml
except ImportError:  # pragma: no cover - PyYAML is expected in ROS2 usage.
    yaml = None


def package_root() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("drone_dashboard"))
    except (ImportError, LookupError):
        pass
    return Path(__file__).resolve().parents[1]


def resolve_package_path(path_text: str | None, base: Path | None = None) -> Path | None:
    if not path_text:
        return None

    path = Path(path_text).expanduser()
    if path.is_absolute():
        return path

    root = base or package_root()
    return (root / path).resolve()


def load_yaml(path: str | Path | None, default: Dict[str, Any] | None = None) -> Dict[str, Any]:
    if default is None:
        default = {}
    if path is None:
        return dict(default)

    config_path = Path(path)
    if not config_path.exists():
        return dict(default)

    if yaml is None:
        raise RuntimeError("PyYAML is required to load dashboard configuration files.")

    with config_path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Expected a YAML mapping in {config_path}")
    return data


def load_default_configs(
    vehicle_config: str | Path | None = None,
    dashboard_config: str | Path | None = None,
    warnings_config: str | Path | None = None,
) -> tuple[Dict[str, Any], Dict[str, Any], Dict[str, Any]]:
    root = package_root()
    vehicle_path = Path(vehicle_config) if vehicle_config else root / "config" / "vehicle.yaml"
    dashboard_path = Path(dashboard_config) if dashboard_config else root / "config" / "dashboard.yaml"
    warnings_path = Path(warnings_config) if warnings_config else root / "config" / "warnings.yaml"
    return load_yaml(vehicle_path), load_yaml(dashboard_path), load_yaml(warnings_path)
