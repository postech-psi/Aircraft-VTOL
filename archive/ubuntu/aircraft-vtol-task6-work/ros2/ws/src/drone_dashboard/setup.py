from glob import glob
from pathlib import Path
from setuptools import find_packages, setup

package_name = "drone_dashboard"


def install_tree(source: str) -> list[tuple[str, list[str]]]:
    entries: list[tuple[str, list[str]]] = []
    root = Path(source)
    if not root.exists():
        return entries
    for directory in sorted(path for path in root.rglob("*") if path.is_dir()):
        files = sorted(str(path) for path in directory.iterdir() if path.is_file())
        if files:
            relative = directory.relative_to(root)
            entries.append((str(Path("share") / package_name / source / relative), files))
    root_files = sorted(str(path) for path in root.iterdir() if path.is_file())
    if root_files:
        entries.append((str(Path("share") / package_name / source), root_files))
    return entries

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/docs", glob("docs/*.docx")),
    ]
    + install_tree("models")
    + install_tree("assets")
    + install_tree("simulation")
    + install_tree("scripts"),
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="PSI VTOL Team",
    maintainer_email="user@example.com",
    description="ROS2/PX4 monitoring dashboard with digital twin, logging, replay, and launch helpers.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "drone_dashboard = drone_dashboard.main:main",
        ],
    },
)
