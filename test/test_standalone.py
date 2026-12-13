"""Keep the package and dependency declarations independent of ROS."""

import ast
from pathlib import Path
import re
import tomllib


ROOT = Path(__file__).resolve().parents[1]


def test_source_and_dependencies_have_no_ros_requirements():
    prefixes = ("ament_", "colcon_", "ros_", "rosidl", "ros2")
    names = {"rclpy", "rospy", "rospkg", "rosbag", "cv_bridge", "tf2_ros"}

    def is_ros(name):
        name = name.lower().replace("-", "_")
        return name in names or name.startswith(prefixes) or name.endswith("_msgs")

    for path in (ROOT / "m4_planning_core").rglob("*.py"):
        source = ast.parse(path.read_text(encoding="utf-8"))
        for statement in ast.walk(source):
            if isinstance(statement, ast.Import):
                modules = [alias.name for alias in statement.names]
            elif isinstance(statement, ast.ImportFrom) and statement.level == 0:
                modules = [statement.module]
            else:
                continue
            assert not any(is_ros(module.split(".")[0]) for module in modules), path

    with (ROOT / "pyproject.toml").open("rb") as file:
        config = tomllib.load(file)
    dependencies = config["build-system"]["requires"] + config["project"]["dependencies"]
    for group in config["project"]["optional-dependencies"].values():
        dependencies.extend(group)
    dependencies.extend((ROOT / "requirements-lock.txt").read_text().splitlines())
    for dependency in dependencies:
        name = re.match(r"[\w.-]+", dependency).group()
        assert not is_ros(name), dependency
