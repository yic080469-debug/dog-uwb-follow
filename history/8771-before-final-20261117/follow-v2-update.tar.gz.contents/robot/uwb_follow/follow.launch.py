"""Humble launch; observation is the shipped default."""
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parent
    return LaunchDescription([
        ExecuteProcess(cmd=[sys.executable, "-m", "m20_follow.cloud_filter", "--ros-args",
                            "--params-file", str(root / "collision_monitor.yaml")], output="screen"),
        Node(package="nav2_collision_monitor", executable="collision_monitor",
             name="collision_monitor", namespace="uwb_follow",
             parameters=[str(root / "collision_monitor.yaml")], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager", namespace="uwb_follow",
             parameters=[{"autostart": True, "node_names": ["collision_monitor"]}],
             output="screen"),
        ExecuteProcess(cmd=[sys.executable, "-m", "m20_follow.ros_node",
            "--config", str(root / "config.json"), "--execution", str(root / "execution.json"),
            "--ports", str(root / "default_ports.json")], output="screen")
    ])
