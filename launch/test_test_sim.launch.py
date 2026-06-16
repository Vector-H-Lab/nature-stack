import json
import math
import os
from pathlib import Path

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


MAVS_ROOT = Path("/workspaces/mavs")
SIM_FILE = MAVS_ROOT / "data/sims/test_test_sim_two.json"


def _mavs_path(windows_path):
    path = Path(windows_path.replace("\\", "/"))
    return MAVS_ROOT / Path(*path.parts[3:])


def _float_array(values):
    return [float(value) for value in values]


def _load_test_sim():
    with SIM_FILE.open(encoding="utf-8") as sim_stream:
        sim = json.load(sim_stream)

    path_file = _mavs_path(sim["Driver"]["Input File"])
    with path_file.open(encoding="utf-8") as path_stream:
        waypoints = json.load(path_stream)["Waypoints"]

    vehicle = sim["Vehicle"]
    scene = sim["Scene"]
    environment = sim["Environment"]
    orientation = vehicle["Initial Orientation"]
    lidar = next(sensor for sensor in sim["Sensors"] if sensor["Type"] == "lidar")
    camera = next(sensor for sensor in sim["Sensors"] if sensor["Type"] == "camera")

    return {
        "scene_file": str(_mavs_path(scene["Input File"])),
        "vehicle_file": str(_mavs_path(vehicle["Input File"])),
        "initial_x": vehicle["Initial Position"][0],
        "initial_y": vehicle["Initial Position"][1],
        "initial_heading": 2.0 * math.atan2(orientation[3], orientation[0]),
        "waypoints_x": str([point[0] for point in waypoints]),
        "waypoints_y": str([point[1] for point in waypoints]),
        "lidar": lidar,
        "camera": camera,
        "environment": {
            "year": environment["Year"],
            "month": environment["Month"],
            "date": environment["Day"],
            "hour": environment["Hour"],
            "minute": environment["Minute"],
            "second": environment["Second"],
            "time_zone": scene["Time Zone"],
        },
    }


def generate_launch_description():
    scenario = _load_test_sim()
    lidar = scenario["lidar"]
    camera = scenario["camera"]
    nature_dir = get_package_share_directory("nature")

    with open(os.path.join(nature_dir, "config", "example_bot.urdf"), encoding="utf-8") as urdf:
        robot_description = urdf.read()

    planning_and_control = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nature_dir, "launch", "base.launch.py")
        ),
        launch_arguments={
            "robot_description": robot_description,
            "waypoints_file": os.path.join(nature_dir, "config", "no_waypoints.yaml"),
            "waypoints_x": scenario["waypoints_x"],
            "waypoints_y": scenario["waypoints_y"],
            "is_empty_waypoints": "False",
            "display_type": "none",
            "goal_dist": "2.0",
            "path_look_ahead": "20.0",
            "time_to_max_brake": "1.0",
            "use_global_fallback": "True",
            "vehicle_speed": "2.0",
            "vehicle_max_steer_angle_degrees": "17.5",
            "enable_local_planner": LaunchConfiguration("enable_local_planner"),
            "enable_control_node": LaunchConfiguration("enable_control_node"),
        }.items(),
    )

    mavs_vehicle = launch_ros.actions.Node(
        package="mavs-ros2",
        namespace="mavs",
        executable="mavs_vehicle_node",
        name="mavs_vehicle_node",
        parameters=[{
            "scene_file": scenario["scene_file"],
            "rp3d_vehicle_file": scenario["vehicle_file"],
            "use_full_file_path": True,
            "Initial_X_Position": scenario["initial_x"],
            "Initial_Y_Position": scenario["initial_y"],
            "Initial_Heading": scenario["initial_heading"],
            "dt": 0.01,
            "headless": True,
            "debug_camera": False,
            "use_human_driver": False,
        }],
        remappings=[
            ("/mavs/cmd_vel", "/nature/cmd_vel"),
            ("/mavs/odometry_true", "/nature/odometry"),
        ],
        output="screen",
    )

    mavs_lidar = launch_ros.actions.Node(
        package="mavs-ros2",
        namespace="mavs",
        executable="mavs_lidar_node",
        name="mavs_lidar_node",
        parameters=[{
            "scene_file": scenario["scene_file"],
            "use_full_file_path": True,
            "offset": _float_array(lidar["Offset"]),
            "orientation": _float_array(lidar["Orientation"]),
            "display": False,
            "update_rate_hz": float(lidar["Repitition Rate (Hz)"]),
            "vehicle_files": [scenario["vehicle_file"]],
            "lidar_type": lidar["Model"],
            "register_points": True,
            "lidar_frame": "odom",
            "env_params": scenario["environment"],
        }],
        remappings=[
            ("/mavs/lidar", "/nature/points"),
            ("/mavs/odometry_true", "/nature/odometry"),
        ],
        output="screen",
    )

    mavs_camera = launch_ros.actions.Node(
        package="mavs-ros2",
        namespace="mavs",
        executable="mavs_camera_node",
        name="mavs_camera_node",
        parameters=[{
            "scene_file": scenario["scene_file"],
            "use_full_file_path": True,
            "camera_type": "rgb",
            "offset": _float_array(camera["Offset"]),
            "orientation": _float_array(camera["Orientation"]),
            "display": False,
            "update_rate_hz": float(camera["Repitition Rate (Hz)"]),
            "vehicle_files": [scenario["vehicle_file"]],
            "env_params": scenario["environment"],
        }],
        remappings=[
            ("/mavs/camera", "/nature/camera"),
            ("/mavs/odometry_true", "/nature/odometry"),
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("enable_local_planner", default_value="True"),
        DeclareLaunchArgument("enable_control_node", default_value="True"),
        mavs_vehicle,
        mavs_lidar,
        mavs_camera,
        planning_and_control,
    ])
