"""Launch NATURE MPPI stack from a scene-builder sim config JSON.

Usage (inside container):
    ros2 launch nature scene_builder_nature.launch.py \
        sim_file:=/workspaces/mavs/data/sims/_preview_<name>_sim.json
"""
import json
import math
import os
from pathlib import Path

import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


MAVS_ROOT = Path("/workspaces/mavs")


def _to_linux(path_str: str) -> str:
    """Convert a Windows absolute path (…\\mavs_work\\mavs\\…) to /workspaces/mavs/…"""
    p = Path(path_str.replace("\\", "/"))
    parts = p.parts
    if parts and parts[0] == "/" and "workspaces" in str(p):
        return path_str
    for i, part in enumerate(parts):
        if part.lower() == "mavs" and i >= 1:
            return str(MAVS_ROOT / Path(*parts[i + 1:]))
    return str(MAVS_ROOT / Path(*parts[3:]))


def _float_array(values):
    return [float(v) for v in values]


def _topic_safe(name, fallback):
    cleaned = "".join(c if (c.isalnum() or c == "_") else "_" for c in str(name)).strip("_")
    return cleaned.lower() or fallback


def launch_setup(context, *args, **kwargs):
    sim_file = LaunchConfiguration("sim_file").perform(context)
    nature_dir = get_package_share_directory("nature")
    mppi_dir = get_package_share_directory("nature_nav2_mppi")

    with open(sim_file, encoding="utf-8") as f:
        sim = json.load(f)

    driver = sim.get("Driver", {})
    waypoints_path = Path(_to_linux(driver["Input File"]))
    try:
        with waypoints_path.open(encoding="utf-8") as f:
            waypoints = json.load(f).get("Waypoints", [])
    except Exception:
        waypoints = []

    vehicle_cfg = sim["Vehicle"]
    scene_cfg = sim["Scene"]
    environment = sim.get("Environment", {})

    scene_file = _to_linux(scene_cfg["Input File"])
    vehicle_file = _to_linux(vehicle_cfg["Input File"])
    initial_pos = vehicle_cfg.get("Initial Position", [0.0, 0.0, 0.0])
    initial_x = float(initial_pos[0])
    initial_y = float(initial_pos[1])
    orientation = vehicle_cfg.get("Initial Orientation", [1.0, 0.0, 0.0, 0.0])
    initial_heading = 2.0 * math.atan2(float(orientation[3]), float(orientation[0]))

    waypoints_x = str([float(p[0]) for p in waypoints])
    waypoints_y = str([float(p[1]) for p in waypoints])
    is_empty = "False" if len(waypoints) >= 2 else "True"

    env_params = {
        "year": int(environment.get("Year", 2025)),
        "month": int(environment.get("Month", 6)),
        "date": int(environment.get("Day", 1)),
        "hour": int(environment.get("Hour", 12)),
        "minute": int(environment.get("Minute", 0)),
        "second": int(environment.get("Second", 0)),
        "time_zone": int(scene_cfg.get("Time Zone", -6)),
    }

    lidar = next(
        (s for s in sim.get("Sensors", []) if str(s.get("Type", "")).lower() == "lidar"),
        {
            "Offset": [0.0, 0.0, 1.0],
            "Orientation": [1.0, 0.0, 0.0, 0.0],
            "Repitition Rate (Hz)": 10.0,
            "Model": "VLP-16",
        },
    )

    cameras = [
        s for s in sim.get("Sensors", [])
        if str(s.get("Type", "")).lower() == "camera"
    ]

    with open(os.path.join(nature_dir, "config", "example_bot.urdf"), encoding="utf-8") as f:
        robot_description = f.read()

    _mavs_lib = "/workspaces/mavs-install/lib"
    _ld = os.environ.get("LD_LIBRARY_PATH", "")
    _mavs_ld = f"{_mavs_lib}:{_ld}" if _mavs_lib not in _ld else _ld

    mavs_vehicle = launch_ros.actions.Node(
        package="mavs-ros2",
        namespace="mavs",
        executable="mavs_vehicle_node",
        name="mavs_vehicle_node",
        additional_env={"LD_LIBRARY_PATH": _mavs_ld},
        parameters=[{
            "scene_file": scene_file,
            "rp3d_vehicle_file": vehicle_file,
            "use_full_file_path": True,
            "Initial_X_Position": initial_x,
            "Initial_Y_Position": initial_y,
            "Initial_Heading": initial_heading,
            "dt": 0.01,
            "headless": True,
            "debug_camera": False,
            "use_human_driver": False,
            "env_params": env_params,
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
        additional_env={"LD_LIBRARY_PATH": _mavs_ld},
        parameters=[{
            "scene_file": scene_file,
            "use_full_file_path": True,
            "offset": _float_array(lidar["Offset"]),
            "orientation": _float_array(lidar["Orientation"]),
            "display": False,
            "update_rate_hz": float(lidar.get("Repitition Rate (Hz)", 10.0)),
            "vehicle_files": [vehicle_file],
            "lidar_type": lidar.get("Model", "VLP-16"),
            "register_points": True,
            "lidar_frame": "odom",
            "env_params": env_params,
        }],
        remappings=[
            ("/mavs/lidar", "/nature/points"),
            ("/mavs/odometry_true", "/nature/odometry"),
        ],
        output="screen",
    )

    # One camera node per camera sensor on the vehicle. Each is a MavsSensorNode
    # like the lidar node: it subscribes to odometry_true for the vehicle pose and
    # publishes a sensor_msgs/Image. Publishers/subscriptions are remapped out of
    # the /mavs namespace onto /nature/* so a single camera lands on /nature/camera
    # and additional cameras get a distinct /nature/<name> topic.
    camera_nodes = []
    single_camera = len(cameras) == 1
    for idx, cam in enumerate(cameras):
        topic = (
            "/nature/camera"
            if single_camera
            else f"/nature/{_topic_safe(cam.get('Name'), f'camera_{idx}')}"
        )
        camera_nodes.append(launch_ros.actions.Node(
            package="mavs-ros2",
            namespace="mavs",
            executable="mavs_camera_node",
            name=f"mavs_camera_node_{idx}",
            additional_env={"LD_LIBRARY_PATH": _mavs_ld},
            parameters=[{
                "scene_file": scene_file,
                "use_full_file_path": True,
                "vehicle_files": [vehicle_file],
                "camera_type": "rgb",
                "num_horizontal_pix": 480,
                "num_vertical_pix": 270,
                "horizontal_pixel_plane_size": 0.006222,
                "vertical_pixel_plane_size": 0.0035,
                "focal_length": 0.0035,
                "offset": _float_array(cam.get("Offset", [0.0, 0.0, 2.0])),
                "orientation": _float_array(cam.get("Orientation", [1.0, 0.0, 0.0, 0.0])),
                "render_shadows": True,
                "display": False,
                "update_rate_hz": float(cam.get("Repitition Rate (Hz)", 10.0)),
                "env_params": env_params,
            }],
            remappings=[
                ("/mavs/camera", topic),
                ("/mavs/odometry_true", "/nature/odometry"),
            ],
            output="screen",
        ))

    nature_planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nature_dir, "launch", "base.launch.py")
        ),
        launch_arguments={
            "robot_description": robot_description,
            "waypoints_file": os.path.join(nature_dir, "config", "no_waypoints.yaml"),
            "waypoints_x": waypoints_x,
            "waypoints_y": waypoints_y,
            "is_empty_waypoints": is_empty,
            "display_type": "none",
            "goal_dist": "2.0",
            "path_look_ahead": "20.0",
            "time_to_max_brake": "1.0",
            "use_global_fallback": "True",
            "vehicle_speed": "2.0",
            "vehicle_max_steer_angle_degrees": "17.5",
            "enable_local_planner": "False",
            "enable_control_node": "False",
        }.items(),
    )

    mppi_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mppi_dir, "launch", "mppi_controller.launch.py")
        )
    )

    return [
        mppi_controller,
        TimerAction(
            period=3.0,
            actions=[mavs_vehicle, mavs_lidar, *camera_nodes, nature_planning],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "sim_file",
            description="Absolute path (inside container) to the scene-builder sim config JSON",
        ),
        OpaqueFunction(function=launch_setup),
    ])
