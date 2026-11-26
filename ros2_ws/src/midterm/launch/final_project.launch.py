"""One-command two-robot search-and-rescue simulation launch."""

import os
import copy
import shutil
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from nav2_common.launch import RewrittenYaml


ROBOT_SPAWNS = {
    # Start in separate large rooms so the explorers reveal different frontiers
    # and do not immediately compete for the central corridor.
    "robot1": (-3.5, 3.5),
    "robot2": (6.3, 1.8),
}


def prepare_accessible_house(context):
    """Copy the stock house and open its decorative east-wall doorway.

    The stock Wall_95 model draws a doorway but places a 0.5 m-high collision
    sill across its full width. TurtleBot3 cannot cross that sill, leaving the
    victim's room physically disconnected. Split that sill around a 1 m gap.
    """
    del context
    source = os.path.join(
        get_package_share_directory("turtlebot3_gazebo"), "models", "turtlebot3_house"
    )
    model_root = os.path.join(tempfile.gettempdir(), "robotics_final_project_models")
    target = os.path.join(model_root, "turtlebot3_house")
    if os.path.isdir(target):
        shutil.rmtree(target)
    shutil.copytree(source, target)

    model_path = os.path.join(target, "model.sdf")
    tree = ET.parse(model_path)
    wall = next(link for link in tree.getroot().iter("link") if link.get("name") == "Wall_95")
    for tag, name in (
        ("visual", "Wall_95_Visual_1"),
        ("collision", "Wall_95_Collision_1"),
    ):
        original = next(element for element in wall.findall(tag) if element.get("name") == name)
        pose = [float(value) for value in original.find("pose").text.split()]
        size = [float(value) for value in original.find("./geometry/box/size").text.split()]
        start, end = pose[0] - size[0] / 2.0, pose[0] + size[0] / 2.0
        # Local-x maps to world-y for this 90-degree wall. This gap is centred
        # at world y=-4.0 and is wide enough for a Waffle plus clearance.
        segments = ((start, -1.75), (-0.75, end))
        insert_at = list(wall).index(original)
        wall.remove(original)
        for index, (segment_start, segment_end) in enumerate(segments):
            segment = copy.deepcopy(original)
            segment.set("name", f"{name}_door_segment_{index}")
            segment_pose = list(pose)
            segment_size = list(size)
            segment_pose[0] = (segment_start + segment_end) / 2.0
            segment_size[0] = segment_end - segment_start
            segment.find("pose").text = " ".join(str(value) for value in segment_pose)
            segment.find("./geometry/box/size").text = " ".join(
                str(value) for value in segment_size
            )
            wall.insert(insert_at + index, segment)
    tree.write(model_path, encoding="unicode", xml_declaration=False)
    return [LogInfo(msg="prepared TurtleBot3 house with 1.0 m victim-room doorway")]


def robot_group(name, spawn_xy, package_dir, nav2_dir, slam_dir):
    config = os.path.join(package_dir, "config")
    launch_dir = os.path.join(package_dir, "launch")
    frame_rewrites = {
        "base_frame": f"{name}/base_footprint",
        "base_frame_id": f"{name}/base_footprint",
        "robot_base_frame": f"{name}/base_footprint",
        "odom_frame": f"{name}/odom",
        "odom_frame_id": f"{name}/odom",
        "map_frame": f"{name}/map",
        "scan_topic": "scan",
        "odom_topic": "odom",
    }
    slam_params = RewrittenYaml(
        source_file=os.path.join(config, "slam_coverage.yaml"),
        root_key=name, param_rewrites=frame_rewrites, convert_types=True,
    )
    nav_rewrites = dict(frame_rewrites)
    nav_rewrites.update({"global_frame": "map", "global_frame_id": "map", "map_frame": "map"})
    nav_params = RewrittenYaml(
        source_file=os.path.join(config, "nav2_coverage.yaml"),
        param_rewrites=nav_rewrites, convert_types=True,
    )
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "spawn_namespaced_robot.launch.py")),
        launch_arguments={"robot_name": name, "x": str(spawn_xy[0]), "y": str(spawn_xy[1])}.items(),
    )
    # SLAM Toolbox uses absolute /map names internally. Scope these remaps to
    # SLAM only so the two local grids become /robotN/map while Nav2 continues
    # to consume the merged global /map.
    slam = GroupAction([
        SetRemap(src="/map", dst="map"),
        SetRemap(src="/map_metadata", dst="map_metadata"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_dir, "launch", "online_async_launch.py")),
            launch_arguments={"use_sim_time": "true", "slam_params_file": slam_params}.items(),
        ),
    ])
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, "launch", "navigation_launch.py")),
        launch_arguments={"namespace": name, "use_namespace": "true", "use_sim_time": "true",
                          "params_file": nav_params, "autostart": "true"}.items(),
    )
    nodes = [
        Node(package="frontier_exploration_ros2", executable="frontier_explorer",
             name="frontier_explorer", output="screen",
             parameters=[os.path.join(config, f"{name}_frontier.yaml")]),
        Node(package="midterm", executable="human_detector", name="human_detector",
             output="screen", parameters=[os.path.join(config, "mission.yaml"), {
                 "robot_id": name, "camera_frame": f"{name}/camera_rgb_optical_frame",
             }]),
        Node(package="midterm", executable="search_rescue_bt", name="search_rescue_bt",
             output="screen", parameters=[os.path.join(config, "mission.yaml"), {
                 "robot_id": name, "base_frame": f"{name}/base_footprint",
             }]),
    ]
    # navigation_launch uses its namespace argument to rewrite the YAML root, while
    # PushRosNamespace applies the namespace to the processes themselves. Both are
    # needed; the include does not push a namespace on its own.
    return [spawn, GroupAction([
        PushRosNamespace(name),
        SetRemap(src="/tf", dst="tf"),
        SetRemap(src="/tf_static", dst="tf_static"),
        nav, slam, *nodes,
    ])]


def generate_launch_description():
    midterm = get_package_share_directory("midterm")
    gazebo_ros = get_package_share_directory("gazebo_ros")
    nav2 = get_package_share_directory("nav2_bringup")
    slam = get_package_share_directory("slam_toolbox")
    config = os.path.join(midterm, "config")
    fastdds_profile = os.path.join(config, "fastdds_udp_only.xml")
    world = os.path.join(midterm, "worlds", "turtlebot3_house_with_human.world")
    use_rviz = LaunchConfiguration("use_rviz")

    mission_monitor = Node(
        package="midterm", executable="mission_monitor", output="screen",
        parameters=[os.path.join(config, "mission.yaml")],
    )

    actions = [
        DeclareLaunchArgument("use_rviz", default_value="true"),
        # Avoid Fast DDS shared-memory port-lock failures after an interrupted
        # run. Both variable names are set for the Fast DDS versions commonly
        # paired with ROS 2 Humble.
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", fastdds_profile),
        SetEnvironmentVariable("FASTDDS_DEFAULT_PROFILES_FILE", fastdds_profile),
        # The model override must exist in Gazebo's environment before gzserver
        # starts resolving model://turtlebot3_house.
        OpaqueFunction(function=prepare_accessible_house),
        SetEnvironmentVariable(
            "GAZEBO_MODEL_PATH",
            os.path.join(tempfile.gettempdir(), "robotics_final_project_models")
            + ((":" + os.environ["GAZEBO_MODEL_PATH"]) if os.environ.get("GAZEBO_MODEL_PATH") else ""),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
            launch_arguments={"world": world}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, "launch", "gzclient.launch.py"))),
        *robot_group("robot1", ROBOT_SPAWNS["robot1"], midterm, nav2, slam),
        *robot_group("robot2", ROBOT_SPAWNS["robot2"], midterm, nav2, slam),
        Node(package="tf2_ros", executable="static_transform_publisher", name="robot1_map_anchor",
             arguments=["--x", str(ROBOT_SPAWNS["robot1"][0]),
                        "--y", str(ROBOT_SPAWNS["robot1"][1]), "--z", "0", "--yaw", "0",
                        "--pitch", "0", "--roll", "0", "--frame-id", "map",
                        "--child-frame-id", "robot1/map"],
             remappings=[("/tf", "/robot1/tf"), ("/tf_static", "/robot1/tf_static")]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="robot2_map_anchor",
             arguments=["--x", str(ROBOT_SPAWNS["robot2"][0]),
                        "--y", str(ROBOT_SPAWNS["robot2"][1]), "--z", "0", "--yaw", "0",
                        "--pitch", "0", "--roll", "0", "--frame-id", "map",
                        "--child-frame-id", "robot2/map"],
             remappings=[("/tf", "/robot2/tf"), ("/tf_static", "/robot2/tf_static")]),
        # Nav2 keeps isolated namespaced TF inputs; this relay gives RViz and
        # global diagnostic tools a complete read-only view of both TF trees.
        Node(package="midterm", executable="tf_aggregator", output="screen"),
        Node(package="midterm", executable="known_pose_map_merger", output="screen",
             parameters=[os.path.join(config, "map_merge.yaml")]),
        Node(package="midterm", executable="exploration_partitioner", output="screen",
             parameters=[os.path.join(config, "mission.yaml")]),
        mission_monitor,
        RegisterEventHandler(OnProcessExit(
            target_action=mission_monitor,
            on_exit=[EmitEvent(event=Shutdown(reason="mission completed or timed out"))],
        )),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", os.path.join(midterm, "rviz", "two_robot_rescue.rviz")],
             parameters=[{"use_sim_time": True}], condition=IfCondition(use_rviz)),
    ]
    return LaunchDescription(actions)

