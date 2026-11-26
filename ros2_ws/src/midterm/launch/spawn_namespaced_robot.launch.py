"""Spawn one Waffle with namespaced topics and prefixed TF frame ids."""

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def launch_robot(context):
    name = LaunchConfiguration("robot_name").perform(context)
    x = LaunchConfiguration("x").perform(context)
    y = LaunchConfiguration("y").perform(context)
    yaw = LaunchConfiguration("yaw").perform(context)
    tb3 = get_package_share_directory("turtlebot3_gazebo")
    sdf = os.path.join(tb3, "models", "turtlebot3_waffle", "model.sdf")
    tree = ET.parse(sdf)
    root = tree.getroot()
    # Two stock Waffle cameras at 1920x1080 and 30 Hz dominate Gazebo and vision
    # CPU. 640x480 is sufficient for the 640x640 YOLOX input and 5 Hz still gives
    # five confirmation observations per second.
    for sensor in root.iter("sensor"):
        if sensor.get("type") != "camera":
            continue
        update_rate = sensor.find("update_rate")
        if update_rate is not None:
            update_rate.text = "5"
        image = sensor.find("./camera/image")
        if image is not None:
            width, height = image.find("width"), image.find("height")
            if width is not None:
                width.text = "640"
            if height is not None:
                height.text = "480"
    for tag_name in ("odometry_frame", "robot_base_frame", "frame_name"):
        for tag in root.iter(tag_name):
            if tag.text and not tag.text.startswith(name + "/"):
                tag.text = f"{name}/{tag.text}"
    # The camera plugin omits frame_name in the stock model, so add it explicitly.
    for plugin in root.iter("plugin"):
        ros = plugin.find("ros")
        if ros is not None:
            ET.SubElement(ros, "remapping").text = "/tf:=tf"
            ET.SubElement(ros, "remapping").text = "/tf_static:=tf_static"
        if plugin.get("name") == "camera_driver" and plugin.find("frame_name") is None:
            ET.SubElement(plugin, "frame_name").text = f"{name}/camera_rgb_optical_frame"
        if plugin.get("name") == "turtlebot3_diff_drive" and plugin.find("odometry_source") is None:
            # Encoder mode starts each local odom frame at zero. World mode would
            # include the Gazebo spawn offset and double-count our map anchor.
            ET.SubElement(plugin, "odometry_source").text = "0"
    generated_sdf = os.path.join(tempfile.gettempdir(), f"final_project_{name}.sdf")
    # gazebo_ros reads this as a Unicode string; an XML encoding declaration makes
    # lxml reject such strings, so intentionally omit the declaration.
    tree.write(generated_sdf, encoding="unicode", xml_declaration=False)

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3, "launch", "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": "true", "frame_prefix": name}.items(),
    )
    spawn = Node(
        package="gazebo_ros", executable="spawn_entity.py", output="screen",
        arguments=["-entity", name, "-file", generated_sdf, "-x", x, "-y", y,
                   "-Y", yaw, "-z", "0.01", "-robot_namespace", f"/{name}"],
    )
    return [GroupAction([
        PushRosNamespace(name),
        SetRemap(src="/tf", dst="tf"),
        SetRemap(src="/tf_static", dst="tf_static"),
        rsp,
    ]), spawn]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        OpaqueFunction(function=launch_robot),
    ])

