from glob import glob

from setuptools import find_packages, setup

package_name = "midterm"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", glob("models/*.onnx")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config", glob("config/*.xml")),
        ("share/" + package_name + "/worlds", glob("worlds/*.world")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ethan",
    maintainer_email="ewm58972@uga.edu",
    description="Two-robot Behavior Tree search and rescue demonstration",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "human_detector = midterm.human_detector:main",
            "search_rescue_bt = midterm.search_rescue_bt:main",
            "exploration_partitioner = midterm.exploration_partitioner:main",
            "mission_monitor = midterm.mission_monitor:main",
            "known_pose_map_merger = midterm.known_pose_map_merger:main",
            "tf_aggregator = midterm.tf_aggregator:main",
        ],
    },
)
