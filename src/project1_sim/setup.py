import os
from glob import glob

from setuptools import find_packages, setup

package_name = "project1_sim"


def files(pattern):
    return [f for f in glob(pattern, recursive=True) if os.path.isfile(f)]


data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
    (os.path.join("share", package_name, "launch"), files("launch/*.py")),
    (os.path.join("share", package_name, "config"), files("config/*.yaml")),
    (os.path.join("share", package_name, "rviz"), files("rviz/*.rviz")),
    (os.path.join("share", package_name, "worlds"), files("worlds/*.sdf")),
]
for d in glob("models/*"):
    data_files.append((os.path.join("share", package_name, d), files(d + "/*")))

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=["setuptools", "numpy", "pyyaml"],
    zip_safe=True,
    maintainer="Project 1",
    maintainer_email="user@example.com",
    description="Simulasi robot otonom ROS 2 + Gazebo Harmonic: navigasi lintasan, penghindaran rintangan, deteksi warna, LED.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ground_truth_tf = project1_sim.ground_truth_tf:main",
            "path_follower = project1_sim.path_follower:main",
            "camera_gate_navigator = project1_sim.camera_gate_navigator:main",
            "camera_detector = project1_sim.camera_detector:main",
            "led_controller = project1_sim.led_controller:main",
            "mission_manager = project1_sim.mission_manager:main",
            "rviz_markers = project1_sim.rviz_markers:main",
            "generate_world = project1_sim.world_builder:main",
        ],
    },
)
