from glob import glob

from setuptools import find_packages, setup

package_name = "slam_v2"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="palonso22",
    maintainer_email="pabloalonsoxx@gmail.com",
    description="Our second 2D LiDAR SLAM for the ROSMASTER X3, written from scratch.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "slam_node = slam_v2.slam_node:main",
            "gazebo_follower = slam_v2.gazebo_follower:main",
        ],
    },
)
