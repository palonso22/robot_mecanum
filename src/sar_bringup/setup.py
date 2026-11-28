from glob import glob

from setuptools import find_packages, setup

package_name = "sar_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="palonso22",
    maintainer_email="pabloalonsoxx@gmail.com",
    description="Bringup for the SLAM search-and-rescue robot.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_publisher = sar_bringup.path_publisher:main",
            "record_run = sar_bringup.record_run:main",
        ],
    },
)
