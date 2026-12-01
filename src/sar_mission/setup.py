from setuptools import find_packages, setup

package_name = "sar_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="palonso22",
    maintainer_email="pabloalonsoxx@gmail.com",
    description="The search-and-rescue mission: map, inspect candidates, return.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "mission_node = sar_mission.mission_node:main",
    ]},
)
