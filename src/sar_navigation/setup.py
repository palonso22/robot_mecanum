from setuptools import find_packages, setup

package_name = "sar_navigation"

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
    description="Our own path follower for the mecanum robot, checked against the LiDAR.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "navigator_node = sar_navigation.navigator_node:main",
    ]},
)
