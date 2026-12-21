import os
from glob import glob

from setuptools import find_packages, setup

package_name = "agv_docking"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hiep0247",
    maintainer_email="gaphan247@gmail.com",
    description="Precise conveyor docking (parallel, reversing) for the AGV",
    license="Apache-2.0",
    entry_points={"console_scripts": ["conveyor_dock_node = agv_docking.conveyor_dock_node:main",
                                      "nav_metrics = agv_docking.nav_metrics:main"]},
)
