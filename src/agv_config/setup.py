import os
from glob import glob

from setuptools import find_packages, setup

package_name = "agv_config"

setup(
    name=package_name,
    version="0.3.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config", "models"), glob("config/models/*.yaml")),
        (os.path.join("share", package_name, "config", "robots"), glob("config/robots/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="hiep0247",
    maintainer_email="gaphan247@gmail.com",
    description="Central versioned configuration of the AGV",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "agv_config = agv_config.cli:main",
            "config_info_node = agv_config.config_info_node:main",
        ],
    },
)
