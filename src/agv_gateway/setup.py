import os
from glob import glob

from setuptools import find_packages, setup

package_name = "agv_gateway"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["static/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "docs"), glob("docs/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="hiep0247",
    maintainer_email="gaphan247@gmail.com",
    description="HTTP + WebSocket gateway for the AGV",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "gateway_node = agv_gateway.gateway_node:main",
            "agv_gateway_users = agv_gateway.users_cli:main",
        ],
    },
)
