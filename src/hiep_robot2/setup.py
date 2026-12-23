from glob import glob
from setuptools import setup

package_name = "hiep_robot2"

setup(
    name=package_name,
    version="0.8.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/udev", glob("udev/*")),
        ("share/" + package_name + "/firmware/mega2560_plc", glob("firmware/mega2560_plc/*")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="hiep0247",
    maintainer_email="gaphan247@gmail.com",
    description="ROS 2 AGV hardware bridges for KEYA traction and Mega2560 PLC RS232 IO control",
    license="MIT",
    entry_points={
        "console_scripts": [
            "keya_driver_bridge_node = hiep_robot2.keya_driver_bridge_node:main",
            "keya_check = hiep_robot2.keya_check:main",
            "mega2560_plc_bridge_node = hiep_robot2.mega2560_plc_bridge_node:main",
            "safety_monitor_node = hiep_robot2.safety_monitor_node:main",
            "localization_monitor_node = hiep_robot2.localization_monitor_node:main",
            "forklift_node = hiep_robot2.forklift_node:main",
            "safety_check = hiep_robot2.safety_check:main",
        ],
    },
)