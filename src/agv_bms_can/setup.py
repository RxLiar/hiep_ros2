from glob import glob
from setuptools import find_packages, setup

package_name = "agv_bms_can"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "bms_can_node = agv_bms_can.bms_can_node:main",
            "tabos_bms_node = agv_bms_can.tabos_bms_node:main",
            "tabos_check = agv_bms_can.tabos_check:main",
            "dat_ten_cong_pin = agv_bms_can.dat_ten_cong_pin:main",
        ],
    },
)
