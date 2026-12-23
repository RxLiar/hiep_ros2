from glob import glob
from setuptools import setup

setup(
    name="agv_sim", version="0.1.0", packages=["agv_sim"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/agv_sim"]), ("share/agv_sim", ["package.xml"]),
                ("share/agv_sim/launch", glob("launch/*.launch.py")), ("share/agv_sim/maps", glob("maps/*"))],
    install_requires=["setuptools"], zip_safe=True, maintainer="hiep0247", maintainer_email="gaphan247@gmail.com",
    description="Xe giả nhẹ cho Nav2 / docking / ACS", license="MIT",
    entry_points={"console_scripts": ["fake_robot = agv_sim.fake_robot_node:main", "check_drive = agv_sim.check_drive:main",
                                      "keya_gia = agv_sim.keya_gia:main", "make_world = agv_sim.world:main"]},
)
