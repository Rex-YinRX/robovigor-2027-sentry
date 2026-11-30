from glob import glob
import os
from setuptools import find_packages, setup

package_name = "rv_serial"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RoboVigor Algorithm Team",
    maintainer_email="captain@robovigor.org",
    description="Bidirectional 0xA5 serial protocol bridge for Gimbal (Nano-A) and Chassis/Referee (Nano-B).",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "gimbal_bridge_node = rv_serial.gimbal_bridge_node:main",
            "chassis_bridge_node = rv_serial.chassis_bridge_node:main",
        ],
    },
)
