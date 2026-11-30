from glob import glob
import os
from setuptools import find_packages, setup

package_name = "rv_autoaim"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RoboVigor Algorithm Team",
    maintainer_email="captain@robovigor.org",
    description="Modular 3D EKF & air-drag ballistic autoaim system for RM 2027.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "autoaim_node = rv_autoaim.autoaim_node:main",
        ],
    },
)
