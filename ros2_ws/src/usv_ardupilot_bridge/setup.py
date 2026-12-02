from glob import glob
import os
from setuptools import find_packages, setup

package_name = "usv_ardupilot_bridge"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Amandeep Bains",
    maintainer_email="256284474+Amandeep-Tridel@users.noreply.github.com",
    description="ArduPilot Rover/Boat frontseat bridge for AHSC ROS 2 autonomy.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "ardupilot_bridge_node = usv_ardupilot_bridge.ardupilot_bridge_node:main",
        ],
    },
)
