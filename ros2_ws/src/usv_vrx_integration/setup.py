from glob import glob
import os
from setuptools import find_packages, setup

package_name = "usv_vrx_integration"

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
    description="Virtual RobotX (VRX) integration for AHSC ROS 2 autonomy.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "vrx_topic_bridge_node = usv_vrx_integration.vrx_topic_bridge_node:main",
            "necklink_reflex_node = usv_vrx_integration.necklink_reflex_node:main",
        ],
    },
)
