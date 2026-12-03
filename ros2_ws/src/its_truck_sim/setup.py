from glob import glob
import os
from setuptools import find_packages, setup

package_name = "its_truck_sim"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Yosser Kallel",
    maintainer_email="yosserkallel03@gmail.com",
    description="Autonomous highway truck simulation nodes and CARLA bridge.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "traffic_node = its_truck_sim.nodes.traffic_node:main",
            "decision_node = its_truck_sim.nodes.decision_node:main",
            "controller_node = its_truck_sim.nodes.controller_node:main",
            "carla_bridge_node = its_truck_sim.nodes.carla_bridge_node:main",
        ],
    },
)
