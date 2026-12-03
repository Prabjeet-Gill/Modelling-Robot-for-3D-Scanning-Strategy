from glob import glob
import os

from setuptools import setup

package_name = "inovo_scan_sim"


def files(pattern):
    return [f for f in glob(pattern) if os.path.isfile(f)]


setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", files("launch/*.py")),
        ("share/" + package_name + "/urdf", files("urdf/*")),
        ("share/" + package_name + "/rviz", files("rviz/*")),
        ("share/" + package_name + "/config", files("config/*")),
        ("share/" + package_name + "/meshes/visual", files("meshes/visual/*")),
        ("share/" + package_name + "/meshes/collision", files("meshes/collision/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Prabjeet Kaur Gill",
    maintainer_email="prabgill243@gmail.com",
    description="Inovo arm + Polyga scanner digital twin with scan paths in RViz",
    license="MIT",
    entry_points={
        "console_scripts": [
            "scan_path = inovo_scan_sim.scan_path_node:main",
        ],
    },
)
