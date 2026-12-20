import os
from glob import glob
from setuptools import setup

package_name = "myarm_writer"
setup(
    name=package_name, version="0.1.0", packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share", package_name, "meshes"), glob("meshes/*")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Ahmed Abdelaziz", maintainer_email="user@example.com",
    description="myArm 5-joint writer: MoveIt config + RAMZGH writing node", license="Apache-2.0",
    entry_points={"console_scripts": ["write_node = myarm_writer.write_node:main", "serial_bridge = myarm_writer.serial_bridge:main"]},
)
