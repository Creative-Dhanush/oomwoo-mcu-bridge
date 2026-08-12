from setuptools import find_packages, setup

package_name = "oomwoo_mcu_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/demo.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Creative-Dhanush",
    maintainer_email="dhanush@konfirmity.com",
    description="ROS 2 bridge for the OOMWOO CPU/MCU serial contract.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge_node = oomwoo_mcu_bridge.bridge_node:main",
        ],
    },
)
