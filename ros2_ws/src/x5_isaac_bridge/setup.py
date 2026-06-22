from setuptools import find_packages, setup


package_name = "x5_isaac_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", ["config/x5_isaac_bridge.yaml"]),
        (f"share/{package_name}/launch", ["launch/x5_isaac_mirror.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yanziwei",
    maintainer_email="shengwenyuan@dexmal.com",
    description="Read-only ROS2 to Isaac Sim mirror bridge for the ARX X5.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "x5_isaac_mirror = x5_isaac_bridge.ros_mirror_node:main",
            "x5_status_udp_bridge = x5_isaac_bridge.udp_status_bridge:main",
        ],
    },
)
