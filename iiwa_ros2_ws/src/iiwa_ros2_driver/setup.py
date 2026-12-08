from glob import glob

from setuptools import setup

package_name = "iiwa_ros2_driver"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    package_data={package_name: ["web/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,   # web/index.html is read from the package folder
    maintainer="iiwa_ros2",
    maintainer_email="user@example.com",
    description="ROS 2 Jazzy driver for KUKA LBR iiwa 7 R800 (Sunrise TCP bridge)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "driver = iiwa_ros2_driver.driver_node:main",
            "mock_robot = iiwa_ros2_driver.mock_robot:main",
            "teleop_keyboard = iiwa_ros2_driver.teleop_keyboard:main",
            "web_pendant = iiwa_ros2_driver.web_pendant:main",
            "pendant_app = iiwa_ros2_driver.pendant_app:main",
        ],
    },
)
