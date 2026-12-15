from setuptools import find_packages, setup


package_name = "my_bot_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ROS 2 Maintainer",
    maintainer_email="maintainer@example.com",
    description="Simple differential-drive motion nodes using cmd_vel and odometry.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "straight_line = my_bot_control.straight_line:main",
            "circle_motion = my_bot_control.circle_motion:main",
        ],
    },
)
