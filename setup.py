from glob import glob
from setuptools import setup

package_name = "snake_rescue_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.xacro")),
        ("share/" + package_name + "/meshes", glob("meshes/*.stl")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="snake team",
    maintainer_email="you@example.com",
    description="Search-and-rescue snake robot simulation (Gazebo Harmonic)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gait_controller = snake_rescue_sim.gait_controller:main",
            "proximity_node = snake_rescue_sim.proximity_node:main",
            "victim_detector = snake_rescue_sim.victim_detector:main",
            "env_sensor_sim = snake_rescue_sim.env_sensor_sim:main",
        ],
    },
)
