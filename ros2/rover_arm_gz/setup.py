from glob import glob

from setuptools import setup

package_name = "rover_arm_gz"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "waypoints.json"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
        ("share/" + package_name + "/worlds", glob("worlds/*")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="anna-vaz",
    maintainer_email="avazaiou02@gmail.com",
    description="Rover arm in Gazebo: dynamics check against the Python RNEA",
    license="MIT",
    entry_points={"console_scripts": ["run_trajectory = rover_arm_gz.run_trajectory:main"]},
)
