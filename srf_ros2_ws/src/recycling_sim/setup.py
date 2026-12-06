from glob import glob

from setuptools import find_packages, setup

package_name = "recycling_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="visualkhh",
    maintainer_email="visualkhh@gmail.com",
    description="Hardware simulation layer for the recycling mission",
    license="MIT",
    entry_points={
        "console_scripts": [
            "sim_robot = recycling_sim.sim_robot:main",
            "sim_camera = recycling_sim.sim_camera:main",
            "sim_detector = recycling_sim.sim_detector:main",
            "sim_vla = recycling_sim.sim_vla_server:main",
            "sim_actions = recycling_sim.sim_actions:main",
        ],
    },
)
