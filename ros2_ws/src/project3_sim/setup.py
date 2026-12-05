from setuptools import find_packages, setup

package_name = "project3_sim"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/sim.launch.py"]),
        ("share/" + package_name + "/urdf", ["urdf/dummy_waffle.urdf"]),
        ("share/" + package_name + "/images", [
            "images/approach_can.png",
            "images/approach_paper.png",
            "images/approach_pet.png",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="B Team M-O",
    maintainer_email="visualkhh@gmail.com",
    description="Dummy Waffle MPX robot and pipeline scenario for Docker tests",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "approach_controller = project3_sim.approach_controller:main",
            "camera_replay = project3_sim.camera_replay:main",
            "dummy_camera = project3_sim.dummy_camera:main",
            "dummy_detector = project3_sim.dummy_detector:main",
            "dummy_robot = project3_sim.dummy_robot:main",
            "mission_viewer = project3_sim.mission_viewer:main",
            "sim_inspection = project3_sim.sim_inspection:main",
            "sim_manipulation = project3_sim.sim_manipulation:main",
            "sim_scenario = project3_sim.sim_scenario:main",
        ],
    },
)
