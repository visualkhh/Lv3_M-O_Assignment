from setuptools import find_packages, setup

package_name = "vla_bridge"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="B Team M-O",
    maintainer_email="visualkhh@gmail.com",
    description="VLA output validator and adapter",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vla_command_filter = vla_bridge.vla_command_filter_node:main",
            "vla_client = vla_bridge.vla_client_node:main",
        ],
    },
)
