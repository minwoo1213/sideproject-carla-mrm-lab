from setuptools import setup, find_packages

package_name = "mrm_comms_bridge"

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
    maintainer="Minwoo Cha",
    maintainer_email="mwcha@movensys.com",
    description="UDS alive-pulse -> /comms_heartbeat freshness bridge",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge_node = mrm_comms_bridge.bridge_node:main",
        ],
    },
)
