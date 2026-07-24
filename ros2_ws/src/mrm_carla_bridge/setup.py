from setuptools import setup, find_packages

package_name = "mrm_carla_bridge"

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
    description="CARLA sync-mode bridge: tick owner, ego + LiDAR publisher, autopilot / /cmd override, plus the pure Twist(target speed) -> VehicleControl mapping",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        # NOTE: named `carla_bridge_node`, NOT `bridge_node`. Under
        # --merge-install every ament_python console_script lands in the SHARED
        # install/bin/, and mrm_comms_bridge already installs a `bridge_node`
        # there. Two packages cannot own the same install/bin/<name>, so a
        # `bridge_node` here collides -- whichever package builds last wins,
        # and mrm_bringup's remote-ops launch resolves the comms bridge via
        # `<prefix>/bin/bridge_node` (see pipeline_remote_ops.launch.py
        # _resolve_executable), which would then start THIS CARLA node instead
        # of the heartbeat bridge and regress the 48-test baseline. A unique
        # name avoids the collision and lets T3 resolve this node cleanly.
        "console_scripts": [
            "carla_bridge_node = mrm_carla_bridge.bridge_node:main",
        ],
    },
)
