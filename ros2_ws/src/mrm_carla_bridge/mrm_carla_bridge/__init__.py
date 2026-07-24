"""mrm_carla_bridge: the CARLA sync-mode bridge and its control mapping.

Provides the `carla_bridge_node` (the single world.tick() owner: spawns the
ego + LiDAR, publishes /carla/lidar, /carla/ego_speed, /cmd_nominal, and
applies /cmd during an MRM/MRC override) plus the pure, unit-tested
Twist(target speed) -> CARLA VehicleControl mapping in `control_map`.
"""
