#!/usr/bin/env python3
"""Print the settings of the running CARLA server (version, map, spawn point, timing).
Needs CARLA running on localhost:2000. Read-only: it does not change the world."""
import carla

client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world = client.get_world()
settings = world.get_settings()
spawn = world.get_map().get_spawn_points()
print("client_version", client.get_client_version())
print("server_version", client.get_server_version())
print("map", world.get_map().name)
print("synchronous_mode", settings.synchronous_mode)
print("fixed_delta_seconds", settings.fixed_delta_seconds)
print("no_rendering_mode", settings.no_rendering_mode)
print("spawn_points", len(spawn))
if len(spawn) > 1:
    p = spawn[1]  # the client spawns the ego car at index 1
    print("ego_spawn_index_1", round(p.location.x, 2), round(p.location.y, 2), round(p.location.z, 2),
          "yaw", round(p.rotation.yaw, 2))
