"""Compare the steering limits our controllers assume (VehicleParams) with the CARLA car's physics.
Usage: python scripts/steer_check.py [blueprint]   (default: first 'vehicle.*' string in the config)"""
import sys
import carla
import yaml


def find_bp(node):
    if isinstance(node, str) and node.startswith("vehicle."):
        return node
    items = node.values() if isinstance(node, dict) else node if isinstance(node, list) else []
    for v in items:
        r = find_bp(v)
        if r:
            return r
    return None


cfg = yaml.safe_load(open("configs/default.yaml"))
bp_id = sys.argv[1] if len(sys.argv) > 1 else find_bp(cfg)
print("ego blueprint:", bp_id)

try:
    from carla_plan import VehicleParams
except ImportError:
    from carla_plan._core import VehicleParams
vp = VehicleParams()
print("VehicleParams defaults:", {k: getattr(vp, k) for k in dir(vp)
                                  if not k.startswith("_") and isinstance(getattr(vp, k), (int, float))})

client = carla.Client("localhost", 2000); client.set_timeout(10.0)
world = client.get_world()
bp = world.get_blueprint_library().find(bp_id)
actor = None
for sp in world.get_map().get_spawn_points():
    actor = world.try_spawn_actor(bp, sp)
    if actor:
        break
try:
    world.tick() if world.get_settings().synchronous_mode else world.wait_for_tick()
    pc = actor.get_physics_control()
    for i, w in enumerate(pc.wheels):
        print(f"wheel {i}: max_steer_angle {w.max_steer_angle:.1f} deg, position {w.position}")
    print("steering_curve (speed km/h -> fraction of max):", [(round(p.x, 1), round(p.y, 2)) for p in pc.steering_curve])
    bb = actor.bounding_box.extent
    print(f"bbox length {2 * bb.x:.2f} m, width {2 * bb.y:.2f} m")
finally:
    actor.destroy()
    world.tick() if world.get_settings().synchronous_mode else None
