"""Step 1 smoke test: connect, load Town03, sync mode at 20 Hz, spawn ego, tick, report speed."""
import argparse
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--tm-port", type=int, default=8000)
    ap.add_argument("--town", default="Town03")
    ap.add_argument("--ticks", type=int, default=400)
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(120.0)  # first load of a new map compiles shaders
    print("client version:", client.get_client_version())
    print("server version:", client.get_server_version())

    world = client.get_world()
    if not world.get_map().name.endswith(args.town):
        t_load = time.time()
        world = client.load_world(args.town)
        print(f"loaded {args.town} in {time.time() - t_load:.1f}s")
    else:
        print(f"{args.town} already loaded")

    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05  # 20 Hz sim step
    world.apply_settings(settings)

    tm = client.get_trafficmanager(args.tm_port)
    tm.set_synchronous_mode(True)

    bp = world.get_blueprint_library().find("vehicle.lincoln.mkz_2020")
    spawn = world.get_map().get_spawn_points()[0]
    ego = world.spawn_actor(bp, spawn)
    ego.set_autopilot(True, args.tm_port)
    spectator = world.get_spectator()

    try:
        t0 = time.time()
        for _ in range(args.ticks):
            world.tick()
            tf = ego.get_transform()
            spectator.set_transform(carla.Transform(
                tf.location + carla.Location(z=30), carla.Rotation(pitch=-90)))
        wall = time.time() - t0
        sim = args.ticks * settings.fixed_delta_seconds
        v = ego.get_velocity()
        print(f"{args.ticks} ticks in {wall:.1f}s wall -> {args.ticks / wall:.1f} ticks/s "
              f"({sim / wall:.2f}x real time)")
        print(f"ego at {ego.get_location()}, speed {(v.x**2 + v.y**2) ** 0.5:.1f} m/s")
    finally:
        # Order matters: release TM control, let one tick flush it, go async, then destroy.
        ego.set_autopilot(False, args.tm_port)
        world.tick()
        world.apply_settings(original)
        tm.set_synchronous_mode(False)
        client.apply_batch_sync([carla.command.DestroyActor(ego.id)])
        print("cleaned up, server back in async mode")


if __name__ == "__main__":
    main()
