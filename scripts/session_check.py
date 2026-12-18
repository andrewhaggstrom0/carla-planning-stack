"""Step 2.5 check: CarlaSession enters, spawns ego, drives briefly, exits cleanly."""
import argparse

import carla
from carla_plan.config import load_config
from carla_plan.sim import CarlaSession


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL")
    args = ap.parse_args()
    cfg = load_config(args.config, args.set)

    with CarlaSession(cfg) as sim:
        print("map:", sim.map.name)
        ego = sim.spawn_ego()
        for _ in range(60):  # 3 s of sim time at 20 Hz
            ego.apply_control(carla.VehicleControl(throttle=0.5, steer=0.0))
            sim.tick()
        v = ego.get_velocity()
        print(f"after 3 s sim: speed {(v.x**2 + v.y**2) ** 0.5:.1f} m/s, "
              f"sync={sim.world.get_settings().synchronous_mode}")
    print("exited; sync now:", carla.Client(cfg.server.host, cfg.server.port)
          .get_world().get_settings().synchronous_mode)


if __name__ == "__main__":
    main()
