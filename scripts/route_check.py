"""Step 2.4 check: plan a global route on the current map and report its length."""
import argparse
import math

import carla
from agents.navigation.global_route_planner import GlobalRoutePlanner


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--start", type=int, default=0, help="spawn point index")
    ap.add_argument("--goal", type=int, default=50, help="spawn point index")
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    cmap = world.get_map()
    spawns = cmap.get_spawn_points()
    print(f"map {cmap.name}, {len(spawns)} spawn points")

    grp = GlobalRoutePlanner(cmap, sampling_resolution=2.0)  # waypoint every ~2 m
    a, b = spawns[args.start].location, spawns[args.goal].location
    route = grp.trace_route(a, b)  # list of (carla.Waypoint, RoadOption)

    length = sum(
        route[i][0].transform.location.distance(route[i + 1][0].transform.location)
        for i in range(len(route) - 1))
    options = sorted({opt.name for _, opt in route})
    print(f"route: {len(route)} waypoints, {length:.1f} m, straight-line {a.distance(b):.1f} m")
    print("maneuvers on route:", options)
    first = route[0][0].transform
    print(f"first wp: x={first.location.x:.1f} y={first.location.y:.1f} "
          f"yaw={math.radians(first.rotation.yaw):.2f} rad")


if __name__ == "__main__":
    main()
