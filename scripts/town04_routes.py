"""9.3b: find a Town04 test route with traffic lights / junctions, so the evaluation isn't all Town03.
Plans spawn-point pairs with CARLA's GlobalRoutePlanner, keeps 300-600 m routes, ranks them, and checks
each candidate the way ScenarioRunner will build it (its interpolate_trajectory over our keypoints, with
real z: Town04 has overpasses, and a z=0 keypoint can snap to the road below). Writes the best candidate
whose SR route matches ours within 5% to scenarios/town04_route.xml. Usage: python scripts/town04_routes.py"""
import argparse
import random
from pathlib import Path

import carla
from agents.navigation.global_route_planner import GlobalRoutePlanner
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.tools.route_manipulation import interpolate_trajectory

ROOT = Path(__file__).resolve().parents[1]


def length(locs):
    return sum(locs[k].distance(locs[k + 1]) for k in range(len(locs) - 1))


def keypoints(route, every=50.0):
    """A waypoint every ~`every` m along the route, first and last included."""
    kp, acc, last = [route[0][0]], 0.0, route[0][0].transform.location
    for wp, _ in route[1:]:
        acc += wp.transform.location.distance(last)
        last = wp.transform.location
        if acc >= every:
            kp.append(wp); acc = 0.0
    if route[-1][0].transform.location.distance(kp[-1].transform.location) > 20.0:
        kp.append(route[-1][0])
    else:
        kp[-1] = route[-1][0]
    return kp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tries", type=int, default=3000)
    ap.add_argument("--check", type=int, default=25, help="how many top candidates to verify against SR")
    a = ap.parse_args()
    c = carla.Client("localhost", 2000)
    c.set_timeout(180.0)
    w = c.get_world()
    if not w.get_map().name.endswith("Town04"):
        print("loading Town04 ...", flush=True)
        w = c.load_world("Town04")
    CarlaDataProvider.set_client(c)
    CarlaDataProvider.set_world(w)
    m = w.get_map()
    grp = GlobalRoutePlanner(m, 2.0)
    sps = m.get_spawn_points()
    stops = [(tl.id, wp) for tl in w.get_actors().filter("traffic.traffic_light") for wp in tl.get_stop_waypoints()]
    print(f"Town04: {len(sps)} spawn points, {len(stops)} light stop lines", flush=True)

    random.seed(0)
    pairs = [(i, j) for i in range(len(sps)) for j in range(len(sps))
             if i != j and 150.0 < sps[i].location.distance(sps[j].location) < 450.0]
    random.shuffle(pairs)
    cands = []
    for i, j in pairs[:a.tries]:
        route = grp.trace_route(sps[i].location, sps[j].location)
        if len(route) < 10:
            continue
        L = length([wp.transform.location for wp, _ in route])
        if not 300.0 <= L <= 600.0:
            continue
        keys = {(wp.road_id, wp.lane_id) for wp, _ in route}
        pts = [wp.transform.location for wp, _ in route[::3]]
        lights = {tid for tid, wp in stops if (wp.road_id, wp.lane_id) in keys
                  and min(wp.transform.location.distance(p) for p in pts) < 4.0}
        junctions = {wp.get_junction().id for wp, _ in route if wp.is_junction}
        turns = sum(1 for k in range(0, len(route) - 10, 10)
                    if abs((route[k + 10][0].transform.rotation.yaw - route[k][0].transform.rotation.yaw + 180) % 360 - 180) > 60)
        zspan = max(p.z for p in pts) - min(p.z for p in pts)
        score = 3 * min(len(lights), 3) + min(len(junctions), 6) + min(turns, 3) - abs(L - 420) / 100 - zspan / 2
        cands.append((score, len(lights), len(junctions), turns, zspan, L, i, j, route))
    cands.sort(key=lambda x: -x[0])
    print(f"{len(cands)} candidate routes 300-600 m; verifying the top {a.check} against SR's interpolation\n")
    print(" #  score lights junctions turns z-span  ours m   SR m  ok")
    chosen = None
    for n, (sc, nl, nj, nt, zs, L, i, j, route) in enumerate(cands[:a.check]):
        kp = keypoints(route)
        _, sr = interpolate_trajectory([p.transform.location for p in kp], 1.0)
        Lsr = length([t.location for t, _ in sr])
        ok = abs(Lsr - L) / L < 0.05
        print(f"{n:2d} {sc:6.1f} {nl:6d} {nj:9d} {nt:5d} {zs:6.1f} {L:7.0f} {Lsr:6.0f}  {'yes' if ok else 'NO'}", flush=True)
        if ok and chosen is None:
            chosen = (n, nl, nj, L, Lsr, kp)
    if chosen is None:
        raise SystemExit("no candidate matched SR's route within 5%")
    n, nl, nj, L, Lsr, kp = chosen
    lines = "\n".join(f'         <position x="{p.transform.location.x:.1f}" y="{p.transform.location.y:.1f}" '
                      f'z="{p.transform.location.z:.1f}"/>' for p in kp)
    xml = f'''<routes>
   <route id="0" town="Town04">
      <waypoints>
{lines}
      </waypoints>
      <scenarios>
      </scenarios>
   </route>
</routes>
'''
    out = ROOT / "scenarios" / "town04_route.xml"
    out.write_text(xml)
    print(f"\nwrote {out.relative_to(ROOT)}: candidate {n} ({nl} lights, {nj} junctions, ours {L:.0f} m, "
          f"SR {Lsr:.0f} m, {len(kp)} keypoints)")


if __name__ == "__main__":
    main()
