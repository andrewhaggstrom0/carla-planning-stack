"""9.3b: find a Town04 test route with traffic lights / stop signs / junctions, so the evaluation isn't
all Town03. Plans spawn-point pairs with CARLA's GlobalRoutePlanner, keeps 300-600 m routes, ranks them,
prints the top candidates and writes the best as scenarios/town04_route.xml (a waypoint every ~50 m, so
ScenarioRunner follows exactly this path). Usage: python scripts/town04_routes.py [--pick N]"""
import argparse
import math
import random
from pathlib import Path

import carla
from agents.navigation.global_route_planner import GlobalRoutePlanner

ROOT = Path(__file__).resolve().parents[1]


def route_len(route):
    return sum(route[k][0].transform.location.distance(route[k + 1][0].transform.location)
               for k in range(len(route) - 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pick", type=int, default=0, help="which ranked candidate to write (0 = best)")
    ap.add_argument("--tries", type=int, default=3000)
    a = ap.parse_args()
    c = carla.Client("localhost", 2000)
    c.set_timeout(180.0)
    w = c.get_world()
    if not w.get_map().name.endswith("Town04"):
        print("loading Town04 ...", flush=True)
        w = c.load_world("Town04")
    m = w.get_map()
    grp = GlobalRoutePlanner(m, 2.0)
    sps = m.get_spawn_points()
    stops = [(tl.id, wp) for tl in w.get_actors().filter("traffic.traffic_light") for wp in tl.get_stop_waypoints()]
    signs = list(m.get_all_landmarks_of_type("206"))
    print(f"Town04: {len(sps)} spawn points, {len(stops)} light stop lines, {len(signs)} stop signs", flush=True)

    random.seed(0)
    pairs = [(i, j) for i in range(len(sps)) for j in range(len(sps))
             if i != j and 150.0 < sps[i].location.distance(sps[j].location) < 450.0]
    random.shuffle(pairs)
    cands = []
    for i, j in pairs[:a.tries]:
        route = grp.trace_route(sps[i].location, sps[j].location)
        if len(route) < 10:
            continue
        L = route_len(route)
        if not 300.0 <= L <= 600.0:
            continue
        keys = {(wp.road_id, wp.lane_id) for wp, _ in route}
        pts = [wp.transform.location for wp, _ in route[::3]]
        lights = {tid for tid, wp in stops if (wp.road_id, wp.lane_id) in keys
                  and min(wp.transform.location.distance(p) for p in pts) < 4.0}
        sgn = {lm.id for lm in signs if any(lm.road_id == k[0] for k in keys)
               and min(lm.transform.location.distance(p) for p in pts) < 15.0}
        junctions = {wp.get_junction().id for wp, _ in route if wp.is_junction}
        turns = sum(1 for k in range(0, len(route) - 10, 10)
                    if abs((route[k + 10][0].transform.rotation.yaw - route[k][0].transform.rotation.yaw + 180) % 360 - 180) > 60)
        score = 3 * min(len(lights), 3) + 2 * min(len(sgn), 2) + min(len(junctions), 6) + min(turns, 3) - abs(L - 420) / 100
        cands.append((score, len(lights), len(sgn), len(junctions), turns, L, i, j, route))
    cands.sort(key=lambda x: -x[0])
    print(f"{len(cands)} candidate routes 300-600 m\n")
    print(" #  score lights signs junctions turns length  start->end")
    for n, (sc, nl, ns, nj, nt, L, i, j, _) in enumerate(cands[:8]):
        print(f"{n:2d} {sc:6.1f} {nl:6d} {ns:5d} {nj:9d} {nt:5d} {L:6.0f} m  {i}->{j}")
    if not cands:
        raise SystemExit("no candidates")
    sc, nl, ns, nj, nt, L, i, j, route = cands[a.pick]
    wps, acc, last = [route[0][0]], 0.0, route[0][0].transform.location
    for wp, _ in route[1:]:
        acc += wp.transform.location.distance(last)
        last = wp.transform.location
        if acc >= 50.0:
            wps.append(wp); acc = 0.0
    if route[-1][0].transform.location.distance(wps[-1].transform.location) > 20.0:
        wps.append(route[-1][0])
    else:
        wps[-1] = route[-1][0]
    lines = "\n".join(f'         <position x="{p.transform.location.x:.1f}" y="{p.transform.location.y:.1f}" z="0.0"/>'
                      for p in wps)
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
    print(f"\nwrote {out.relative_to(ROOT)}: candidate {a.pick} ({nl} lights, {ns} stop signs, {nj} junctions, "
          f"{L:.0f} m, {len(wps)} waypoints)")


if __name__ == "__main__":
    main()
