"""Per-tick logging shared by ALL SR agents (ours and baselines): footprint clearance (our ObstacleTracker +
footprint, SR's underground actors filtered), time-to-collision with actors in our path ahead, and speed for
comfort. Writes runs/sr_<time>_<tag>/{ticks.csv, summary.json}."""
import csv
import json
import math
import os
import time
from pathlib import Path

from carla_plan import CollisionParams
from carla_plan.actors import ObstacleTracker, min_clearance
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

import run_route as rr

ROOT = Path(__file__).resolve().parents[1]
NAMES = {"planner": "ours", "npc": "BasicAgent", "behavior": "BehaviorAgent"}
LAT_MARGIN = 0.3   # m beyond both half-widths: counts as "in our path"


class StartDelay:
    """Hold the brake for START_DELAY s of sim time before the agent drives (the same for every agent):
    shifts when we reach traffic lights, i.e. the light phase we meet."""
    def __init__(self):
        self.delay, self.t0 = float(os.environ.get("START_DELAY", "0") or 0.0), None

    def holding(self, timestamp):
        if self.delay <= 0.0:
            return False
        if self.t0 is None:
            self.t0 = timestamp
        return timestamp - self.t0 < self.delay


class TickLogger:
    def __init__(self, tag):
        self.dir = ROOT / "runs" / (time.strftime("sr_%Y%m%d-%H%M%S") + f"_{tag}")
        self.dir.mkdir(parents=True, exist_ok=True)
        self._f = open(self.dir / "ticks.csv", "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(["t", "speed", "clearance", "n_obs", "nearest", "ttc", "ttc_actor", "tl", "tl_state"])
        self.tick, self.ready = 0, False
        self.tag, self.scenario = tag, os.environ.get("SR_VARIANT", "")
        self.cam, self.vw, self.cam_img = None, None, None   # optional chase camera (RECORD_CAM=1)
        self.view = bool(os.environ.get("RECORD_VIEW"))      # chase the CARLA window's view instead (no camera)
        self.wall_t0 = None                                  # wall clock at logger t = 0 (RECORD_VIEW pacing)
        self.min_clear, self.nearest = math.inf, None
        self.min_ttc, self.ttc_actor = math.inf, None

    def _build(self, hero):
        world = CarlaDataProvider.get_world()
        self.world = world
        self.dt = world.get_settings().fixed_delta_seconds or 0.05
        self.geo = rr.vehicle_geometry(hero)
        bb = hero.bounding_box
        self.cp = CollisionParams()
        self.cp.ego_length, self.cp.ego_width = 2.0 * bb.extent.x, 2.0 * bb.extent.y
        self.cp.rear_to_center = bb.location.x - self.geo["rear_offset"]
        self.obs = ObstacleTracker(world, hero.id, max_range=60.0)
        self.ready = True
        if os.environ.get("RECORD_CAM"):
            self._start_camera(world, hero)

    def _start_camera(self, world, hero):
        """Chase camera writing cam.mp4 (20 fps = one frame per sim tick, so video time = logger t)."""
        import carla
        import cv2
        bp = world.get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "1280")
        bp.set_attribute("image_size_y", "720")
        bp.set_attribute("fov", "90")
        tf = carla.Transform(carla.Location(x=-7.5, z=3.4), carla.Rotation(pitch=-15.0))
        self.cam = world.spawn_actor(bp, tf, attach_to=hero)
        self.cam.listen(lambda img: setattr(self, "cam_img", img))
        self.vw = cv2.VideoWriter(str(self.dir / "cam.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (1280, 720))

    def _frame(self, t, v, ttc, extra):
        import cv2
        import numpy as np
        img = self.cam_img
        if img is None:
            return
        f = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)[:, :, :3].copy()
        cv2.rectangle(f, (0, 0), (1280, 92), (0, 0, 0), -1)
        put = lambda txt, y, col=(255, 255, 255), sc=0.8: cv2.putText(f, txt, (16, y), cv2.FONT_HERSHEY_SIMPLEX, sc, col, 2, cv2.LINE_AA)
        put(f"{NAMES.get(self.tag, self.tag)}  |  {self.scenario}", 32, (255, 255, 255), 0.95)
        put(f"t {t:6.1f} s    {v * 3.6:5.1f} km/h" + (f"    {extra}" if extra else ""), 72)
        if ttc == ttc and ttc < 1e9:
            cv2.putText(f, f"TTC {ttc:4.1f} s", (1080, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (60, 60, 255) if ttc < 3.0 else (120, 220, 120), 2, cv2.LINE_AA)
        self.vw.write(f)

    def _ttc(self, actors, cx, cy, yaw, v):
        c, s = math.cos(yaw), math.sin(yaw)
        hw, hl = self.cp.ego_width / 2, self.cp.ego_length / 2
        best, who = math.inf, ""
        for a in actors.values():
            tf, av, ext = a.get_transform(), a.get_velocity(), a.bounding_box.extent
            ex, ey = tf.location.x - cx, tf.location.y - cy
            dx, dy = ex * c + ey * s, -ex * s + ey * c
            rel = math.radians(tf.rotation.yaw) - yaw
            ow = abs(ext.x * math.sin(rel)) + abs(ext.y * math.cos(rel))
            ol = abs(ext.x * math.cos(rel)) + abs(ext.y * math.sin(rel))
            if dx <= 0 or abs(dy) > hw + ow + LAT_MARGIN:
                continue
            closing = v - (av.x * c + av.y * s)
            if closing > 0.1:
                t = max(dx - hl - ol, 0.0) / closing
                if t < best:
                    best, who = t, a.type_id
        return best, who

    def step(self, hero, extra=""):
        if hero is None:
            return
        if not self.ready:
            self._build(hero)
        t = self.tick * self.dt
        self.tick += 1
        tf, vel = hero.get_transform(), hero.get_velocity()
        v = math.hypot(vel.x, vel.y)
        yaw = math.radians(tf.rotation.yaw)
        cx, cy = tf.location.x, tf.location.y
        rx, ry = cx + self.geo["rear_offset"] * math.cos(yaw), cy + self.geo["rear_offset"] * math.sin(yaw)
        obstacles = self.obs.update(t, cx, cy)
        clear, near, ttc, tact = float("nan"), "", float("nan"), ""
        if obstacles:
            actors = {a.id: a for a in self.world.get_actors([o.id for o in obstacles])}
            actors = {i: a for i, a in actors.items() if abs(a.get_location().z - tf.location.z) <= 4.0}
            obstacles = [o for o in obstacles if o.id in actors]
            if obstacles:
                clear, oid = min((min_clearance(self.cp, rx, ry, yaw, [o]), o.id) for o in obstacles)
                near = actors[oid].type_id
                if clear < self.min_clear:
                    self.min_clear, self.nearest = clear, f"{near}@{t:.1f}s"
                ttc, tact = self._ttc(actors, cx, cy, yaw, v)
                if ttc < self.min_ttc:
                    self.min_ttc, self.ttc_actor = ttc, f"{tact}@{t:.1f}s"
        tl = hero.get_traffic_light()
        tl_id, tl_state = (tl.id, str(hero.get_traffic_light_state()).split(".")[-1]) if tl is not None else ("", "")
        self._w.writerow([round(t, 3), round(v, 4), clear, len(obstacles), near,
                          (round(ttc, 3) if ttc < 1e9 else float("nan")), tact, tl_id, tl_state])
        if self.vw is not None:
            self._frame(t, v, ttc, extra)
        if self.view:
            self._view(hero, tf, t, v, ttc, extra)

    def _view(self, hero, tf, t, v, ttc, extra):
        """RECORD_VIEW: put the CARLA window's own view (the spectator) behind our car, write the HUD into the
        world with debug text, and pace the run at real time. No extra render pass (cameras froze this GPU);
        capture the window with the Windows Game Bar and make_clips.py aligns it from wall_t0."""
        import carla
        fwd = tf.get_forward_vector()
        loc = tf.location
        self.world.get_spectator().set_transform(carla.Transform(
            carla.Location(x=loc.x - 8.0 * fwd.x, y=loc.y - 8.0 * fwd.y, z=loc.z + 3.6),
            carla.Rotation(pitch=-15.0, yaw=tf.rotation.yaw)))
        dbg, life = self.world.debug, 2.5 * self.dt
        lines = [(f"{NAMES.get(self.tag, self.tag)}  {self.scenario}", carla.Color(255, 255, 255)),
                 (f"{v * 3.6:4.0f} km/h   {extra}", carla.Color(255, 255, 255))]
        if ttc == ttc and ttc < 1e9:
            lines.append((f"TTC {ttc:.1f} s", carla.Color(255, 60, 60) if ttc < 3.0 else carla.Color(120, 230, 120)))
        for k, (txt, col) in enumerate(lines):
            dbg.draw_string(carla.Location(x=loc.x, y=loc.y, z=loc.z + 3.2 - 0.45 * k), txt, draw_shadow=True,
                            color=col, life_time=life)
        now = time.time()
        if self.wall_t0 is None:
            self.wall_t0 = now - t
        lag = self.wall_t0 + t - now
        if lag > 0:
            time.sleep(lag)

    def close(self):
        try:
            if self.cam is not None:
                self.cam.stop()
                self.cam.destroy()
            if self.vw is not None:
                self.vw.release()
        except Exception as e:
            print("[TickLogger] camera close error:", e)
        try:
            self._f.close()
            (self.dir / "summary.json").write_text(json.dumps(dict(
                sim_time_s=round(self.tick * getattr(self, "dt", 0.05), 2),
                min_clearance_m=(round(self.min_clear, 2) if self.min_clear < 1e9 else None),
                nearest=self.nearest,
                min_ttc_s=(round(self.min_ttc, 2) if self.min_ttc < 1e9 else None),
                ttc_actor=self.ttc_actor, scenario=self.scenario, agent=self.tag, wall_t0=self.wall_t0), indent=1))
        except Exception as e:
            print("[TickLogger] close error:", e)
