"""CarlaSession: connect, put the world in deterministic sync mode, and always clean up."""
from __future__ import annotations

import os
import random

import carla


class CarlaSession:
    def __init__(self, cfg):
        self.cfg = cfg
        self.client = None
        self.world = None
        self.map = None
        self.tm = None
        self._original_settings = None
        self._actors: list[carla.Actor] = []

    # ---- lifecycle -------------------------------------------------------
    def __enter__(self) -> "CarlaSession":
        s, w = self.cfg.server, self.cfg.world
        self.client = carla.Client(s.host, s.port)
        self.client.set_timeout(s.timeout)

        world = self.client.get_world()
        if not world.get_map().name.split("/")[-1].startswith(w.town):
            world = self.client.load_world(w.town)
        self.world = world
        self.map = world.get_map()

        self._original_settings = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = w.fixed_delta_seconds
        settings.no_rendering_mode = w.no_rendering
        world.apply_settings(settings)

        # CARLA hosts a Traffic Manager inside the first client process that asks for a port; a host that
        # exited (e.g. a ScenarioRunner run) can leave the port stale, and autopilot cars then never move.
        # CARLA_TM_PORT lets every process host a fresh one (run_route sets it per process).
        self.tm_port = int(os.environ.get("CARLA_TM_PORT", s.tm_port))
        self.tm = self.client.get_trafficmanager(self.tm_port)
        self.tm.set_synchronous_mode(True)
        self.tm.set_random_device_seed(w.seed)
        random.seed(w.seed)

        self.world.tick()  # settle into sync mode before anything spawns
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        # Order matters (learned in step 1): release TM -> tick -> async -> destroy.
        for a in self._actors:
            if isinstance(a, carla.Vehicle):
                try:
                    a.set_autopilot(False, self.tm_port)
                except RuntimeError:
                    pass
        try:
            self.world.tick()
        except RuntimeError:
            pass
        if self._original_settings is not None:
            self.world.apply_settings(self._original_settings)
        if self.tm is not None:
            self.tm.set_synchronous_mode(False)
        if self._actors:
            self.client.apply_batch_sync(
                [carla.command.DestroyActor(a.id) for a in self._actors])
        self._actors.clear()
        return False  # never swallow the original exception

    # ---- helpers ---------------------------------------------------------
    def tick(self) -> int:
        return self.world.tick()

    def spawn_ego(self) -> carla.Vehicle:
        e = self.cfg.ego
        bp = self.world.get_blueprint_library().find(e.blueprint)
        bp.set_attribute("role_name", "hero")  # convention ScenarioRunner looks for
        spawn = self.map.get_spawn_points()[e.spawn_index]
        ego = self.world.try_spawn_actor(bp, spawn)
        if ego is None:
            raise RuntimeError(f"spawn point {e.spawn_index} is blocked")
        self._actors.append(ego)
        self.world.tick()  # let the actor appear before anyone queries it
        return ego
