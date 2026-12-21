"""CARLA's BehaviorAgent ('normal' profile: traffic lights, pedestrians, tailgating) as an SR route agent,
GNSS only, with our per-tick logging. The standard CARLA baseline."""
import carla
from agents.navigation.behavior_agent import BehaviorAgent
from srunner.autoagents.autonomous_agent import AutonomousAgent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

from sr_logger import StartDelay, TickLogger


class BehaviorGnssAgent(AutonomousAgent):
    def setup(self, path_to_conf_file):
        self._agent, self._hero = None, None
        self._log, self._delay = TickLogger("behavior"), StartDelay()

    def sensors(self):
        return [{'type': 'sensor.other.gnss', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'id': 'GNSS'}]

    def run_step(self, input_data, timestamp):
        if self._delay.holding(timestamp):
            return carla.VehicleControl(brake=1.0)
        if self._agent is None:
            hero = next((a for a in CarlaDataProvider.get_world().get_actors()
                         if a.attributes.get('role_name') == 'hero'), None)
            if hero is None:
                return carla.VehicleControl()
            self._hero, self._agent = hero, BehaviorAgent(hero, behavior="normal")
            plan, prev = [], None
            for tf, _ in self._global_plan_world_coord:
                wp = CarlaDataProvider.get_map().get_waypoint(tf.location)
                if prev is not None:
                    plan.extend(self._agent.trace_route(prev, wp))
                prev = wp
            self._agent.set_global_plan(plan)
            return carla.VehicleControl()
        control = self._agent.run_step()
        self._log.step(self._hero)
        return control

    def destroy(self):
        self._log.close()
