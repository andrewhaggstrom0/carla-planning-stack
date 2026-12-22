"""Our PlannerAgent plus the shared TickLogger, so its metrics come from the same code as the baselines'."""
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

from planner_agent import PlannerAgent
from sr_logger import StartDelay, TickLogger


class PlannerLoggedAgent(PlannerAgent):
    def setup(self, path_to_conf_file):
        super().setup(path_to_conf_file)
        self._mlog, self._mhero, self._delay = TickLogger("planner"), None, StartDelay()

    def run_step(self, input_data, timestamp):
        if self._delay.holding(timestamp):
            return carla.VehicleControl(brake=1.0)
        control = super().run_step(input_data, timestamp)
        if self._mhero is None:
            self._mhero = next((a for a in CarlaDataProvider.get_world().get_actors().filter("vehicle.*")
                                if a.attributes.get("role_name") == "hero"), None)
        fsm = getattr(getattr(self, "tracker", None), "fsm", None)
        self._mlog.step(self._mhero, f"behavior: {fsm.state.value}" if fsm is not None else "")
        return control

    def destroy(self):
        self._mlog.close()
        super().destroy()
