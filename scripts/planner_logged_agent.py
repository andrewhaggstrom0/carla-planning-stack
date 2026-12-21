"""Our PlannerAgent plus the shared TickLogger, so its metrics come from the same code as the baselines'."""
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

from planner_agent import PlannerAgent
from sr_logger import TickLogger


class PlannerLoggedAgent(PlannerAgent):
    def setup(self, path_to_conf_file):
        super().setup(path_to_conf_file)
        self._mlog, self._mhero = TickLogger("planner"), None

    def run_step(self, input_data, timestamp):
        control = super().run_step(input_data, timestamp)
        if self._mhero is None:
            self._mhero = next((a for a in CarlaDataProvider.get_world().get_actors().filter("vehicle.*")
                                if a.attributes.get("role_name") == "hero"), None)
        self._mlog.step(self._mhero)
        return control

    def destroy(self):
        self._mlog.close()
        super().destroy()
