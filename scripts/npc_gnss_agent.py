"""SR's NPC agent (CARLA BasicAgent) with its camera swapped for GNSS, plus our per-tick logging."""
from srunner.autoagents.npc_agent import NpcAgent

from sr_logger import TickLogger


class NpcGnssAgent(NpcAgent):
    def setup(self, path_to_conf_file):
        super().setup(path_to_conf_file)
        self._log = TickLogger("npc")

    def sensors(self):
        return [{'type': 'sensor.other.gnss', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'id': 'GNSS'}]

    def run_step(self, input_data, timestamp):
        control = super().run_step(input_data, timestamp)
        if self._agent is not None:
            self._log.step(self._agent._vehicle)
        return control

    def destroy(self):
        self._log.close()
        super().destroy()
