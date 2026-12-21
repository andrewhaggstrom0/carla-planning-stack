"""ScenarioRunner's NPC agent with its camera swapped for GNSS (no rendering, supported by the wrapper)."""
from srunner.autoagents.npc_agent import NpcAgent


class NpcGnssAgent(NpcAgent):
    def sensors(self):
        return [{'type': 'sensor.other.gnss', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'id': 'GNSS'}]
