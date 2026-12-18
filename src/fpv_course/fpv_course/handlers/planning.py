from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class PlanningHandler(FlightStateHandler):
    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0)
        if not node.check_flight():
            return

        if node.replanning and node.time_in_state() < node.p["replan_delay"]:
            return

        if node.plan_path():
            node.state = FlightState.FOLLOWING_PATH
        elif node.time_in_state() > node.p["replan_timeout"]:
            node.abort(f"no path to P{node.target_index + 1}")
