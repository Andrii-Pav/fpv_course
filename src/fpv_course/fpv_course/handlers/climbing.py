from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class ClimbingHandler(FlightStateHandler):
    def handle(self, node: "MissionNode") -> None:
        if not node.check_flight():
            return

        altitude = node.pose()[2]
        if altitude >= 0.9 * node.TAKEOFF_ALTITUDE:
            node.get_logger().info(f"Takeoff altitude reached: {altitude:.2f} m")
            node.segment_since = node.now()
            node.state = FlightState.PLANNING
        elif node.time_in_state() > node.p["takeoff_timeout"]:
            node.abort("takeoff timeout")
