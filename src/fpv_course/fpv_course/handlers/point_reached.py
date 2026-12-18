from typing import TYPE_CHECKING

from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class PointReachedHandler(FlightStateHandler):
    def handle(self, node: "MissionNode") -> None:
        node.publish_velocity(0.0, 0.0)
        if not node.check_flight():
            return

        if node.time_in_state() >= node.p["point_hold_time"]:
            node.finish_point()
