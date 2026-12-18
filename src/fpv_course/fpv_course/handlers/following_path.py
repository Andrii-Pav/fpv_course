from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class FollowingPathHandler(FlightStateHandler):
    def handle(self, node: "MissionNode") -> None:
        if not node.check_flight():
            return

        if node.path_blocked():
            node.publish_velocity(0.0, 0.0)
            node.replanning = True
            node.state = FlightState.PLANNING
            return

        if node.now() - node.segment_since > node.p["segment_timeout"]:
            node.abort(f"segment timeout to P{node.target_index + 1}")
            return

        x, y, _, _ = node.pose()
        vx, vy, reached = node.follower.command(x, y)
        node.publish_velocity(vx, vy)
        if reached:
            node.state = FlightState.POINT_REACHED
