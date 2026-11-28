"""Larry's graph: every service, every node instance, and their wiring.

This is the one place that names services. To change what talks to what, or
to swap a node for a sim/replay adapter (`Graph.replace`), change it here;
node code does not change.

Service names are portable across transports: no "/" (ZMQ ipc:// endpoints
are file paths), and stream and event services have distinct names.
"""

from larry.graph import Event, Graph, Instance, Stream
from larry.messages import BrakeCommand, Distance, DistanceEvent
from larry.nodes.emergency_brake import EmergencyBrake
from larry.nodes.ultrasonic_sensor import UltrasonicSensor

SERVICES = {
    "distance_to_obstacle": Stream(Distance),
    "distance_alarms": Event(DistanceEvent),
    "emergency_brake": Stream(BrakeCommand),
}


def graph(*, seed: int = 0, threshold_m: float = 5.0) -> Graph:
    return Graph(
        SERVICES,
        (
            Instance(
                UltrasonicSensor(seed=seed, threshold_m=threshold_m),
                {"distance": "distance_to_obstacle", "alarms": "distance_alarms"},
            ),
            Instance(
                EmergencyBrake(threshold_m=threshold_m),
                {"distance": "distance_to_obstacle", "alarms": "distance_alarms", "brake": "emergency_brake"},
            ),
        ),
    )
