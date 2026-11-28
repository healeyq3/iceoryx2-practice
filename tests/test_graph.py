"""Step 3b: the graph catches wiring mistakes at construction time."""

from dataclasses import dataclass
from typing import Annotated, final, override

import pytest

from pathlib import Path

from larry.config import load
from larry.clock import ManualClock, Time
from larry.graph import Event, Graph, GraphError, Instance, Stream
from larry.messages import BrakeCommand, Distance, DistanceEvent, Header, HealthEvent, Position
from larry.nodes.emergency_brake import EmergencyBrake
from larry.node import AbstractNode
from larry.nodes import ultrasonic_sensor as sensor
from larry.nodes.ultrasonic_sensor import UltrasonicSensor
from larry.ports import StreamOut
from larry.runtime import TickRecord, run_lockstep
from larry.transports.memory import Bus

BASE = Path(__file__).resolve().parents[1] / "configs" / "larry.toml"
SYSTEM = load(BASE).graph
SENSOR = {"distance": "distance_to_obstacle", "alarms": "distance_alarms"}
BRAKE = {**SENSOR, "brake": "emergency_brake"}


def build(services: dict[str, Stream | Event] | None = None, *instances: Instance) -> Graph:
    return Graph(services if services is not None else dict(SYSTEM.services), instances)


def test_system_graph_is_valid() -> None:
    g = SYSTEM
    assert [i.name for i in g.instances] == ["ultrasonic_sensor", "emergency_brake"]
    assert g.instance("emergency_brake").inputs["distance"].service == "distance_to_obstacle"


def test_unwired_port() -> None:
    with pytest.raises(GraphError, match=r"ultrasonic_sensor\.alarms: port is not wired"):
        build(None, Instance(UltrasonicSensor(), {"distance": "distance_to_obstacle"}))


def test_wiring_for_unknown_port() -> None:
    with pytest.raises(GraphError, match=r"unknown ports \['speed'\]"):
        build(None, Instance(UltrasonicSensor(), {**SENSOR, "speed": "distance_to_obstacle"}))


def test_unknown_service_typo() -> None:
    with pytest.raises(GraphError, match="unknown service 'distance_to_obstacel'"):
        build(None, Instance(UltrasonicSensor(), {**SENSOR, "distance": "distance_to_obstacel"}))


def test_stream_port_on_event_service() -> None:
    with pytest.raises(GraphError, match="stream port wired to event service"):
        build(None, Instance(UltrasonicSensor(), {**SENSOR, "distance": "distance_alarms"}))


def test_payload_type_mismatch() -> None:
    services = {**SYSTEM.services, "distance_to_obstacle": Stream(Position)}
    with pytest.raises(GraphError, match="port type Distance != service 'distance_to_obstacle' type Position"):
        build(services, Instance(UltrasonicSensor(), SENSOR))


def test_event_enum_mismatch() -> None:
    services = {**SYSTEM.services, "distance_alarms": Event(HealthEvent)}
    with pytest.raises(GraphError, match="port type DistanceEvent != service 'distance_alarms' type HealthEvent"):
        build(services, Instance(UltrasonicSensor(), SENSOR))


def test_two_writers() -> None:
    with pytest.raises(GraphError, match="'distance_to_obstacle' has 2 writers"):
        build(
            None,
            Instance(UltrasonicSensor(), SENSOR),
            Instance(UltrasonicSensor(name="sensor_2"), SENSOR),
        )


def test_reader_without_writer() -> None:
    with pytest.raises(GraphError, match="read by .* but nothing writes it"):
        build(None, Instance(EmergencyBrake(), BRAKE))


def test_duplicate_names() -> None:
    with pytest.raises(GraphError, match="duplicate instance names"):
        build(None, Instance(UltrasonicSensor(), SENSOR), Instance(UltrasonicSensor(), SENSOR))


# --- replace: swap a node for an adapter (the sim/replay mechanism) -------------


@dataclass(frozen=True)
class _WrongOutputs:
    distance: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    alarms: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()  # deliberately a stream, not an event


@final
@dataclass(frozen=True, slots=True)
class WallAtTwoMeters(AbstractNode[None, sensor.Inputs, sensor.Outputs]):
    """Stand-in for the sensor: a wall that is always 2 m away."""

    name: str = "ultrasonic_sensor"

    @override
    def init(self) -> None:
        return None

    @override
    def step(self, state: None, _inputs: sensor.Inputs, t: Time, /) -> tuple[None, sensor.Outputs]:
        wall = Distance(header=Header(stamp_ns=t), distance_in_meters=2.0)
        return state, sensor.Outputs(distance=(wall,), alarms=(DistanceEvent.OBSTACLE_TOO_CLOSE,))


@final
@dataclass(frozen=True, slots=True)
class WrongKindSensor(AbstractNode[None, sensor.Inputs, _WrongOutputs]):
    name: str = "ultrasonic_sensor"

    @override
    def init(self) -> None:
        return None

    @override
    def step(self, state: None, _inputs: sensor.Inputs, _t: Time, /) -> tuple[None, _WrongOutputs]:
        return state, _WrongOutputs()


def test_replace_swaps_node_without_touching_others() -> None:
    g = SYSTEM.replace("ultrasonic_sensor", Instance(WallAtTwoMeters(), SENSOR))
    bus = Bus()
    trace: list[TickRecord] = []
    run_lockstep([(i, bus.transport(i.name)) for i in g.instances], ManualClock(), 10**8, 3, on_tick=trace.append)
    [brake] = [r.outputs.brake for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    [rec] = [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    assert brake == (BrakeCommand(header=Header(stamp_ns=rec.t), engaged=True, distance_in_meters=2.0),)


def test_replacement_is_validated() -> None:
    with pytest.raises(GraphError, match="stream port wired to event service"):
        SYSTEM.replace("ultrasonic_sensor", Instance(WrongKindSensor(), SENSOR))
