"""Step 2: ports, runners, and transports.

The central claim: node code is independent of the transport. The same
lockstep run on the in-memory transport and on iceoryx2 must give identical
tick records (inputs and outputs, every node, every tick).
"""

import itertools
import time
from dataclasses import dataclass
from typing import Annotated, Any

import iceoryx2 as iox2
import pytest

from pathlib import Path

from larry.config import load
from larry.clock import NS_PER_S, ManualClock
from larry.messages import Distance, DistanceEvent
from larry.ports import AbstractTransport, EventIn, EventOut, StreamIn, StreamOut, input_ports
from larry.runtime import TickRecord, TickSync, run_lockstep, run_node
from larry.transports.iox import IoxLockstepTransport, IoxTransport
from larry.transports.memory import Bus
from larry.transports.zeromq import Network

PERIOD = NS_PER_S // 10
BASE = Path(__file__).resolve().parents[1] / "configs" / "larry.toml"
_unique = itertools.count()


def memory_transports() -> Any:
    bus = Bus()
    return lambda name: bus.transport(name)


def iox_transports() -> Any:
    # Unique node names per test; Local services are per process.
    return lambda name: IoxTransport(f"{name}_{next(_unique)}", iox2.ServiceType.Local)


def iox_lockstep_transports() -> Any:
    # Across processes (larry.cosim), here in one: tick-tagged samples and end-of-tick markers.
    namespace = f"test_{next(_unique)}/"
    return lambda name: IoxLockstepTransport(name, namespace, iox2.ServiceType.Local)


def zmq_transports() -> Any:
    net = Network(lockstep=True)  # fresh temp dir of ipc:// endpoints per test
    return lambda name: net.transport(name)


TRANSPORTS = {
    "memory": memory_transports,
    "iceoryx2": iox_transports,
    "iceoryx2-lockstep": iox_lockstep_transports,
    "zmq": zmq_transports,
}


def lockstep_trace(make: Any, ticks: int = 100, seed: int = 0) -> list[TickRecord]:
    instances = load(BASE, override={"nodes": {"ultrasonic_sensor": {"params": {"seed": seed}}}}).graph.instances
    trace: list[TickRecord] = []
    run_lockstep([(i, make(i.name)) for i in instances], ManualClock(), PERIOD, ticks, on_tick=trace.append)
    return trace


def brake_records(trace: list[TickRecord]) -> list[TickRecord]:
    return [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]


@pytest.mark.parametrize("kind", TRANSPORTS)
def test_lockstep_brakes_once_after_obstacle_gets_close(kind: str) -> None:
    trace = lockstep_trace(TRANSPORTS[kind]())
    [rec] = brake_records(trace)
    [cmd] = rec.outputs.brake
    assert cmd.engaged and cmd.distance_in_meters < 5.0
    # Obstacle crosses 5 m at t = 7.5 s. Sensor signals at that tick; the brake
    # sees it one tick later (Jacobi form: inputs are y^{k-1}).
    assert 75 <= rec.k <= 78


@pytest.mark.parametrize("kind", ["iceoryx2", "iceoryx2-lockstep", "zmq"])
def test_transports_give_identical_traces(kind: str) -> None:
    reference = lockstep_trace(TRANSPORTS["memory"]())
    other = lockstep_trace(TRANSPORTS[kind]())
    assert len(reference) == len(other) == 200
    for ra, rb in zip(reference, other):
        assert ra == rb, f"{kind} diverged at k={ra.k} node={ra.node}"


def test_lockstep_is_deterministic_and_seed_matters() -> None:
    assert lockstep_trace(memory_transports()) == lockstep_trace(memory_transports())
    assert lockstep_trace(memory_transports(), seed=1) != lockstep_trace(memory_transports(), seed=0)


def test_lockstep_is_fast() -> None:
    t0 = time.monotonic()
    lockstep_trace(memory_transports(), ticks=1000)  # 100 s of robot time
    assert time.monotonic() - t0 < 2.0


# --- port semantics: each transport must behave the same ------------------------

SERVICE = "semantics_probe"


@dataclass(frozen=True)
class ProbeIn:
    msgs: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=3, service=SERVICE)]
    events: Annotated[tuple[DistanceEvent, ...], EventIn(DistanceEvent, service=SERVICE + "_events")]


@pytest.mark.parametrize("kind", TRANSPORTS)
def test_stream_depth_drops_oldest_and_events_collapse(kind: str) -> None:
    make = TRANSPORTS[kind]()
    rx: AbstractTransport = make("rx")
    tx: AbstractTransport = make("tx")
    ports = input_ports(ProbeIn)
    reader = rx.stream_reader(ports["msgs"])  # pyright: ignore[reportArgumentType]
    events = rx.event_reader(ports["events"])  # pyright: ignore[reportArgumentType]
    writer = tx.stream_writer(StreamOut(Distance, service=SERVICE))
    notifier = tx.event_writer(EventOut(DistanceEvent, service=SERVICE + "_events"))

    # Step through ticks the way a lockstep runner does, so the same test covers
    # synchronous (memory, iceoryx2) and asynchronous (zmq) transports.
    def end_tick() -> None:
        if isinstance(tx, TickSync):
            tx.end_tick()

    if isinstance(rx, TickSync):
        rx.ready()
    assert reader.take() == () and events.take() == ()  # tick 0: nothing yet

    for i in range(5):
        writer.write(Distance(distance_in_meters=float(i)))
    for e in (7, 3, 7, 7):
        notifier.write(e)
    end_tick()

    assert [d.distance_in_meters for d in reader.take()] == [2.0, 3.0, 4.0]  # oldest dropped
    assert events.take() == (3, 7)  # collapsed and sorted
    end_tick()
    assert reader.take() == ()
    assert events.take() == ()


def test_reader_copies_survive_publisher() -> None:
    make = iox_transports()
    rx, tx = make("rx"), make("tx")
    reader = rx.stream_reader(StreamIn(Distance, service="copy_probe"))
    writer = tx.stream_writer(StreamOut(Distance, service="copy_probe"))
    writer.write(Distance(distance_in_meters=1.5))
    [msg] = reader.take()  # take while the publisher lives (see larry.transports.iox)
    del writer, tx  # drop the publisher and its node, and with them the shared memory
    assert msg == Distance(distance_in_meters=1.5)  # owned copy: still valid


def test_port_declaration_errors_are_caught() -> None:
    @dataclass(frozen=True)
    class Bad:
        x: tuple[Distance, ...]  # no port annotation

    with pytest.raises(TypeError, match="needs exactly one port annotation"):
        input_ports(Bad)


def test_run_node_free_running_on_manual_clock() -> None:
    trace: list[TickRecord] = []
    sensor = load(BASE).graph.instance("ultrasonic_sensor")
    run_node(sensor, memory_transports()("s"), ManualClock(), PERIOD, max_ticks=10, on_tick=trace.append)
    assert [r.t for r in trace] == [k * PERIOD for k in range(10)]



def test_zmq_rejects_wrong_payload_type() -> None:
    from larry.messages import Position

    make = zmq_transports()
    rx, tx = make("rx"), make("tx")
    reader = rx.stream_reader(StreamIn(Position, service="typed"))
    writer = tx.stream_writer(StreamOut(Distance, service="typed"))  # same service, other type
    assert isinstance(tx, TickSync)
    tx.ready()
    reader.take()
    writer.write(Distance(distance_in_meters=1.0))
    tx.end_tick()
    with pytest.raises(TypeError, match="expected b'larry::Position'"):
        reader.take()


def test_zmq_allows_one_writer_per_service() -> None:
    make = zmq_transports()
    make("a").stream_writer(StreamOut(Distance, service="solo"))
    with pytest.raises(RuntimeError, match="one bind per endpoint"):
        make("b").stream_writer(StreamOut(Distance, service="solo"))
