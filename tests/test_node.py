"""The node contract (larry.node): abstract/final, checked at definition and construction."""

from dataclasses import dataclass
from typing import final, override

import pytest

from larry.clock import NS_PER_S, Time
from larry.messages import BrakeCommand, Distance, DistanceEvent, Header
from larry.node import AbstractNode
from larry.nodes.emergency_brake import EmergencyBrake
from larry.nodes.emergency_brake import Inputs as BrakeInputs
from larry.nodes.emergency_brake import Outputs as BrakeOutputs
from larry.nodes.emergency_brake import State as BrakeState
from larry.registry import register


def test_port_types_come_from_the_type_arguments() -> None:
    assert EmergencyBrake.inputs is BrakeInputs and EmergencyBrake.outputs is BrakeOutputs


def test_nodes_are_slotted_value_objects() -> None:
    brake = EmergencyBrake()
    assert brake == EmergencyBrake() and brake != EmergencyBrake(threshold_m=1.0)
    with pytest.raises(AttributeError):
        brake.threshold_m = 1.0  # pyright: ignore[reportAttributeAccessIssue]  # frozen: the point of the test
    assert not hasattr(brake, "__dict__")  # slots: no ad-hoc attributes


def test_missing_abstract_method_fails_at_construction() -> None:
    @dataclass(frozen=True, slots=True)
    class NoStep(AbstractNode[None, BrakeInputs, BrakeOutputs]):  # pyright: ignore  # deliberately incomplete
        name: str = "no_step"

        @override
        def init(self) -> None:
            return None

    with pytest.raises(TypeError, match="abstract method 'step'"):
        NoStep()  # pyright: ignore[reportAbstractUsage]


def test_missing_name_field_fails_at_construction() -> None:
    @final
    @dataclass(frozen=True, slots=True)
    class Nameless(AbstractNode[None, BrakeInputs, BrakeOutputs]):  # pyright: ignore  # deliberately nameless
        gain: float = 1.0

        @override
        def init(self) -> None:
            return None

        @override
        def step(self, state: None, _inputs: BrakeInputs, _t: Time, /) -> tuple[None, BrakeOutputs]:
            return state, BrakeOutputs()

    with pytest.raises(TypeError, match="must declare a `name: str` field"):
        Nameless()


def test_malformed_ports_fail_when_the_class_is_defined() -> None:
    @dataclass(frozen=True)
    class BadOutputs:
        x: tuple[Distance, ...] = ()  # no port annotation

    with pytest.raises(TypeError, match="needs exactly one port annotation"):

        @final
        @dataclass(frozen=True, slots=True)
        class Broken(AbstractNode[None, BrakeInputs, BadOutputs]):  # pyright: ignore[reportUnusedClass]
            name: str = "broken"

            @override
            def init(self) -> None:
                return None

            @override
            def step(self, state: None, _inputs: BrakeInputs, _t: Time, /) -> tuple[None, BadOutputs]:
                return state, BadOutputs()


def test_registry_rejects_non_nodes() -> None:
    @dataclass(frozen=True)
    class NotANode:
        name: str = "x"

    with pytest.raises(TypeError, match="must subclass AbstractNode"):
        register("test.not_a_node")(NotANode)  # pyright: ignore[reportArgumentType]


# --- E-12: the brake rejects stale samples -------------------------------------------


def brake_step(sample_age_s: float) -> tuple[BrakeCommand, ...]:
    t = 10 * NS_PER_S
    sample = Distance(header=Header(stamp_ns=t - int(sample_age_s * NS_PER_S)), distance_in_meters=1.0)
    _, out = EmergencyBrake(max_age_s=0.25).step(BrakeState(), BrakeInputs((sample,), (DistanceEvent.OBSTACLE_TOO_CLOSE,)), t)
    return out.brake


def test_brake_acts_on_fresh_samples() -> None:
    assert [b.engaged for b in brake_step(0.1)] == [True]
    assert [b.engaged for b in brake_step(-0.05)] == [True]  # stamped just after t (free-running)


def test_brake_ignores_stale_samples() -> None:
    assert brake_step(0.3) == ()


