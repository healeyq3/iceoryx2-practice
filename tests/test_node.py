"""The node contract (larry.node): abstract/final, checked at definition and construction."""

from dataclasses import dataclass
from typing import final, override

import pytest

from larry.clock import Time
from larry.messages import Distance
from larry.node import AbstractNode
from larry.nodes.emergency_brake import EmergencyBrake
from larry.nodes.emergency_brake import Inputs as BrakeInputs
from larry.nodes.emergency_brake import Outputs as BrakeOutputs
from larry.registry import register


def test_port_types_come_from_the_type_arguments() -> None:
    assert EmergencyBrake.inputs is BrakeInputs and EmergencyBrake.outputs is BrakeOutputs


def test_nodes_are_slotted_value_objects() -> None:
    brake = EmergencyBrake()
    assert brake == EmergencyBrake() and brake != EmergencyBrake(threshold_m=1.0)
    with pytest.raises(AttributeError):
        brake.threshold_m = 1.0  # type: ignore[misc]  # frozen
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


