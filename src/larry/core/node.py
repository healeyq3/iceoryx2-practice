"""The node contract: a pure step function with declared ports and triggers.

    (state', outputs) = node.step(state, inputs, activation)

A node is a final, frozen dataclass that subclasses `AbstractNode`, naming its
state, inputs, and outputs types once:

    @register("safety.emergency_brake")
    @final
    @dataclass(frozen=True, slots=True)
    class EmergencyBrake(AbstractNode[State, Inputs, Outputs]):
        threshold_m: float = 5.0        # parameters: set from configuration
        timeout_ns: int = 250 * MS
        name: str = "emergency_brake"   # the instance name (config sets it)

        @override
        def init(self) -> State: ...

        @override
        def triggers(self) -> Triggers:     # kinds here, numbers from parameters
            return (OnWrite("distance"), Deadline("distance", self.timeout_ns))

        @override
        def step(self, state: State, inputs: Inputs, act: Activation, /) -> tuple[State, Outputs]: ...

`Inputs`/`Outputs` are dataclasses whose fields declare ports (larry.core.ports).
`act` says when (act.t) and why (act.causes) the node steps (larry.core.triggers).
A node never touches a transport, a clock, or a service name.
"""

import abc
import dataclasses
from typing import Any, ClassVar, TypeVar, get_args

from larry.core.abstract import Module
from larry.core.ports import input_ports, output_ports, wake_at_field
from larry.core.triggers import Activation, Deadline, OnWrite, Triggers


class AbstractNode[S, I, O](Module, abc.ABC):
    """Implementations are final and immutable: all mutable state goes in S and
    is passed through `step`. Parameters (thresholds, periods) are fields.

    `step` parameters are positional-only (`/`), so their names are not part of
    the contract: a node that ignores one names it `_inputs` or `_act`.
    """

    __slots__ = ()

    # Abstract attribute: every final node declares `name: str` as a field.
    # basedpyright checks this statically for @final classes; __check_init__ at runtime.
    name: str

    # Set from the type arguments when a subclass is defined:
    # class X(AbstractNode[State, Inputs, Outputs]) -> X.inputs = Inputs, X.outputs = Outputs.
    inputs: ClassVar[type[Any]]
    outputs: ClassVar[type[Any]]

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        for base in cls.__dict__.get("__orig_bases__", ()):
            args = get_args(base)
            if len(args) == 3 and not any(isinstance(a, TypeVar) for a in args[1:]):
                cls.inputs, cls.outputs = args[1], args[2]
                # Malformed port declarations fail here, when the module is imported.
                _ = input_ports(cls.inputs)
                _ = output_ports(cls.outputs)
                _ = wake_at_field(cls.outputs)

    def __check_init__(self) -> None:
        cls = type(self)
        if "inputs" not in vars(cls):
            raise TypeError(f"{cls.__name__} must subclass AbstractNode[State, Inputs, Outputs] with concrete types")
        if not any(f.name == "name" for f in dataclasses.fields(self)):  # pyright: ignore[reportArgumentType]
            raise TypeError(f"{cls.__name__} must declare a `name: str` field")
        if not self.name:
            raise TypeError(f"{cls.__name__}.name must be a non-empty string")
        ports = set(input_ports(cls.inputs))
        for tr in self.triggers():
            match tr:
                case OnWrite(port=port) | Deadline(port=port) if port not in ports:
                    raise TypeError(f"{cls.__name__}: trigger {tr} names unknown input {port!r}; inputs are {sorted(ports)}")
                case _:
                    pass

    @abc.abstractmethod
    def init(self) -> S:
        """The state before the first step."""

    @abc.abstractmethod
    def triggers(self) -> Triggers:
        """What makes this node step (larry.core.triggers). Every node also steps once at the start."""

    @abc.abstractmethod
    def step(self, state: S, inputs: I, act: Activation, /) -> tuple[S, O]: ...
