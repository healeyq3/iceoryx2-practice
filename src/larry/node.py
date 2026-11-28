"""The node contract: a step function with declared ports.

    (state', outputs) = node.step(state, inputs, t)

A node is a final, frozen dataclass that subclasses `AbstractNode`, naming its
state, inputs, and outputs types once:

    @register("safety.emergency_brake")
    @final
    @dataclass(frozen=True, slots=True)
    class EmergencyBrake(AbstractNode[State, Inputs, Outputs]):
        threshold_m: float = 5.0        # parameters: set from configuration
        name: str = "emergency_brake"   # the instance name (config sets it)

        @override
        def init(self) -> State: ...

        @override
        def step(self, state: State, inputs: Inputs, _t: Time, /) -> tuple[State, Outputs]: ...

`Inputs`/`Outputs` are dataclasses whose fields declare ports (larry.ports).
A node never touches a transport, a clock, or a service name.
"""

import abc
import dataclasses
from typing import Any, ClassVar, TypeVar, get_args

from larry.abstract import Module
from larry.clock import Time
from larry.ports import input_ports, output_ports


class AbstractNode[S, I, O](Module, abc.ABC):
    """Implementations are final and immutable: all mutable state goes in S and
    is passed through `step`. Parameters (thresholds, seeds) are fields.

    `step` parameters are positional-only (`/`), so their names are not part of
    the contract: a node that ignores one names it `_t` or `_inputs` (as in
    Rust, where parameter names are never part of a signature).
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
                input_ports(cls.inputs)
                output_ports(cls.outputs)

    def __check_init__(self) -> None:
        cls = type(self)
        if not hasattr(cls, "inputs"):
            raise TypeError(f"{cls.__name__} must subclass AbstractNode[State, Inputs, Outputs] with concrete types")
        if not any(f.name == "name" for f in dataclasses.fields(self)):  # pyright: ignore[reportArgumentType]
            raise TypeError(f"{cls.__name__} must declare a `name: str` field")
        if not isinstance(self.name, str) or not self.name:
            raise TypeError(f"{cls.__name__}.name must be a non-empty string, got {self.name!r}")

    @abc.abstractmethod
    def init(self) -> S: ...

    @abc.abstractmethod
    def step(self, state: S, inputs: I, t: Time, /) -> tuple[S, O]: ...
