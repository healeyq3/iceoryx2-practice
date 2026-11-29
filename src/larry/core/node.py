"""The node contract: a deterministic step with declared ports and triggers.

    outputs = node.step(inputs, activation)        # the node updates its own state

A node is a final dataclass that subclasses `AbstractNode`, naming its inputs
and outputs types once. Parameters are init fields (config sets them); state
is fields with `init=False` (config cannot set them):

    @register("safety.emergency_brake")
    @final
    @dataclass(slots=True)
    class EmergencyBrake(AbstractNode[Inputs, Outputs]):
        threshold_m: float = 5.0                    # parameters: set from configuration
        timeout_s: float = 0.25
        name: str = "emergency_brake"               # the instance name (config sets it)
        engaged: bool = field(default=False, init=False)   # state: changed by step

        @override
        def triggers(self) -> Triggers:     # kinds here, numbers from parameters
            return (OnWrite("distance"), Deadline("distance", seconds(self.timeout_s)))

        @override
        def step(self, inputs: Inputs, act: Activation, /) -> Outputs: ...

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


class AbstractNode[I, O](Module, abc.ABC):
    """The base of every node. I is the Inputs dataclass, O the Outputs dataclass.

    Implementations are final dataclasses. Parameters (thresholds, periods) are
    init fields: the config sets them, and `step` only reads them. State is
    fields with `init=False`: the node starts with their defaults, and `step`
    changes them.

    Determinism: the outputs of a step, and the state after it, depend only on
    the parameters and on the (inputs, act) of every step since construction.
    So replay (larry.record.replay) builds a fresh node and steps it on the
    recorded inputs, and gets the recorded outputs.

    One node object serves one run: the graph holds only the recipe
    (larry.system.graph.Instance), and each runner and each replay makes its
    own node with `Instance.make()`.

    `step` parameters are positional-only (`/`), so their names are not part of
    the contract: a node that ignores one names it `_inputs` or `_act`.
    """

    __slots__ = ()

    # Abstract attribute: every final node declares `name: str` as a field.
    # basedpyright checks this statically for @final classes; __check_init__ at runtime.
    name: str
    """The instance name. The config sets it from the node's table key; it names the runner and the recording."""

    # Set from the type arguments when a subclass is defined:
    # class X(AbstractNode[Inputs, Outputs]) -> X.inputs = Inputs, X.outputs = Outputs.
    inputs: ClassVar[type[Any]]
    outputs: ClassVar[type[Any]]

    def __init_subclass__(cls, **kwargs: Any) -> None:
        """Read `inputs` and `outputs` off the type arguments, and check their port fields."""
        super().__init_subclass__(**kwargs)
        for base in cls.__dict__.get("__orig_bases__", ()):
            args = get_args(base)
            if len(args) == 2 and not any(isinstance(a, TypeVar) for a in args):
                cls.inputs, cls.outputs = args
                # Malformed port declarations fail here, when the module is imported.
                _ = input_ports(cls.inputs)
                _ = output_ports(cls.outputs)
                _ = wake_at_field(cls.outputs)

    def __check_init__(self) -> None:
        """Check the instance: concrete type arguments, a non-empty `name`, and triggers on declared inputs."""
        cls = type(self)
        if "inputs" not in vars(cls):
            raise TypeError(f"{cls.__name__} must subclass AbstractNode[Inputs, Outputs] with concrete types")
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
    def triggers(self) -> Triggers:
        """What makes this node step (larry.core.triggers). Every node also steps once at the start.

        Called at construction (to check the ports) and once per run, by the owner
        of time (`Schedule.of`). Return the trigger kinds in code; take the numbers
        from the node's parameters.
        """

    @abc.abstractmethod
    def step(self, inputs: I, act: Activation, /) -> O:
        """One step: update the node's state and return its outputs.

        The runner calls it when `act` is due. It must be deterministic and free of
        side effects outside the node: no clock, no I/O, and randomness only when
        seeded from the parameters, the state, or `act.t`.
        `inputs` holds what arrived since this node's previous step; `act.t` is
        the only time. The outputs are written after the step, stamped `act.t`.
        """
