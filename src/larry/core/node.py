"""The node contract: a deterministic step with declared ports and triggers.

    outputs = node.step(inputs, activation)        # the node updates its own state

A node is a final dataclass that subclasses `AbstractNode`, naming its
params, inputs and outputs types once. Its only init fields are `name` and
`params`; every other field is state, with `init=False`:

    @final
    @dataclass(frozen=True, slots=True)
    class Params:                                   # frozen: step cannot change a param
        threshold_m: float = 5.0
        timeout_s: float = 0.25

    @register("safety.emergency_brake")
    @final
    @dataclass(slots=True)
    class EmergencyBrake(AbstractNode[Params, Inputs, Outputs]):
        name: str = "emergency_brake"               # the instance name (config sets it)
        params: Params = field(default_factory=Params)       # config sets it
        engaged: bool = field(default=False, init=False)     # state: changed by step

        @override
        def triggers(self) -> Triggers:     # kinds here, numbers from params
            return (OnWrite("distance"), Deadline("distance", ns_from_s(self.params.timeout_s)))

        @override
        def step(self, inputs: Inputs, act: Activation, /) -> Outputs: ...

`Inputs`/`Outputs` are dataclasses whose fields declare ports (larry.core.ports).
`act` says when (act.t_ns) and why (act.causes) the node steps (larry.core.triggers).
A node never touches a transport, a clock, or a service name.
"""

import abc
import dataclasses
from dataclasses import dataclass
from typing import Any, ClassVar, TypeVar, final, get_args

from larry.core.abstract import Module
from larry.core.ports import input_ports, output_ports, wake_at_field
from larry.core.triggers import Activation, Deadline, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class NoParams:
    """The Params of a node that has none."""


class AbstractNode[P, I, O](Module, abc.ABC):
    """The base of every node. P is the Params dataclass, I the Inputs, O the Outputs.

    Implementations are final dataclasses with exactly two init fields:
    - `name`: the instance name;
    - `params`: a P, a frozen dataclass (thresholds, periods). The config builds
      it; `step` can read it but not change it.
    Every other field is state, with `init=False`: the node starts with its
    default (or its own `__post_init__` sets it from the params), and `step`
    changes it. `__init_subclass__` and `__check_init__` enforce both rules.

    Determinism: the outputs of a step, and the state after it, depend only on
    the params and on the (inputs, act) of every step since construction.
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

    params: P
    """The node's params (abstract attribute: every final node declares `params: Params`)."""

    # Set from the type arguments when a subclass is defined:
    # class X(AbstractNode[Params, Inputs, Outputs]) -> X.params_type = Params, X.inputs = Inputs, X.outputs = Outputs.
    params_type: ClassVar[type[Any]]
    inputs: ClassVar[type[Any]]
    outputs: ClassVar[type[Any]]

    @abc.abstractmethod
    def __init__(self, name: str, params: P) -> None:
        """The constructor every node has: `@dataclass` generates it from the two init fields.

        Declared here so that `Instance.make()` can build any node by its type.
        """

    def __init_subclass__(cls, **kwargs: Any) -> None:
        """Read `params_type`, `inputs` and `outputs` off the type arguments, and check them."""
        super().__init_subclass__(**kwargs)
        for base in cls.__dict__.get("__orig_bases__", ()):
            args = get_args(base)
            if len(args) == 3 and not any(isinstance(a, TypeVar) for a in args):
                cls.params_type, cls.inputs, cls.outputs = args
                if not dataclasses.is_dataclass(cls.params_type) or not cls.params_type.__dataclass_params__.frozen:  # pyright: ignore[reportAttributeAccessIssue, reportUnknownMemberType]
                    raise TypeError(f"{cls.__name__}: params type {cls.params_type.__name__} must be a frozen dataclass")
                # Malformed port declarations fail here, when the module is imported.
                _ = input_ports(cls.inputs)
                _ = output_ports(cls.outputs)
                _ = wake_at_field(cls.outputs)

    def __check_init__(self) -> None:
        """Check the instance: concrete type arguments, init fields `name` and `params` only, a non-empty name, and triggers on declared inputs."""
        cls = type(self)
        if "inputs" not in vars(cls):
            raise TypeError(f"{cls.__name__} must subclass AbstractNode[Params, Inputs, Outputs] with concrete types")
        init_fields = {f.name for f in dataclasses.fields(self) if f.init}  # pyright: ignore[reportArgumentType]
        if init_fields != {"name", "params"}:
            raise TypeError(f"{cls.__name__}: init fields must be exactly name and params (state is init=False); got {sorted(init_fields)}")
        if not isinstance(self.params, cls.params_type):
            raise TypeError(f"{cls.__name__}.params must be a {cls.params_type.__name__}, not {type(self.params).__name__}")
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
        from `self.params`.
        """

    @abc.abstractmethod
    def step(self, inputs: I, act: Activation, /) -> O:
        """One step: update the node's state and return its outputs.

        The runner calls it when `act` is due. It must be deterministic and free of
        side effects outside the node: no clock, no I/O, and randomness only when
        seeded from the params, the state, or `act.t_ns`.
        `inputs` holds what arrived since this node's previous step; `act.t_ns` is
        the only time. The outputs are written after the step, stamped `act.t_ns`.
        """
