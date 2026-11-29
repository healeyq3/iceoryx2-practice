# Nodes keep their own state

Decided 2026-11-29 (branch `stateful-nodes`). Before: `(state', outputs) = node.step(state, inputs, act)`, with `init()` and the state held by the runner. Now: `outputs = node.step(inputs, act)`, and the node keeps its state; its params are a frozen `Params` dataclass at `self.params`.

## Why

- Determinism does not need the state passed in and out. It needs this: the outputs of a step and the state after it depend only on the params and on the (inputs, act) of every step since construction. Sim, real time and replay all keep that.
- The node code reads as plain code: `self.phase = Phase.READY`, not `replace(m, phase=...)` threaded through every helper (compare `nodes/mission/state_machine.py` and `fakes/nodes/link.py` before and after).
- The runner keeps no state and has no start protocol (review S3).

## The rules

| Rule | Where |
|---|---|
| Params are a frozen dataclass `Params`, held at `self.params`. The config builds it; `step` reads it. Writing a param fails at runtime (`FrozenInstanceError`) and in the type checker. A node with no params uses `NoParams`. | every node, `core/node.py` |
| A node's only init fields are `name` and `params`. `AbstractNode.__check_init__` rejects any other, so state cannot be set from outside; `__init_subclass__` rejects a non-frozen Params. | `core/node.py`, `tests/test_graph.py` |
| State is fields with `field(..., init=False)`. The config checks params against the Params fields only. | every stateful node, `system/config.py` |
| A state whose start depends on params is set in the node's own `__post_init__`. | `fakes/nodes/sim_world.py` |
| A node with no state stays `frozen=True`, so "no state" is visible in its type. | `nodes/guidance/trajectory.py` |
| The graph holds the recipe, not a node: `Instance(name, node_type, params, wiring)`. Each runner and each replay calls `Instance.make()`. So no two runs share a node. | `system/graph.py`, `runtime/runner.py`, `record/replay.py` |
| `Instance.triggers` makes a throwaway node: triggers depend on params only. | `system/graph.py` |

## Why no start handshake is needed in sim

Every node is due at t0 (the `Start` cause), so the first wave holds every node. Its step barrier returns only when every node process has built its runner, with every endpoint open. So no write is committed before every reader exists.

## What we gave up

- **Shorter names**: a param is `self.params.threshold_m`, not `self.threshold_m`. That is the cost of making params read-only by type.
- **Free snapshots**: a state was an immutable value that could be kept, compared or forked. Nothing used it. A mid-run checkpoint (for a what-if from step k) would need `copy.deepcopy(node)` or a `snapshot()`. Replay starts from construction, so it does not need one.
- **Tests set a state directly** less easily: they drive the node to it, or set its fields (`mission.phase = ...` in `tests/test_nodes.py`).

## Hazards, and why they do not bite

- **Two runs sharing a node.** Removed by construction: no node object lives in the graph. Test: `tests/test_sim.py::test_two_runs_of_one_graph_share_no_node_state`.
- **A mutable state value leaking through an output** (a list kept in `self` and also returned). Outputs are tuples of messages; both transports copy on write; a node's commit comes before its next step in every mode.

## A typing hole found on the way

`CheckInitMeta.__call__` (`core/abstract.py`) returned `Any`. For a metaclass `__call__`, the type checker uses that return type for every constructor, so every `Module` instance was `Any` and constructor arguments were not checked. Fixed: it is typed `(cls: type[T], ...) -> T`, so the class's own `__init__` signature applies. The fix found only the stale test calls of this change, plus `Instance.make()`, which now relies on the abstract `AbstractNode.__init__(name, params)`.
