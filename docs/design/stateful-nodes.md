# Nodes keep their own state

Decided 2026-11-29 (branch `stateful-nodes`). Before: `(state', outputs) = node.step(state, inputs, act)`, with `init()` and the state held by the runner. Now: `outputs = node.step(inputs, act)`, and the node keeps its state.

## Why

- Determinism does not need the state passed in and out. It needs this: the outputs of a step and the state after it depend only on the params and on the (inputs, act) of every step since construction. Sim, real time and replay all keep that.
- The node code reads as plain code: `self.phase = Phase.READY`, not `replace(m, phase=...)` threaded through every helper (compare `nodes/mission/state_machine.py` and `fakes/nodes/link.py` before and after).
- The runner keeps no state and has no start protocol (review S3).

## The rules

| Rule | Where |
|---|---|
| Params are init fields; the config sets them, and `step` only reads them. | every node |
| State is fields with `field(..., init=False)`; the config cannot set them (`config._params` skips them). | every stateful node |
| A state whose start depends on params is set in the node's own `__post_init__`. | `fakes/nodes/sim_world.py` |
| A node with no state stays `frozen=True`, so "no state" is visible in its type. | `nodes/guidance/trajectory.py` |
| The graph holds the recipe, not a node: `Instance(name, node_type, params, wiring)`. Each runner and each replay calls `Instance.make()`. So no two runs share a node. | `system/graph.py`, `runtime/runner.py`, `record/replay.py` |
| `Instance.triggers` makes a throwaway node: triggers depend on params only. | `system/graph.py` |

## Why no start handshake is needed in sim

Every node is due at t0 (the `Start` cause), so the first wave holds every node. Its step barrier returns only when every node process has built its runner, with every endpoint open. So no write is committed before every reader exists.

## What we gave up

- **Params can be mutated**: a non-frozen dataclass allows `self.threshold_m = 9` in `step`. That is a convention now, not a type. A nested frozen `Params` would enforce it, at the cost of `self.p.threshold_m` everywhere.
- **Free snapshots**: a state was an immutable value that could be kept, compared or forked. Nothing used it. A mid-run checkpoint (for a what-if from step k) would need `copy.deepcopy(node)` or a `snapshot()`. Replay starts from construction, so it does not need one.
- **Tests set a state directly** less easily: they drive the node to it, or set its fields (`mission.phase = ...` in `tests/test_nodes.py`).

## Hazards, and why they do not bite

- **Two runs sharing a node.** Removed by construction: no node object lives in the graph. Test: `tests/test_sim.py::test_two_runs_of_one_graph_share_no_node_state`.
- **A mutable state value leaking through an output** (a list kept in `self` and also returned). Outputs are tuples of messages; both transports copy on write; a node's commit comes before its next step in every mode.
