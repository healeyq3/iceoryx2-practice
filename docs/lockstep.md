# Lockstep execution

§1–4 define lockstep on a fixed tick grid: the base model. §5–7 generalize it to what Larry runs: instants made by triggers, waves inside an instant, one process per node.

## 1 Setting

The system has $n$ nodes, indexed by $i = 1, \ldots, n$.
Node $i$ has state $x_i$, input $u_i$, and output $y_i$.
Its *step function* is
$$
(x_i^{k+1},\ y_i^k) = f_i(x_i^k,\ u_i^k,\ t_k).
$$
The step function has no other inputs.
It does not read a clock, and it does not do I/O.

The *tick times* are $t_k = t_0 + kh$, for $k = 0, 1, 2, \ldots$.
The *step size* is $h > 0$.

The *wiring* $g_i$ selects the outputs that node $i$ reads:
$$
u_i^k = g_i(y^{k-1}), \qquad y^{k-1} = (y_1^{k-1}, \ldots, y_n^{k-1}).
$$
Thus a node reads the outputs of the *previous* tick.
(We fix $y^{-1}$ as part of the initial condition.)

## 2 Definition

An execution is *lockstep* if it satisfies these three conditions:

1. **Common time.** All nodes step at the same tick times $t_0, t_1, \ldots$.
2. **Exact inputs.** At tick $k$, node $i$ uses $u_i^k = g_i(y^{k-1})$ exactly:
   all of the tick $k-1$ outputs that it is wired to, and no other data.
3. **Barrier.** Tick $k+1$ starts only after all $n$ nodes complete tick $k$.

Wall-clock time does not occur in this definition.

## 3 Property

**Determinism.** Fix $x^0$, $y^{-1}$, and the parameters of each $f_i$.
Then a lockstep execution produces one trajectory $(x^k, y^k)_{k \ge 0}$.
The trajectory does not depend on scheduling, process count, message latency, or the speed of the computer.

*Proof.* By induction on $k$.
The barrier makes $y^{k-1}$ complete before tick $k$ starts.
Conditions 1 and 2 then fix $u_i^k$ and $t_k$.
So $f_i$ fixes $(x_i^{k+1}, y_i^k)$. $\blacksquare$

**Contrast: free-running execution.** Each node sleeps on its own wall clock.
Node $i$ reads the messages that arrived before it woke.
Let $\tau$ denote the arrival times.
Then $u_i^k = \tilde g_i(y, \tau)$, so the trajectory depends on $\tau$.
The arrival times $\tau$ change from run to run.
Thus free-running execution is not deterministic.

## 4 Remarks

- **Previous-tick wiring** (Jacobi form) permits cycles in the graph, for example sim $\to$ brake $\to$ sim.
  The alternative is to read *same-tick* outputs in topological order (Gauss–Seidel form).
  That form requires an acyclic graph and a fixed node order.
- **Multi-rate.** Node $i$ can have period $m_i h$, with $m_i \in \{1, 2, \ldots\}$.
  It steps only at the ticks $k$ for which $m_i$ divides $k$.
  All nodes must have the same base step $h$.
- **Real-time factor.** A lockstep run can go faster or slower than real time.
  The run time does not change the trajectory (§3).
- **Replay** is lockstep with some $f_i$ replaced by a log:
  $y_i^k :=$ the logged value.
- **Completeness is the hard part.** Condition 2 requires that node $i$ *knows* when it has all of $y^{k-1}$.
  The barrier gives this guarantee only if each node publishes its outputs before it reports completion.

## 5 Event-driven instants

The tick grid of §1 makes a node wait for the next tick before it can react.
A chain of $r$ nodes then takes up to $r$ periods.
We remove the grid. The tick times become *instants*, and the nodes' triggers generate them.
This is what `larry.core.triggers` and `larry.runtime.sim` implement.

**Instants.** The instants are times $t_0 < t_1 < t_2 < \cdots$.
At instant $t_k$, node $i$ steps if one of its triggers fires at $t_k$:
$$
(x_i^{+},\ y_i) = f_i(x_i,\ u_i,\ t_k,\ c_i).
$$
Here $c_i$ is the set of *causes*: the triggers that fired.
A node that does not step keeps its state.

**Triggers.** The receiving node declares its own triggers.

| Trigger | Fires at |
|---|---|
| (always) | $t_0$, once (`Start`) |
| `Every(period_ns = h, offset_ns)` | $t_0 + \mathrm{offset} + j h$, for $j = 0, 1, \ldots$ |
| `OnWrite(p)` | the time $t$ of each write to input $p$ |
| `Deadline(p, timeout_ns = d)` | $t + d$, with $t$ the last write to $p$ (or $t_0$), if no new write comes first |
| `wake_at_ns()` | the time $w > t_k$ that node $i$ asked for after its last step |

**Zero delay.** A write stamped $t$ triggers its readers at the same $t$.
Nothing is added to the time: the writer stamps the write, and in sim the reader receives it at that stamp.
(Real delays, such as a MAVLink link's latency, are modelled by a node that has them: the link model.)

**Waves.** Zero delay needs an order inside an instant. The conductor processes instant $t_k$ in *waves* $w = 1, 2, \ldots$:

1. Wave 1: every node with a timer at $t_k$ (`Start`, `Every`, `Deadline`, a wake-up).
2. Every node of a wave reads, then every node of the wave writes (Jacobi, as in §4).
3. Wave $w+1$: every node triggered by a write of wave $w$.
4. The instant ends when a wave triggers nothing.

A node reads all writes from earlier instants and earlier waves.
It never reads a write of its own wave.
A node can step more than once at one $t$: once per wave that triggers it.
This is the delta cycle of VHDL simulators, and the microstep of superdense time; nodes see only $t$.

**Determinism.** Fix the initial states, the parameters, and the external inputs.
Then the instants, the waves, and the trajectory are unique.

*Proof.* By induction on (instant, wave).
The inputs and causes of a wave depend only on writes of earlier waves and instants.
The induction hypothesis fixes these writes, so it fixes the steps of the wave and their writes.
The writes fix the next wave; the timers fix the next instant. $\blacksquare$

**Order.** The nodes of one wave can step in any order, or in parallel, because none reads a write of the same wave.

**Zero-delay loops.** If $a$ and $b$ trigger on each other's output and both write on every step, waves never end at $t_k$.
The conductor stops after a fixed number of waves (64) and names the nodes.
This is a design error in the graph, like an algebraic loop in Simulink.
Break it with a timer, or by writing only on change (State outputs do this).

**Special case.** If every node has only `Every` triggers with periods $m_i h$, the instants are the tick grid and each instant has one wave: §1–§4.

## 6 Real time

In a real-time run, each node runs in its own process, on its own clock (`larry.runtime.realtime`).
The same `Schedule` decides what is due; only the source of the times differs.

- Timer causes: the step gets the scheduled time $t$, not "now".
- `OnWrite`: the reader wakes when the notification arrives. The step gets the clock reading at the wake-up: the receive time.
- An activation with several causes gets the time of its latest cause.

The *lag* is the clock reading at the start of a step minus $t$.
A real-time run is not deterministic: the receive times change from run to run (§3).
Each node records $(t, c_i, u_i, y_i)$ for every step (`larry.record.recording`).
Replay feeds the record back to $f_i$, so replay is exact (`larry.record.replay`).

## 7 Across processes

In sim, every node also runs in its own process, and data goes over iceoryx2 as in real time.
The conductor (`larry.runtime.sim`) owns time, and nothing else. Per wave:

1. **Step.** Each node of the wave reads its inputs and steps; it holds its outputs. Barrier.
2. **Commit.** Each node writes its outputs to the real services and notifies. Barrier.
   Each node reports which ports it wrote, which clients it answered, and its wake-up request (never the data).
3. The conductor marks the readers of the written ports: they form the next wave.

The barrier in step 1 is needed because a State keeps only its latest value.
Without it, node $b$ could read a State that node $a$ of the same wave has already overwritten.

The completeness remark of §4 holds in step 2: a node reports only after its writes are in shared memory.
A test checks that this run gives the same records as one process, line for line (`tests/test_scenarios.py`).

## 8 Exercises

1. Write the tutorial graph as $(f_i, g_i)$.
   Use these nodes: sim, ultrasonic sensor, brake, and autopilot.
   For each node, state $x_i$, $u_i$, and $y_i$.
2. In a lockstep run, what must a node wait for before it steps at $t_k$?
   Compare this with real time, where it waits in the WaitSet until the clock reaches $t_k$.
3. Which party starts tick $k$? How does a node in a different process learn that tick $k$ has started?
4. Node $j$ crashes during tick $k$. What does the barrier do? What should it do?
5. Assume every message arrives within one tick and every step completes within one tick.
   Is this sufficient for a free-running execution and a lockstep execution with the same $h$ to agree?
   If not, find a counterexample, and then find sufficient conditions.
6. In §5, set the rule "a write at $t$ triggers its readers at $t + \delta$" instead of waves.
   Which numbers would you choose for $\delta$, and what would they mean on the vehicle?
7. Nodes $a$ and $b$ are in different processes. Both have `Every(100 ms)`.
   Node $a$ writes a State that $b$ reads. Remove the barrier in step 1 of §7.
   What can $b$ read at $t = 100$ ms? Give both outcomes.
8. A node has `OnWrite(x)` and `Every(h)`, and $x$ is written at $t = k h$.
   How many times does the node step at that $t$? In which waves?
