# Lockstep execution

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
  $y_i^k :=$ the logged value (`recording.md` §4 logs $u_i^k$, what each live node read).
- **Completeness is the hard part.** Condition 2 requires that node $i$ *knows* when it has all of $y^{k-1}$.
  The barrier gives this guarantee only if each node publishes its outputs before it reports completion.

## 5 Exercises

1. Write the tutorial graph as $(f_i, g_i)$.
   Use these nodes: sim, ultrasonic sensor, brake, and autopilot.
   For each node, state $x_i$, $u_i$, and $y_i$.
2. What must `Clock.sleep_until(t_k)` wait for in a lockstep run?
   Compare this with `WallClock`.
3. Which party starts tick $k$? How does a node in a different process learn that tick $k$ has started?
4. Node $j$ crashes during tick $k$. What does the barrier do? What should it do?
5. Assume every message arrives within one tick and every step completes within one tick.
   Is this sufficient for a free-running execution and a lockstep execution with the same $h$ to agree?
   If not, find a counterexample, and then find sufficient conditions.

## 6 Across processes (step 6)

### 6.1 Setting

The nodes are split over processes $p = 1, \ldots, P$, with node sets $N_p$ (a partition of $\{1, \ldots, n\}$).
A *link* $s$ is one service: one writer node $w(s)$ and reader nodes $R(s)$.
A link that leaves a process has a delay that the processes cannot see.
So a reader cannot tell "no data" from "data not here yet", and condition 2 (exact inputs) fails without more information.

### 6.2 Protocol

An *external runner* owns time. It does not route data, and it does not read it.

1. **Start.** Each process creates all its ports and sends *hello*. The runner waits for all $P$.
2. **Grant.** The runner sends $(k, t_k)$ to every process.
3. **Step.** Process $p$ sets its clock to $t_k$. Each node $i \in N_p$ reads $u_i^k$ (below), steps, and writes $y_i^k$.
   On each link it writes, the writer then sends the *end-of-tick marker* $e_s^k$, also when $y_i^k$ is empty.
4. **Done.** Process $p$ sends *done*$(k)$ after all its writes and markers. The runner waits for all $P$, then grants $k+1$.

Every item on link $s$ carries its tick $\tau$: the writer's tick when it wrote the item.
The reader of $s$ at tick $k$ waits for $e_s^{k-1}$, and then takes the items with $\tau \le k-1$ that it has not taken yet.
The items with $\tau = k$ stay queued for tick $k+1$.

### 6.3 Property

**Claim.** The protocol satisfies conditions 1 to 3 (§2). So the trajectory is the one of §3, and it equals the single-process trajectory for the same $x^0$, $y^{-1}$, and $f_i$.

*Proof.*
1. *Common time.* Every process gets the same $t_k$ from the runner.
2. *Exact inputs.* Each link is FIFO. Item $m$ with $\tau(m) = k-1$ precedes $e_s^{k-1}$, so it has arrived when $e_s^{k-1}$ has. Items with $\tau \ge k$ are not taken. So the reader takes exactly $g_i(y^{k-1})$ restricted to $s$.
3. *Barrier.* Grant $k+1$ comes after *done*$(k)$ from every process, and *done*$(k)$ comes after the writes of tick $k$. $\blacksquare$

**Lag bound.** A writer is at most one tick ahead of a reader: it can write tick $k$ before the reader reads tick $k$, but not tick $k+1$.
So a reader holds at most two ticks of items and two markers per link. The transports size their buffers for this, and a lost marker raises an error (it is never silent).

**Seeded loss** (`bridges.md` §5) drops items in the writer's process, before they get a tag, in write order. So the drops are the same as in one process.

### 6.4 Why both the barrier and the markers

- *Barrier only.* Enough only if a write is in the reader's queue when the write returns (iceoryx2 does this; UDP and ZMQ do not).
  Even then, a fast process writes tick $k$ before a slow one reads tick $k$. The slow reader then sees $y^k$ (a race). The tick tags remove the race.
- *Markers only* (null messages, Chandy–Misra): also deterministic. But no party owns time, and a node without inputs runs ahead without bound, so the buffers have no bound.
- *Both* (chosen): the runner gives common time and the lag bound; the markers give exact inputs on every link, whatever its delay.

### 6.5 Implementation

| Part | Where |
|---|---|
| Runner, control channel (ZMQ ROUTER/DEALER, `tcp://`) | `larry.cosim.Runner` |
| A process's tick source | `larry.cosim.GrantedTicks` (an `AbstractTicks`; `run_lockstep` uses `LocalTicks`) |
| The Jacobi loop, for any tick source | `larry.runtime.run_ticks` |
| Receiver bookkeeping ($\tau \le k-1$, marker order) | `larry.transports.tick.TickGate` |
| iceoryx2 links: $\tau$ in the user header, $e_s^k$ as a marker sample, wakeup by an event service | `larry.transports.iox.IoxLockstepTransport` |
| MAVLink links: `LARRY_TICK` after the frames of each tick | `larry.transports.udp.LockstepUdpLink`; `bridges.md` §6 |
| Traces (exact JSON lines, digest, merge) | `larry.trace` |

The control channel is ZMQ, because it works across computers (iceoryx2 is local to one host), frames messages, identifies the sender, and polls with a timeout.
A process that dies or stops reporting stops the run: the runner names it (exit code, its error, or "no report within $T$"). Processes wait twice as long as the runner, so the runner reports first.
