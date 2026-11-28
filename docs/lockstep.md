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
  $y_i^k :=$ the logged value.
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
