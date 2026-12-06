# Choose a Solver

The open-source edition has five solvers. To choose one, answer two questions in turn: do you need to limit jerk, that is, second order or third order? And is time the only objective, or do you also care about other quantities such as energy use or smoothness, that is, time-optimal or a general convex objective?

|                          | Second order: velocity, acceleration, torque and similar constraints | Third order: jerk and similar constraints as well |
| ------------------------ | -------------------------------------------------------------------- | ------------------------------------------------- |
| Time-optimal             | TOPP2-RA                                                             | TOPP3-SOCP, TOPP3-LP                              |
| General convex objective | COPP2-SOCP                                                           | COPP3-SOCP                                        |

If in doubt, start with TOPP2-RA: it is the fastest, and it checks constraints and boundary conditions most directly. For what problem each solver solves and what its result guarantees, see [Solver Formulations and Guarantees](../formulation/solver-guarantees.md).

## Second order and third order { #order }

Second-order algorithms use only first- and second-order constraints (velocity, acceleration, torque and so on); third-order algorithms also use third-order constraints (jerk and so on). When jerk limits are set on the same `Robot`, second-order algorithms ignore them; see [Kinds of constraints](constraints.md#kinds).

Compared on the example from the quickstart:

|                  | Second order (TOPP2-RA)                                     | Third order (TOPP3-SOCP, 2 linearizations) |
| ---------------- | ----------------------------------------------------------- | ------------------------------------------ |
| Terminal time    | 2.337 s                                                     | 2.669 s (+14%)                             |
| Acceleration     | Can jump                                                    | Continuous                                 |
| Jerk             | Not limited; peak about 1700 m/s³, estimated by 1 ms differences | At most 10 m/s³                       |
| Computation time | 0.2 ms                                                      | About 0.2 s (about 0.1 s per linearization) |

Computation times were measured in Python on an ordinary desktop computer, with 1001 stations.

- **The advantage of second order is speed.** TOPP2-RA solves in under 1 ms, and its time grows in proportion to the number of stations (see [Terminal time and computation time](grid.md#count-time)). It suits online planning, and cases where you solve many times or compare many options. Its acceleration jumps, and only the filtering in the drive or controller smooths it.
- **Use third order when acceleration must be continuous and shocks limited**, for example when acceleration jumps excite noticeable vibration or increase tracking error.
- **Third order costs you two things.** First, the motion takes longer. How much longer depends mainly on the ratio $A/J$ of the acceleration limit $A$ to the jerk limit $J$, which is the shortest time for the acceleration to rise from 0 to its limit. In the [Second Order vs. Third Order](../examples/second-vs-third.md#results) example, the motion takes only about 3% longer when $A/J$ is at most 0.1 s, and 63% longer when it approaches 1 s. Second, computation: each linearization solves one conic program, usually with 2 linearizations (see [Third-Order Workflow](third-order.md)), and the computation time grows faster than for second order as the number of stations increases.
- **When you solve a long path in segments**, second order can use a [receding window](grid.md#receding-window); for third order, a receding window cannot guarantee that every window has a solution; see [Joining third-order segments](boundary.md#junction-3rd).

## Time-optimal or general convex objective { #objective }

A time-optimal trajectory takes the least time. The price is that the control input often runs along the constraint bounds, switching back and forth between the upper and lower limits. For example, the jerk of the third-order trajectory in the quickstart oscillates between positive and negative values on some segments. A general convex objective is a weighted sum of time with thermal energy dissipation, torque total variation and linear objectives. It trades a little time for a trajectory that uses less energy and changes more gently. For example:

- In [Second Order vs. Third Order](../examples/second-vs-third.md#step-5), adding a torque total variation term with a very small weight reduces the sign switches of large-amplitude jerk from 710 to 100, and the motion takes only 0.02% longer.
- In [Torque Constraints and the Thermal Objective](../examples/torque-thermal.md#results), thermal energy dissipation is added to the objective: with weight 1 the motion takes only 1.2% longer and uses 5% less thermal energy; with weight 10 it takes 32% longer and uses 37% less thermal energy.

For the kinds of objectives, how to choose the weights and how to use the solvers, see [General Convex Objectives](convex-objective.md).

With time as the only objective, a convex-objective solver and a time-optimal solver solve the same problem:

- **For second order, use TOPP2-RA.** In the quickstart example, the terminal time found by COPP2-SOCP with only the time objective differs from TOPP2-RA's by $3\times10^{-6}$ (relative), but it takes 58 ms against 0.19 ms.
- **For third order, either works.** With only the time objective, COPP3-SOCP gives the same result as TOPP3-SOCP, in about the same time.

## Trade-offs among the open-source algorithms { #tradeoffs }

The table below shows how the five solvers perform on the quickstart example. The COPP solvers use only the time objective, so that terminal times can be compared. The third-order solvers all use 2 linearizations; their time is per linearization (building the problem plus solving it), and the terminal time column lists the results of the first and second linearizations.

| Solver     | Problem                              | Time per solve | Terminal time     |
| ---------- | ------------------------------------ | -------------: | ----------------- |
| TOPP2-RA   | Second-order time-optimal            |        0.19 ms | 2.337 s           |
| COPP2-SOCP | Second-order convex objective        |          58 ms | 2.337 s           |
| TOPP3-SOCP | Third-order time-optimal             |         0.11 s | 2.907 s → 2.669 s |
| TOPP3-LP   | Third-order approximate time-optimal |          69 ms | 2.907 s → 2.669 s |
| COPP3-SOCP | Third-order convex objective         |         0.12 s | 2.907 s → 2.669 s |

TOPP2-RA solves by reachability analysis and calls no optimization solver. COPP2-SOCP solves one conic program and finds the optimal solution of the discrete problem. The third-order solvers solve one conic program after each linearization; TOPP3-LP solves a linear program instead. TOPP3-LP approximates time optimality by maximizing $\int a\,\mathrm{d}s$, and can be clearly suboptimal when the jerk limits are tight.

Besides speed and results, the solvers differ in a few more ways:

- **Reporting infeasibility.** When TOPP2-RA finds the problem infeasible during reachability analysis, it reports at which station, and whether in the forward or the backward pass, the problem arose (for an example, see [Limits on boundary values](boundary.md#limits)). Solvers based on conic or linear programming only report Clarabel's solver status, such as `PrimalInfeasible` or `InsufficientProgress`, without a location. So when a third-order problem fails, first solve with TOPP2-RA under the same constraints and boundary conditions: if it also reports an error, the problem most likely lies in the first- or second-order constraints or in the boundary conditions.
- **Numerical accuracy.** Results of conic and linear programs satisfy the constraints to Clarabel's numerical tolerance. When Clarabel ends with the slightly less accurate `AlmostSolved` status, the `allow_almost_solved` option decides whether the result is accepted. Whichever solver you use, we recommend checking the result as described in [Verify Results](verify.md).
- **Computation budget.** When planning must finish within a control period or during the motion, use TOPP2-RA for second order. The third-order solvers take hundreds of times longer than TOPP2-RA or more, and suit offline planning or cases where computation time matters less. For ways to reduce the time, see [Third-Order Workflow](third-order.md); if the open-source third-order solvers are still too slow, see [Third-order problems solve too slowly](../troubleshooting/index.md#slow-third-order).
