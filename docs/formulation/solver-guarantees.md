# Solver Formulations and Guarantees

The open-source edition of COPP has five solvers. All of them work on the problem after [discretization](discretization.md); they differ in objective and solution method. This page describes what each solver actually solves and what its result guarantees. For how to choose a solver, see [Choose a solver](../guide/choose-solver.md); for the notation, see [Notation and Conventions](notation.md).

## Overview { #overview }

| Solver     | Problem | Objective                                          | Method                                               | Result                                                                          |
| ---------- | ------- | -------------------------------------------------- | ---------------------------------------------------- | ------------------------------------------------------------------------------- |
| TOPP2-RA   | TOPP2   | Time                                               | Reachability analysis; no optimization solver called | Satisfies the constraints; near time-optimal, empirically very close to optimal |
| COPP2-SOCP | COPP2   | Weighted sum of [convex objectives](objectives.md) | One second-order cone program (SOCP)                 | Satisfies the constraints; optimal for the discrete problem                     |
| TOPP3-LP   | TOPP3   | Maximize $\int a\,\mathrm{d}s$ in place of time    | One linear program (LP) per linearization            | Satisfies the constraints; may be clearly suboptimal when jerk limits are tight |
| TOPP3-SOCP | TOPP3   | Time                                               | One SOCP per linearization                           | Satisfies the constraints; close to a local optimum after a few iterations      |
| COPP3-SOCP | COPP3   | Weighted sum of convex objectives                  | One SOCP per linearization                           | Satisfies the constraints; close to a local optimum after a few iterations      |

"Satisfies the constraints" in the table means that all constraints are satisfied at the stations; results from SOCP and LP satisfy them to the numerical tolerance of the solver. For what happens between stations, see [Constraints between stations](discretization.md#between-grid). The results of the third-order solvers satisfy the **original** third-order constraints, not just the linearized ones; for why, see [Linearization of third-order constraints](#linearization).

## TOPP2-RA { #topp2-ra }

TOPP2-RA solves the second-order time-optimal problem by reachability analysis, in two passes:

1. **Backward from the end.** At each station, find all $a_k$ from which the remaining constraints can be satisfied and the end state reached; they form an interval $[a_{\text{min},k},a_{\text{max},k}]$.
2. **Forward from the start.** Starting from the start state, at each step take the largest $a_{k+1}$ that lies in the interval above and satisfies the constraints of the current interval.

Each step only solves a small linear program in very few variables, and the computation grows roughly linearly with the number of stations, so it is very fast: in the [Benchmark](../reference/oss-vs-pro.md#benchmark), 1000 intervals take less than 1 ms on average.

- **Feasibility.** The result satisfies all constraints at the stations. If, in the first pass, the start state is not in the reachable interval, the problem is infeasible, and the solver returns an error rather than a result that violates the constraints.
- **Optimality.** Near time-optimal, empirically very close to optimal: in the Benchmark, its terminal time differs from the optimum found by COPP2-SOCP by about $10^{-4}$ in relative terms.
- The reachable intervals of the first pass can also be computed on their own (`reach_set2`), to check whether given start and end velocities are feasible.

## COPP2-SOCP { #copp2-socp }

After a second-order problem is discretized, each $b_k$ is a linear function of the neighboring values of $a$, so the first- and second-order constraints are linear inequalities in $a_0,\dots,a_N$; objectives such as time and thermal energy are convex (see [Objectives](objectives.md)). The whole discrete problem is therefore a convex optimization problem. COPP2-SOCP writes it as a second-order cone program and solves it with the conic solver Clarabel, which gives the optimum of the discrete problem.

With time as the only objective, COPP2-SOCP gives almost the same result as TOPP2-RA, at a much larger computational cost (about 150 ms against less than 1 ms in the Benchmark). So use TOPP2-RA for second-order time-optimal problems, and COPP2-SOCP only when other objectives are needed.

## Linearization of third-order constraints { #linearization }

The third-order constraint $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$ is nonconvex. When $a>0$, it is equivalent to

$$
g_a a+g_b b+g_c c+g_d\le\frac{g_\text{max}}{\sqrt{a}} .
$$

The right-hand side $1/\sqrt{a}$ is a convex function, so its tangent at any point $a_\text{lin}>0$ lies below it:

$$
\frac{1}{\sqrt{a}}\ \ge\ \frac{3a_\text{lin}-a}{2a_\text{lin}^{3/2}},\qquad \text{with equality only at } a=a_\text{lin}.
$$

Replacing the right-hand side with the tangent gives the linear constraint

$$
g_a a+g_b b+g_c c+g_d\le g_\text{max}\,\frac{3a_\text{lin}-a}{2a_\text{lin}^{3/2}} .
$$

It is stricter than the original constraint: any solution that satisfies it also satisfies the original one. So every result of the third-order solvers strictly satisfies the original third-order constraints and can be used directly.

<figure markdown="span">
  ![1/√a and its tangent at a_lin: the tangent always lies below the curve and reaches 0 at a=3a_lin](../assets/images/formulation/linearization.svg)
</figure>

The linearization point is given by the reference profile $a_{\text{lin},k}$ (`a_linearization`), one value per station. When using it, note the following:

- **The closer the reference profile is to the solution, the better the result.** The tangent touches the original function only at $a_\text{lin}$; the farther away, the more conservative it is.
- **The solution never exceeds 3 times the reference profile.** The upper-limit and lower-limit rows of the same axis's jerk limit differ only in sign. Linearized at the same $a_\text{lin}$ and added together, $b$ and $c$ cancel, leaving $a_k\le 3a_{\text{lin},k}$. A reference profile that is too small therefore holds the result down. For example, in the two-axis example of the [Discretization](discretization.md#third-order) page (200 intervals), with the TOPP2-RA result as the reference profile, the first solve gives a terminal time of 2.237 s; with 0.1 times that, $a$ is held below $3a_\text{lin}$ everywhere and the terminal time becomes 3.735 s.
- **The TOPP2-RA result is the usual first reference profile.** The second-order time-optimal solution without jerk limits is generally no slower than the third-order solution, so the 3-times cap above does not come into play. See [Quickstart: first linearization and solve](../get-started/quickstart.md#topp3-step-3).
- **Where $a_\text{lin}$ is close to 0.** Before $1/\sqrt{a_\text{lin}}$ is computed, $a_\text{lin}$ is replaced by its maximum with a small positive number (`a_linearization_floor`, default $10^{-10}$), to avoid division by zero.

### Adaptive linearization { #adaptive-linearization }

The approach above (direct linearization) linearizes all constraint rows at a station at the same $a_{\text{lin},k}$. Where $a$ is close to 0, such as near the start and the end, $3a_{\text{lin},k}$ is very small, and this cap makes the result conservative.

From the second solve on, you can also pass the $b$ of the previous result (`b_linearization`). Each constraint row then chooses its own linearization point: rows with slack at the previous result are linearized at a higher point; rows already close to their limit keep the linearization point near the previous result. The previous result stays feasible under the new linearized constraints, and the cap $a_k\le 3a_{\text{lin},k}$ no longer applies. Adaptive linearization is recommended when $a$ varies over a wide range or stays close to 0 over a stretch (for example, when starting from rest). When $a$ stays well away from 0, the two approaches give very similar results, and direct linearization costs less.

$b_\text{lin}$ must come from a result of a third-order solver; the TOPP2-RA result cannot be used instead, because the $b$ of a second-order result is defined per interval and does not satisfy the third-order discrete relations.

## Third-order solvers { #third-order-solvers }

After linearization, all constraints of the third-order problem are linear: the first-order constraints, the second-order constraints, the linearized third-order constraints, the discrete relations between neighboring stations, the boundary conditions, and the bounds on $a_{N_\text{s}}$ within the [stationary intervals](discretization.md#stationary). The three third-order solvers use the same constraints and differ in objective:

- **TOPP3-LP** maximizes $\int a\,\mathrm{d}s$, that is, makes $a_k$ as large as possible at each point. The objective is linear, so each solve is a linear program. It only approximates time optimality: when jerk limits are loose, the result is close to that of TOPP3-SOCP; when they are tight, it may be clearly suboptimal.
- **TOPP3-SOCP** minimizes time, discretized with the trapezoidal rule. $1/\sqrt{a_k}$ is convex and can be written as second-order cone constraints, so each solve is an SOCP and gives the optimum of that linearized problem.
- **COPP3-SOCP** minimizes a weighted sum of convex objectives instead; otherwise it is the same as TOPP3-SOCP. With time as the only term, it solves the same problem as TOPP3-SOCP.

## Iteration { #iteration }

The result of one linearization already satisfies all constraints, but because the linearization is conservative, it is usually not optimal. Using it as the new reference profile, linearizing again and solving again improves the result further:

1. Use the TOPP2-RA result as the reference profile, linearize and solve to get the first result.
2. Use the $a$ of the previous result (and its $b$, for adaptive linearization) as the reference profile, linearize and solve.
3. Repeat step 2 until the change in terminal time (or objective value) is small enough, or the computation-time budget runs out.

About the iteration:

- **Every result can be used directly.** Each result satisfies the original constraints, so the iteration can stop at any step.
- **The objective value never gets worse.** The previous result stays feasible in the current linearized problem, so for TOPP3-SOCP and COPP3-SOCP, the objective value of each iteration is no worse than that of the previous one. The objective of TOPP3-LP is not time: only $\int a\,\mathrm{d}s$ is guaranteed not to get worse.
- **Convergence is fast.** In the [Quickstart](../get-started/quickstart.md#topp3-step-4) example, the first result is 10.2% from the converged value, the second 1.2% and the third 0.23%. The converged result is a local optimum of the third-order discrete problem.
- **The computation grows with the number of iterations.** Each iteration solves one LP or SOCP. How many iterations to run depends on how you trade computation time against optimality; see [Third-order workflow](../guide/third-order.md).

Whether the first solve is feasible depends on the reference profile. The feasible set of the linearized problem is smaller than that of the original problem, so the linearized problem may be infeasible even when the original problem is feasible, especially when the start or end state is not at rest.
