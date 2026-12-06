# Path Parameterization Problem

COPP solves the following problem: given a geometric path, find a time-parameterized trajectory that satisfies user-specified constraints and is optimal for a given objective. Trajectories planned by COPP are generally second-order smooth (bounded acceleration) or third-order smooth (bounded jerk). For the notation used on this page, see [Notation and Conventions](notation.md).

## Path parameterization { #path-parameterization }

Given an $n$-dimensional robotic system and a sufficiently smooth geometric path

$$
\boldsymbol{q}=\boldsymbol{q}(s)\in\mathbb{R}^n,\qquad s\in[s_0,s_\text{f}],
$$

where $s$ is the path parameter and $s_0$, $s_\text{f}$ are known. A second-order problem ($m=2$) requires the path $\boldsymbol{q}(s)$ to be $\mathcal{C}^2$ in $s$; a third-order problem ($m=3$) requires it to be $\mathcal{C}^3$, or at least $\mathcal{C}^2$ with $\boldsymbol{q}'''$ jumping only at stations (see [Discretization](discretization.md#grid)). The goal of $m$-th order path parameterization is to construct a strictly increasing time parameterization

$$
s=s(t),\qquad t\in[0,t_\text{f}],
$$

such that $\dfrac{\mathrm{d}^m s}{\mathrm{d}t^m}(t)$ exists and is bounded except at finitely many instants, where the terminal time $t_\text{f}$ is to be determined. This gives a robot trajectory that follows the given geometric path exactly:

$$
\boldsymbol{q}=\boldsymbol{q}(s(t))\in\mathbb{R}^n,\qquad t\in[0,t_\text{f}].
$$

After interpolation, the trajectory is sent to the low-level servo system as reference commands. With an interpolation period $T_\text{s}$ (for example, $T_\text{s}=1\ \text{ms}$), the data sent usually include the interpolated trajectory

$$
\{\boldsymbol{q}(s(t_i))\}_{i=0}^{M},\qquad t_i=iT_\text{s},
$$

and the feedforward terms, such as the reference velocity $\{\dot{\boldsymbol{q}}(t_i)\}$, the reference acceleration $\{\ddot{\boldsymbol{q}}(t_i)\}$ and the torque $\{\boldsymbol{\tau}(t_i)\}$.

The motion along the path is described by $a=\dot{s}^2$, $b=\ddot{s}$ and $c=\dddot{s}/\dot{s}$: in second-order problems the state is $a(s)$ and the control is $b(s)$; in third-order problems the state is $(a(s),b(s))$ and the control is $c(s)$. They satisfy

$$
a'(s)=2b(s),\qquad b'(s)=c(s).
$$

The motion at the start and the end is given by boundary conditions: a second-order problem specifies $a(s_0)$ and $a(s_\text{f})$; a third-order problem also specifies $b(s_0)$ and $b(s_\text{f})$. Starting from rest and coming to rest both mean setting these to 0.

## Optimal path parameterization { #optimal-path-parameterization }

On top of path parameterization, optimal path parameterization adds constraints and an objective.

### Constraints { #constraints }

Constraints make the trajectory smoother and keep the reference trajectory within what the actuators can deliver; in practice, they help reduce vibration and improve tracking accuracy.

**First-order constraints** can express composite velocity limits $\|\boldsymbol{J}(s)\dot{\boldsymbol{q}}\|\le V(s)$, axis velocity limits $\dot{\boldsymbol{q}}_\text{min}(s)\le\dot{\boldsymbol{q}}\le\dot{\boldsymbol{q}}_\text{max}(s)$ and so on. The general form is

$$
a(s)\le a_\text{max}(s).
$$

**Second-order constraints** can express axis acceleration limits $\ddot{\boldsymbol{q}}_\text{min}(s)\le\ddot{\boldsymbol{q}}\le\ddot{\boldsymbol{q}}_\text{max}(s)$, axis torque limits $\boldsymbol{\tau}_\text{min}(s)\le\boldsymbol{\tau}\le\boldsymbol{\tau}_\text{max}(s)$ and so on. The general form is

$$
\boldsymbol{f}_a(s)\,a(s)+\boldsymbol{f}_b(s)\,b(s)\le\boldsymbol{f}_\text{max}(s).
$$

**Third-order constraints** can express axis jerk limits $\dddot{\boldsymbol{q}}_\text{min}(s)\le\dddot{\boldsymbol{q}}\le\dddot{\boldsymbol{q}}_\text{max}(s)$, axis torque-rate limits $\dot{\boldsymbol{\tau}}_\text{min}(s)\le\dot{\boldsymbol{\tau}}\le\dot{\boldsymbol{\tau}}_\text{max}(s)$ and so on. The general form is

$$
\sqrt{a(s)}\,\bigl(\boldsymbol{g}_a(s)\,a(s)+\boldsymbol{g}_b(s)\,b(s)+\boldsymbol{g}_c(s)\,c(s)+\boldsymbol{g}_d(s)\bigr)\le\boldsymbol{g}_\text{max}(s).
$$

Apart from the decision variables $a(s)$, $b(s)$ and $c(s)$, everything in these inequalities is known, computed from the path, the robot model and the physical limits; vector inequalities hold row by row. The constraints support piecewise limits, limits that vary along the path, and asymmetric limits. For how each kind of physical constraint is written in these forms, see [Constraints](constraints.md).

These constraints come with one requirement: **the state at rest must strictly satisfy every constraint**, that is, $a_\text{max}>0$, $\boldsymbol{f}_\text{max}>\boldsymbol{0}$ and $\boldsymbol{g}_\text{max}>\boldsymbol{0}$ at every station. For velocity, acceleration and jerk limits, this means the upper limit must be positive and the lower limit negative; for torque limits, it means the robot must be able to hold still at every point of the path.

### Objectives { #objectives }

Common objectives include the terminal time

$$
t_\text{f}=\int_0^{t_\text{f}}\mathrm{d}t=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a(s)}},
$$

the thermal energy

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_{j}\bigl(\nu_j\tau_j(t)\bigr)^2\,\mathrm{d}t,
$$

the torque total variation

$$
J_\text{tv}=\int_0^{t_\text{f}}\sum_{j}\nu_j\,\bigl|\dot{\tau}_j(t)\bigr|\,\mathrm{d}t,
$$

where $\nu_j$ is the normalization factor of the torque of axis $j$, for example the reciprocal of its rated torque, and the linear objective

$$
J_\text{lin}=\int_{s_0}^{s_\text{f}}\bigl(\alpha(s)\,a(s)+\beta(s)\,b(s)\bigr)\,\mathrm{d}s.
$$

The most common objective is the terminal time $t_\text{f}$, which gives time-optimal path parameterization (TOPP). More generally, one can use a nonnegative weighted sum of the objectives above, which gives convex-objective path parameterization (COPP). For the meaning and use of each objective, see [Objectives](objectives.md). [Experiments show](https://arxiv.org/abs/2605.19089) that, compared with pure TOPP, the combined objective of terminal time and thermal energy, $J=t_\text{f}+\lambda J_\text{th}$, makes the trajectory markedly smoother at a very small cost in terminal time.

### The full problem { #full-problem }

Put together, the third-order problem is an optimal control problem in the path domain:

$$
\begin{aligned}
\min_{a,\,b,\,c}\quad & J\\
\text{s.t.}\quad & a'(s)=2b(s),\quad b'(s)=c(s),\quad a(s)\ge0,\\
& a(s)\le a_\text{max}(s),\\
& \boldsymbol{f}_a(s)\,a(s)+\boldsymbol{f}_b(s)\,b(s)\le\boldsymbol{f}_\text{max}(s),\\
& \sqrt{a(s)}\,\bigl(\boldsymbol{g}_a(s)\,a(s)+\boldsymbol{g}_b(s)\,b(s)+\boldsymbol{g}_c(s)\,c(s)+\boldsymbol{g}_d(s)\bigr)\le\boldsymbol{g}_\text{max}(s),\qquad s\in[s_0,s_\text{f}],\\
& a(s_0),\ b(s_0),\ a(s_\text{f}),\ b(s_\text{f})\ \text{given}.
\end{aligned}
$$

For a second-order problem, drop $c$, the third-order constraints and the boundary conditions on $b$; the decision variables are then only $a$ and $b$. The range of the path parameter $s$ is fixed; the terminal time $t_\text{f}$ is not a decision variable but is computed from $a(s)$; see [Output and Time Reconstruction](time-reconstruction.md).

## Problem classes { #problem-classes }

COPP solves four classes of problems:

| Problem class            | Second order: velocity, acceleration, torque constraints | Third order: jerk and torque-rate constraints as well |
| ------------------------ | -------------------------------------------------------- | ----------------------------------------------------- |
| Time objective           | TOPP2                                                    | TOPP3                                                 |
| General convex objective | COPP2                                                    | COPP3                                                 |

In second-order problems the constraints are linear in $(a,b)$. In third-order problems, jerk-type constraints contain products of $\sqrt{a}$ with the other variables and are nonconvex; they are linearized and solved iteratively; see [Linearization of third-order constraints](solver-guarantees.md#linearization) and [Quickstart: third-order trajectory](../get-started/quickstart.md#third-order). For the form of each problem on a discrete grid, see [Discretization](discretization.md); for what each solver actually solves and what it guarantees, see [Solver Formulations and Guarantees](solver-guarantees.md).
