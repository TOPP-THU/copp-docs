# Notation and Conventions

This page fixes the mathematical notation used throughout the documentation and gives the name of each quantity in the code.

## Path and parameter { #path }

The geometric path of an $n$-dimensional robotic system is written

$$
\boldsymbol{q}=\boldsymbol{q}(s)\in\mathbb{R}^n,\qquad s\in[s_0,s_\text{f}],
$$

where $s$ is the path parameter. A path built from waypoints uses $s\in[0,1]$ by default.

## Derivatives { #derivatives }

- A prime denotes differentiation with respect to the path parameter $s$: $\boldsymbol{q}'=\dfrac{\mathrm{d}\boldsymbol{q}}{\mathrm{d}s}$, $\boldsymbol{q}''$, $\boldsymbol{q}'''$.
- A dot denotes differentiation with respect to time $t$: $\dot{\boldsymbol{q}}=\dfrac{\mathrm{d}\boldsymbol{q}}{\mathrm{d}t}$, $\ddot{\boldsymbol{q}}$, $\dddot{\boldsymbol{q}}$; likewise $\dot{s}$, $\ddot{s}$, $\dddot{s}$.

!!! warning "`dq`, `ddq` and `dddq` in the code"
    The `dq`, `ddq` and `dddq` returned by path objects are the derivatives with respect to $s$, $\boldsymbol{q}'$, $\boldsymbol{q}''$ and $\boldsymbol{q}'''$, not velocity, acceleration and jerk. Convert them to time derivatives with the chain rule below.

## State variables { #state }

COPP does not solve for $s(t)$ directly. It solves for the following quantities in the path domain:

$$
a(s)=\dot{s}^2,\qquad b(s)=\ddot{s}=\frac{1}{2}a'(s),\qquad c(s)=\frac{\dddot{s}}{\dot{s}}=b'(s).
$$

In second-order problems the state is $a$ and the control is $b$; in third-order problems the state is $(a,b)$ and the control is $c$. When $s$ is dimensionless, $a$, $b$ and $c$ all have units of $\text{s}^{-2}$.

## Chain rule { #chain-rule }

Joint-space velocity, acceleration and jerk are related to the path derivatives by

$$
\begin{aligned}
\dot{\boldsymbol{q}}&=\boldsymbol{q}'\sqrt{a},\\
\ddot{\boldsymbol{q}}&=\boldsymbol{q}''a+\boldsymbol{q}'b,\\
\dddot{\boldsymbol{q}}&=\sqrt{a}\,\bigl(\boldsymbol{q}'''a+3\boldsymbol{q}''b+\boldsymbol{q}'c\bigr).
\end{aligned}
$$

On a given path, velocity constraints depend only on $a$, acceleration constraints are linear in $(a,b)$, and jerk constraints contain products of $\sqrt{a}$ with the other quantities. This is why second- and third-order problems are solved differently; see [Path Parameterization Problem](problem.md).

## Discretization { #discretization }

- Stations: $s_0<s_1<\dots<s_N$, $N+1$ in all, with interval lengths $\Delta s_k=s_{k+1}-s_k$. In the code, `s` is the array of stations.
- Values at stations: $a_k=a(s_k)$.
- How $b$ and $c$ are discretized depends on the order; see [Discretization](discretization.md):
    - In second-order problems, $b$ is constant on each interval $[s_k,s_{k+1}]$ and is written $b_k$; there are $N$ of them.
    - In third-order problems, $b_k=b(s_k)$ is the value at a station, $N+1$ in all; $c$ is constant on each interval $[s_k,s_{k+1}]$ and is written $c_k$, $N$ in all.
- Stationary intervals: when a third-order problem starts from rest ($a=b=0$), the first $N_\text{s}$ intervals are handled as a stationary boundary; when it comes to rest, so are the last $N_\text{f}$ intervals. See [Stationary boundary](discretization.md#stationary).
- Terminal time: $t_\text{f}$.
- Interpolation instants: $t_i=t_0+iT_\text{s}$, $i=0,1,\dots,M$, where $T_\text{s}$ is the interpolation period (the control period), typically 1 ms.

## Constraint form { #constraint-form }

Constraints of every order are written in the forms below; the coefficients are computed from the path, the robot model and the physical limits:

| Order  | General form                                        | Examples                           |
| ------ | --------------------------------------------------- | ---------------------------------- |
| First  | $a\le a_\text{max}$                                 | velocity limits                    |
| Second | $f_a a+f_b b\le f_\text{max}$                       | acceleration limits, torque limits |
| Third  | $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$ | jerk limits, torque-rate limits    |

The coefficients are functions of $s$. Second- and third-order constraints can have several rows; the coefficients are then vectors and the inequality holds row by row. For the coefficients of each kind of physical constraint, see [Constraints](constraints.md).

## Torque { #torque }

The torque of axis $j$ is written $\tau_j$ and is computed by the inverse dynamics of the robot model. Along a given path, the torque can be written as

$$
\boldsymbol{\tau}=\boldsymbol{\tau}_a(s)\,a+\boldsymbol{\tau}_b(s)\,b+\boldsymbol{\tau}_0(s),
$$

where $\boldsymbol{\tau}_0$ is the torque at rest (for example, the gravity term). For the derivation, see [Constraints: torque](constraints.md#torque).

## Objective form { #objective-form }

The objective in COPP is a nonnegative weighted sum of terms, $J=\sum w\,J_\text{term}$, where $w\ge0$ is the weight of each term. In thermal energy and torque total variation, the torque of axis $j$ is multiplied by a normalization factor $\nu_j$ that balances the magnitudes of the axes. The coefficients of the linear objective are written $\alpha$ and $\beta$. See [Objectives](objectives.md).

## Reference profile for third-order constraints { #linearization }

Third-order constraints are linearized around a reference profile before they are solved. The values of the reference profile at the stations are written $a_{\text{lin},k}$; adaptive linearization also uses its $b_{\text{lin},k}$. See [Linearization of third-order constraints](solver-guarantees.md#linearization).

## Symbols and code names { #symbols }

| Symbol                                                     | Meaning                                                      | Name in code                                                  |
| ---------------------------------------------------------- | ------------------------------------------------------------ | ------------------------------------------------------------- |
| $s_k$                                                      | station $k$                                                  | `s`                                                           |
| $N+1$                                                      | number of stations                                           | `n`                                                           |
| $a_k$                                                      | value of $\dot{s}^2$ at a station                            | `a`, `a_ra`, `profile.a`                                      |
| $b_k$                                                      | value of $\ddot{s}$ at a station, in third-order problems    | `profile.b`                                                   |
| $N_\text{s}$, $N_\text{f}$                                 | numbers of stationary intervals at the start and the end     | `profile.num_stationary`; upper limit `num_stationary_max`    |
| $\boldsymbol{q}'$, $\boldsymbol{q}''$, $\boldsymbol{q}'''$ | derivatives of the path with respect to $s$                  | `dq`, `ddq`, `dddq`                                           |
| $a_\text{max}$                                             | upper bound of first-order constraints                       | `amax`                                                        |
| $f_a$, $f_b$, $f_\text{max}$                               | coefficients of second-order constraints                     | `acc_a`, `acc_b`, `acc_max`                                   |
| $g_a$, $g_b$, $g_c$, $g_d$, $g_\text{max}$                 | coefficients of third-order constraints                      | `jerk_a`, `jerk_b`, `jerk_c`, `jerk_d`, `jerk_max`            |
| $a_{\text{lin},k}$, $b_{\text{lin},k}$                     | reference profile for linearizing third-order constraints    | `a_linearization`, `b_linearization`                          |
| $w$                                                        | weight of an objective term                                  | `weight`                                                      |
| $\nu_j$                                                    | normalization factor of the torque of axis $j$               | `normalize`                                                   |
| $\alpha_k$, $\beta_k$                                      | coefficients of the linear objective                         | `alpha`, `beta`                                               |
| $t(s_k)$                                                   | time at which a station is reached                           | `t_s`                                                         |
| $t_\text{f}$                                               | terminal time                                                | `t_final`                                                     |
| $s(t_i)$                                                   | path parameter at an interpolation instant                   | `s_t`                                                         |
| $T_\text{s}$                                               | interpolation period                                         | `dt`                                                          |
