# Discretization

COPP solves on stations $s_0<s_1<\dots<s_N$, with interval lengths $\Delta s_k=s_{k+1}-s_k$. The solver returns values only at the stations; the motion between stations follows fixed rules. This page describes these rules, where constraints are checked, and how the grid affects the result. For how to set up the grid, see [Discrete grid](../guide/grid.md); for the notation, see [Notation and Conventions](notation.md).

## Grid { #grid }

- **Constraints are checked only at stations.** Between two stations, constraints may be slightly exceeded; see [Constraints between stations](#between-grid).
- **Put the breakpoints of constraints on stations.** Examples are the start and end of a speed-limit zone, and the joints between path segments (where $\boldsymbol{q}'''$ jumps). If a breakpoint falls inside an interval, the solver cannot see the change within the interval.
- **The grid need not be uniform.** It can be denser where the curvature is high or the constraints change quickly.

## Second-order problems { #second-order }

In second-order problems, $b=\ddot{s}$ is a constant $b_k$ on each interval $[s_k,s_{k+1}]$. Since $a'=2b$, $a$ is a linear function of $s$ within the interval:

$$
a(s)=a_k+2b_k\,(s-s_k),\qquad b_k=\frac{a_{k+1}-a_k}{2\Delta s_k},\qquad s\in[s_k,s_{k+1}].
$$

The decision variables are therefore only $a_0,\dots,a_N$; each $b_k$ is computed from the $a$ at the two ends of its interval.

- **Where constraints are checked.** First-order constraints $a_k\le a_{\text{max},k}$ are checked at each station. Second-order constraints are checked twice at each station, once with $b_{k-1}$ of the interval on the left and once with $b_k$ of the interval on the right. Acceleration may therefore jump at a station, but it satisfies the constraints on both sides of the jump.
- **Time is exact.** Within an interval $\ddot{s}=b_k$ is constant, and the time to traverse the interval is

$$
\Delta t_k=\frac{2\Delta s_k}{\sqrt{a_k}+\sqrt{a_{k+1}}} .
$$

## Third-order problems { #third-order }

In third-order problems, $c=\dddot{s}/\dot{s}$ is a constant $c_k$ on each interval. Since $a'=2b$ and $b'=c$, writing $\sigma=s-s_k$, within the interval

$$
a(s)=a_k+2b_k\,\sigma+c_k\,\sigma^2,\qquad
b(s)=b_k+c_k\,\sigma,\qquad
\sigma\in[0,\Delta s_k].
$$

The decision variables are $a_k$ and $b_k$ at each station; neighboring points satisfy

$$
b_{k+1}=b_k+c_k\,\Delta s_k,\qquad
a_{k+1}=a_k+(b_k+b_{k+1})\,\Delta s_k .
$$

$a$ and $b$ are continuous at stations, so acceleration is continuous; $c$ may jump at stations.

- **Where constraints are checked.** First- and second-order constraints are checked at each station with $(a_k,b_k)$. Third-order constraints are checked twice at each station, once with $c_{k-1}$ of the interval on the left and once with $c_k$ of the interval on the right.
- **Time.** The time to traverse an interval has a closed form; see [Output and Time Reconstruction](time-reconstruction.md#third-order). Internally, the solver approximates the time objective with the trapezoidal rule, so the objective value it reports differs slightly from the $t_\text{f}$ given by time reconstruction; the actual time is the one from time reconstruction.

The figure below shows the third-order result of a two-axis example on 16 intervals: within each interval $a$ is a quadratic, $b$ is piecewise linear and $c$ is a step function; the orange intervals at both ends are the stationary boundaries.

<figure markdown="span">
  ![a, b and c of a third-order problem in each interval: a is piecewise quadratic, b is piecewise linear, c is a step function, with stationary intervals at both ends](../assets/images/formulation/third-order-profile.svg)
</figure>

## Stationary boundary { #stationary }

When a third-order problem starts from rest, $a_0=b_0=0$. If the first interval were still treated with constant $c$, then $a(s)=c_0\sigma^2$, $\dot{s}=\sqrt{c_0}\,\sigma$, and the time to traverse this interval would be

$$
\int_0^{\Delta s_0}\frac{\mathrm{d}\sigma}{\sqrt{c_0}\,\sigma}=\infty ,
$$

that is, the motion would never start. So the first $N_\text{s}$ intervals follow a different rule: $\dddot{s}$ is constant in time over this segment, $s(t)=s_0+\tfrac16\dddot{s}_0\,t^3$. All quantities in these intervals are then determined by $a_{N_\text{s}}$:

$$
a_k=a_{N_\text{s}}\left(\frac{s_k-s_0}{s_{N_\text{s}}-s_0}\right)^{4/3},\qquad
b_k=\frac{2a_k}{3\,(s_k-s_0)},\qquad 0<k\le N_\text{s}.
$$

The time to traverse this segment is $3\,(s_{N_\text{s}}-s_0)/\sqrt{a_{N_\text{s}}}$. When the motion comes to rest, the last $N_\text{f}$ intervals are handled in the same way. All constraints within this segment reduce to a lower and an upper bound on $a_{N_\text{s}}$.

In practice:

- Stationary intervals are used only when the boundary condition is $a=b=0$; otherwise $N_\text{s}=0$ (or $N_\text{f}=0$). Second-order problems need no stationary intervals: with constant $b$, $a(s)=2b_0\sigma$ and the time is finite.
- The maximum number of stationary intervals is set by `num_stationary_max`. The default is 1 interval at the start and 1 at the end, and it rarely needs changing. The number actually used is recorded in `num_stationary` of the result; time reconstruction needs it.

## Constraints between stations { #between-grid }

The solver guarantees the constraints only at stations. Inside an interval, $a$ and $b$ change according to the rules above, and so do the path derivatives $\boldsymbol{q}'$, $\boldsymbol{q}''$, $\boldsymbol{q}'''$ and the constraint coefficients, so constraints may be slightly exceeded. The excess is roughly proportional to the square of the interval length: doubling the grid density cuts it to about a quarter.

The figure below shows the second-order result of the same two-axis example, plotting the ratio of each axis acceleration to its limit along the intervals. With 12 intervals the maximum excess is 7.3%; with 24 intervals, 1.1%; with 48 intervals, 0.2%.

<figure markdown="span">
  ![Ratio of each axis acceleration of a second-order trajectory to its limit along the path: the denser the grid, the smaller the excess between stations](../assets/images/formulation/between-grid.svg)
</figure>

In practice the grid usually has a thousand points or more, and the excess is very small. If a check after interpolation finds a violation, refine the grid where it occurs or tighten the constraint slightly; see [Verify results](../guide/verify.md).
