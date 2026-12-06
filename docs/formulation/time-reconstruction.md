# Output and Time Reconstruction

The solver returns $a_k$ at each station; the third-order solvers also return $b_k$ and the numbers of stationary intervals $N_\text{s}$ and $N_\text{f}$. This page shows how to get from them the time $t(s_k)$ at which each station is reached, the path parameter $s(t)$ at any time, and the velocity, acceleration and jerk at the interpolation instants. COPP's time-reconstruction functions (`s_to_t_topp2`, `t_to_s_topp2`, `s_to_t_topp3`, `t_to_s_topp3` and others) use the closed-form expressions on this page, so interpolation itself introduces no error. For how to use these functions, see [Output at the control period](../guide/output-sampling.md); for the notation, see [Notation and Conventions](notation.md).

## Time at stations { #time-at-grid }

The motion within each interval follows the rules of [Discretization](discretization.md), so the time $\Delta t_k$ to traverse each interval can be computed exactly. Summing these gives the time at which each station is reached, and the terminal time:

$$
t(s_0)=t_0,\qquad t(s_{k+1})=t(s_k)+\Delta t_k,\qquad t_\text{f}=t(s_N)-t_0 .
$$

In the code, $t(s_k)$ is `t_s` and the last time $t(s_N)$ is `t_final`. The start time $t_0$ is usually 0, in which case `t_final` is the terminal time $t_\text{f}$.

## Second-order trajectories { #second-order }

On the interval $[s_k,s_{k+1}]$, $\ddot{s}=b_k$ is constant, with $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$. Writing $\tau=t-t(s_k)$, the motion within the interval has constant acceleration:

$$
s(t)=s_k+\sqrt{a_k}\,\tau+\tfrac12 b_k\,\tau^2,\qquad
\dot{s}=\sqrt{a_k}+b_k\,\tau,\qquad
\ddot{s}=b_k,
$$

and the time to traverse the interval is

$$
\Delta t_k=\frac{2\Delta s_k}{\sqrt{a_k}+\sqrt{a_{k+1}}} .
$$

$\dot{s}$ is continuous at stations and $\ddot{s}$ jumps there, so the velocity of a second-order trajectory is continuous and its acceleration may jump.

## Third-order trajectories { #third-order }

On an ordinary interval $[s_k,s_{k+1}]$, $c_k=(b_{k+1}-b_k)/\Delta s_k$ is constant. Writing $\sigma=s-s_k$, within the interval

$$
a(s)=a_k+2b_k\,\sigma+c_k\,\sigma^2,\qquad b(s)=b_k+c_k\,\sigma .
$$

Since $\mathrm{d}t=\mathrm{d}s/\sqrt{a}$, the time $\tau=\int_0^\sigma\mathrm{d}\sigma/\sqrt{a}$ to go from $s_k$ to $s$ and its inverse $\sigma(\tau)$ both have closed forms, with cases depending on the sign of $c_k$; see the collapsible block below. When $c_k=0$, $\ddot{s}$ is constant within the interval, as in the second-order case.

??? info "Closed forms of $t(s)$ and $s(t)$ within a third-order interval"
    Write $a=a_k$, $b=b_k$, $c=c_k$, $D=b^2-ac$ and $a(\sigma)=a+2b\sigma+c\sigma^2$. The time to travel $\sigma$ from $s_k$ is

    $$
    \tau(\sigma)=
    \begin{cases}
    \dfrac{1}{\sqrt{c}}\ln\left|\dfrac{c\sigma+b+\sqrt{c\,a(\sigma)}}{b+\sqrt{ca}}\right|, & c>0,\\[2ex]
    \dfrac{1}{\sqrt{-c}}\left[\arcsin\dfrac{-c\sigma-b}{\sqrt{D}}-\arcsin\dfrac{-b}{\sqrt{D}}\right], & c<0,\\[2ex]
    \dfrac{\sqrt{a+2b\sigma}-\sqrt{a}}{b}, & c=0,\ b\ne0,\\[2ex]
    \dfrac{\sigma}{\sqrt{a}}, & c=b=0.
    \end{cases}
    $$

    Conversely, the distance $\sigma$ traveled after time $\tau$ is

    $$
    \sigma(\tau)=
    \begin{cases}
    \dfrac{X_0e^{\sqrt{c}\,\tau}+(D/X_0)\,e^{-\sqrt{c}\,\tau}-2b}{2c},\quad X_0=b+\sqrt{ca}, & c>0,\\[2ex]
    \dfrac{b+\sqrt{D}\,\sin\bigl(\sqrt{-c}\,\tau+\theta_0\bigr)}{-c},\quad \theta_0=\arcsin\dfrac{-b}{\sqrt{D}}, & c<0,\\[2ex]
    \sqrt{a}\,\tau+\tfrac12 b\,\tau^2, & c=0.
    \end{cases}
    $$

    $\Delta t_k=\tau(\Delta s_k)$. These formulas require $a(\sigma)>0$ within the interval, which the results of the solvers satisfy.

$a$ and $b$ are continuous at stations and $c$ may jump, so the velocity and acceleration of a third-order trajectory are continuous and its jerk may jump.

## Stationary intervals { #stationary }

When the motion starts from rest, $\dddot{s}$ is constant over the first $N_\text{s}$ intervals (see [Stationary boundary](discretization.md#stationary)). Writing the length of this segment as $\ell=s_{N_\text{s}}-s_0$ and $\tau=t-t_0$, within this segment

$$
s(t)=s_0+\tfrac16\dddot{s}_0\,\tau^3,\qquad
\dot{s}=\tfrac12\dddot{s}_0\,\tau^2,\qquad
\ddot{s}=\dddot{s}_0\,\tau,\qquad
\dddot{s}_0=\frac{2a_{N_\text{s}}^{3/2}}{9\ell^2}.
$$

The time to traverse this segment is $3\ell/\sqrt{a_{N_\text{s}}}$, and the times of the stations in it are

$$
t(s_k)=t_0+\frac{3\ell}{\sqrt{a_{N_\text{s}}}}\left(\frac{s_k-s_0}{\ell}\right)^{1/3},\qquad 0\le k\le N_\text{s}.
$$

When the motion comes to rest, the last $N_\text{f}$ intervals are handled in the same way, with time reversed. The time-reconstruction functions need $N_\text{s}$ and $N_\text{f}$, so the third-order functions take the full result (the profile), not just $a$ and $b$.

## Interpolation and feedforward { #sampling }

Given the interpolation period $T_\text{s}$, the interpolation instants are $t_i=t_0+iT_\text{s}$. For each $t_i$:

1. Find the interval $k$ with $t(s_k)\le t_i<t(s_{k+1})$.
2. Compute $s(t_i)$ with the formulas above, which gives the position $\boldsymbol{q}(s(t_i))$.
3. If feedforward is needed, compute $\dot{s}$, $\ddot{s}$ and $\dddot{s}$ at $s=s(t_i)$ and convert them to joint space with the [chain rule](notation.md#chain-rule).

The last interpolation instant usually does not fall exactly on $t_\text{f}$; the time-reconstruction functions can optionally append a point at $t=t_\text{f}$.

$\dot{s}$, $\ddot{s}$ and $\dddot{s}$ at any point of an interval can be computed directly from $a(s)$ and $b(s)$, with no finite differencing of the interpolated result:

| Quantity    | Second order, in interval $k$                              | Third order, in ordinary interval $k$             |
| ----------- | ---------------------------------------------------------- | ------------------------------------------------- |
| $\dot{s}$   | $\sqrt{a(s)}$, $a(s)=a_k+2b_k\sigma$                       | $\sqrt{a(s)}$, $a(s)=a_k+2b_k\sigma+c_k\sigma^2$  |
| $\ddot{s}$  | $b_k$                                                      | $b(s)=b_k+c_k\sigma$                              |
| $\dddot{s}$ | 0 within the interval; $\ddot{s}$ jumps at stations        | $c_k\sqrt{a(s)}$                                  |

Within the stationary intervals, use the formulas of the previous section. Then

$$
\dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s},\qquad
\ddot{\boldsymbol{q}}=\boldsymbol{q}''\dot{s}^2+\boldsymbol{q}'\ddot{s},\qquad
\dddot{\boldsymbol{q}}=\boldsymbol{q}'''\dot{s}^3+3\boldsymbol{q}''\dot{s}\ddot{s}+\boldsymbol{q}'\dddot{s},
$$

where $\boldsymbol{q}'$, $\boldsymbol{q}''$ and $\boldsymbol{q}'''$ are evaluated at $s(t_i)$. Checking constraints with these formulas gives the true values inside the intervals; see [Constraints between stations](discretization.md#between-grid).
