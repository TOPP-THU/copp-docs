# Constraints

This page shows how common physical constraints are written in COPP's three general forms. Axis velocity, acceleration, jerk and torque limits have ready-made standard interfaces that only need the limits; for other constraints, compute the coefficients as described here and add them through the low-level first-, second- or third-order constraint interfaces. For how to use each interface, see [Set constraints](../guide/constraints.md); for the notation, see [Notation and Conventions](notation.md).

## Three general forms { #general-form }

By the [chain rule](notation.md#chain-rule), joint velocity, acceleration and jerk can all be expressed in terms of $a=\dot{s}^2$, $b=\ddot{s}$ and $c=\dddot{s}/\dot{s}$, so every constraint ends up in one of three classes:

| Order  | General form                                        | Given at each station                                         |
| ------ | --------------------------------------------------- | ------------------------------------------------------------- |
| First  | $a\le a_\text{max}$                                 | one upper bound $a_\text{max}$                                |
| Second | $f_a a+f_b b\le f_\text{max}$                       | $f_a$, $f_b$, $f_\text{max}$ for each row                     |
| Third  | $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$ | $g_a$, $g_b$, $g_c$, $g_d$, $g_\text{max}$ for each row       |

When writing constraints, note the following:

- **Coefficients are given at each station.** The coefficients are functions of $s$; you only supply their values at the stations. Constraints that vary along the path, piecewise constraints and asymmetric constraints need no special treatment: only the values at different stations differ.
- **Only "≤" is used.** Multiply a lower-bound constraint by $-1$ to turn it into an upper bound; for example, $x\ge x_\text{min}$ becomes $-x\le -x_\text{min}$. A two-sided constraint is therefore two rows.
- **Multiple constraints are merged.** First-order constraints keep a single upper bound at each station: adding a new first-order constraint keeps the smaller value. Second- and third-order constraints can have any number of rows: a new constraint is appended as new rows.
- **The state at rest must strictly satisfy every constraint.** That is, $a_\text{max}>0$, $f_\text{max}>0$ and $g_\text{max}>0$ at every station. For constraints given as upper and lower limits, this requires a positive upper limit and a negative lower limit; the standard interfaces check this.

## First-order constraints { #first-order }

Any constraint that involves only $\dot{s}$ is first order and is written as an upper bound on $a$.

### Axis velocity { #axial-velocity }

The velocity of axis $j$ is $\dot{q}_j=q_j'\sqrt{a}$. Since $\dot{s}\ge0$, $\dot{q}_j$ has the same sign as $q_j'$, so at each point only one of the upper and lower limits is active. Given $\dot{q}_{j,\text{min}}<0<\dot{q}_{j,\text{max}}$, the constraint $\dot{q}_{j,\text{min}}\le\dot{q}_j\le\dot{q}_{j,\text{max}}$ is equivalent to

$$
a\le
\begin{cases}
\left(\dot{q}_{j,\text{max}}/q_j'\right)^2, & q_j'>0,\\
\left(\dot{q}_{j,\text{min}}/q_j'\right)^2, & q_j'<0,\\
+\infty, & q_j'=0.
\end{cases}
$$

$a_\text{max}$ is the minimum over all axes. The standard interface uses this formula.

### Composite velocity { #feed-velocity }

The composite velocity is $\lVert\dot{\boldsymbol{q}}\rVert=\lVert\boldsymbol{q}'\rVert\sqrt{a}$, so the constraint $\lVert\dot{\boldsymbol{q}}\rVert\le V(s)$ is equivalent to

$$
a\le\frac{V(s)^2}{\lVert\boldsymbol{q}'(s)\rVert^2}.
$$

To limit the composite velocity of only some axes (for example, the X, Y and Z linear axes of a machine tool), compute the norm over those axes only. Feedrate limits in CNC machining and speed-limit zones belong to this class; for an example, see [Planar contour: feedrate and speed-limit zones](../examples/planar-contour.md#feed-limit).

### Normal acceleration { #normal-acceleration }

In the acceleration $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$, the term $\boldsymbol{q}'b$ points along the tangent, so the component perpendicular to the tangent contains only $a$:

$$
\ddot{\boldsymbol{q}}_\perp=\boldsymbol{q}''_\perp\,a,\qquad
\boldsymbol{q}''_\perp=\boldsymbol{q}''-\frac{\boldsymbol{q}''\cdot\boldsymbol{q}'}{\lVert\boldsymbol{q}'\rVert^2}\,\boldsymbol{q}'.
$$

The normal (centripetal) acceleration constraint $\lVert\ddot{\boldsymbol{q}}_\perp\rVert\le A_\text{n}(s)$ is therefore also first order:

$$
a\le\frac{A_\text{n}(s)}{\lVert\boldsymbol{q}''_\perp(s)\rVert}.
$$

## Second-order constraints { #second-order }

Constraints that involve $\ddot{s}$ but not $\dddot{s}$ are written as linear inequalities in $a$ and $b$.

### Axis acceleration { #axial-acceleration }

The acceleration of axis $j$ is $\ddot{q}_j=q_j''a+q_j'b$. The constraint $\ddot{q}_{j,\text{min}}\le\ddot{q}_j\le\ddot{q}_{j,\text{max}}$ gives two rows:

| Row   | $f_a$     | $f_b$    | $f_\text{max}$             |
| ----- | --------- | -------- | -------------------------- |
| Upper | $q_j''$   | $q_j'$   | $\ddot{q}_{j,\text{max}}$  |
| Lower | $-q_j''$  | $-q_j'$  | $-\ddot{q}_{j,\text{min}}$ |

### Torque { #torque }

The inverse dynamics of the robot is

$$
\boldsymbol{\tau}=\boldsymbol{M}(\boldsymbol{q})\,\ddot{\boldsymbol{q}}+\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}+\boldsymbol{G}(\boldsymbol{q})+\boldsymbol{F}(\boldsymbol{q},\operatorname{sgn}\dot{\boldsymbol{q}}),
$$

where $\boldsymbol{G}$ is the gravity term and $\boldsymbol{F}$ is a friction term that depends only on the direction of velocity (such as Coulomb friction). When moving forward along the path, $\operatorname{sgn}\dot{\boldsymbol{q}}=\operatorname{sgn}\boldsymbol{q}'$. Substituting $\dot{\boldsymbol{q}}=\boldsymbol{q}'\sqrt{a}$ and $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$, and using the fact that $\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})$ is linear in $\dot{\boldsymbol{q}}$, gives

$$
\boldsymbol{\tau}=\boldsymbol{\tau}_a(s)\,a+\boldsymbol{\tau}_b(s)\,b+\boldsymbol{\tau}_0(s),\qquad
\begin{aligned}
\boldsymbol{\tau}_a&=\boldsymbol{M}\boldsymbol{q}''+\boldsymbol{C}(\boldsymbol{q},\boldsymbol{q}')\,\boldsymbol{q}',\\
\boldsymbol{\tau}_b&=\boldsymbol{M}\boldsymbol{q}',\\
\boldsymbol{\tau}_0&=\boldsymbol{G}(\boldsymbol{q})+\boldsymbol{F}(\boldsymbol{q},\operatorname{sgn}\boldsymbol{q}').
\end{aligned}
$$

The three coefficients need not be derived separately. Writing the inverse dynamics as a function $\boldsymbol{\tau}(\boldsymbol{q},\dot{\boldsymbol{q}},\ddot{\boldsymbol{q}})$, four calls at each station give them:

$$
\boldsymbol{\tau}_b=\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{0},\boldsymbol{q}')-\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{0},\boldsymbol{0}),\qquad
\boldsymbol{\tau}_a=\boldsymbol{\tau}(\boldsymbol{q},\sqrt{2}\,\boldsymbol{q}',2\boldsymbol{q}'')-\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{q}',\boldsymbol{q}''),\qquad
\boldsymbol{\tau}_0=\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{q}',\boldsymbol{q}'')-\boldsymbol{\tau}_a .
$$

The second formula uses the fact that $\boldsymbol{C}$ is homogeneous of degree one in velocity: when velocity is multiplied by $\sqrt{2}$ and acceleration by 2, the inertial, Coriolis and centrifugal terms all double, while gravity and friction stay the same. This is how COPP's torque constraint interface computes them; you only provide the inverse dynamics function. Without one, COPP uses the point-mass model $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$. The constraint $\tau_{j,\text{min}}\le\tau_j\le\tau_{j,\text{max}}$ gives two rows:

| Row   | $f_a$          | $f_b$          | $f_\text{max}$                     |
| ----- | -------------- | -------------- | ---------------------------------- |
| Upper | $\tau_{a,j}$   | $\tau_{b,j}$   | $\tau_{j,\text{max}}-\tau_{0,j}$   |
| Lower | $-\tau_{a,j}$  | $-\tau_{b,j}$  | $\tau_{0,j}-\tau_{j,\text{min}}$   |

A positive right-hand side requires $\tau_{j,\text{min}}<\tau_{0,j}(s)<\tau_{j,\text{max}}$, that is, at every point of the path the torque needed against gravity and friction must lie within the limits. If the gravity torque somewhere exceeds the torque limit, the problem is infeasible from the start.

!!! warning "The inverse dynamics must have the form above"
    $\boldsymbol{C}$ must be homogeneous of degree one in velocity, and friction may depend only on the direction of velocity. Terms proportional to $\dot{\boldsymbol{q}}$, such as viscous friction, cannot be written as linear expressions in $a$ and $b$; for how to handle them, see [Torque constraints](../guide/constraints.md#torque-model).

### Tangential acceleration { #tangential-acceleration }

The time derivative of the composite velocity $\lVert\dot{\boldsymbol{q}}\rVert$ is the tangential acceleration:

$$
\frac{\mathrm{d}}{\mathrm{d}t}\lVert\dot{\boldsymbol{q}}\rVert
=\frac{\boldsymbol{q}'\cdot\boldsymbol{q}''}{\lVert\boldsymbol{q}'\rVert}\,a+\lVert\boldsymbol{q}'\rVert\,b.
$$

The upper and lower limits each give one second-order row; the coefficients are the factors of $a$ and $b$ in this expression, and their negatives.

## Third-order constraints { #third-order }

Constraints that involve $\dddot{s}$ are written as $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$.

### Axis jerk { #axial-jerk }

The jerk of axis $j$ is $\dddot{q}_j=\sqrt{a}\,\bigl(q_j'''a+3q_j''b+q_j'c\bigr)$. The constraint $\dddot{q}_{j,\text{min}}\le\dddot{q}_j\le\dddot{q}_{j,\text{max}}$ gives two rows:

| Row   | $g_a$       | $g_b$      | $g_c$     | $g_d$ | $g_\text{max}$              |
| ----- | ----------- | ---------- | --------- | ----- | --------------------------- |
| Upper | $q_j'''$    | $3q_j''$   | $q_j'$    | $0$   | $\dddot{q}_{j,\text{max}}$  |
| Lower | $-q_j'''$   | $-3q_j''$  | $-q_j'$   | $0$   | $-\dddot{q}_{j,\text{min}}$ |

### Torque rate { #torque-rate }

Differentiating $\boldsymbol{\tau}=\boldsymbol{\tau}_a a+\boldsymbol{\tau}_b b+\boldsymbol{\tau}_0$ with respect to time, using $\dot{(\cdot)}=\sqrt{a}\,(\cdot)'$, $a'=2b$ and $b'=c$, gives

$$
\dot{\boldsymbol{\tau}}=\sqrt{a}\,\bigl(\boldsymbol{\tau}_a'\,a+(2\boldsymbol{\tau}_a+\boldsymbol{\tau}_b')\,b+\boldsymbol{\tau}_b\,c+\boldsymbol{\tau}_0'\bigr),
$$

where $\boldsymbol{\tau}_a'$, $\boldsymbol{\tau}_b'$ and $\boldsymbol{\tau}_0'$ are the derivatives of the three coefficients with respect to $s$; they can be computed analytically or by finite differences along the grid. The upper-limit row of the constraint $\dot{\tau}_{j,\text{min}}\le\dot{\tau}_j\le\dot{\tau}_{j,\text{max}}$ is

$$
g_a=\tau_{a,j}',\quad g_b=2\tau_{a,j}+\tau_{b,j}',\quad g_c=\tau_{b,j},\quad g_d=\tau_{0,j}',\quad g_\text{max}=\dot{\tau}_{j,\text{max}}.
$$

For the lower-limit row, negate the first four coefficients and take $g_\text{max}=-\dot{\tau}_{j,\text{min}}$. Here $g_d=\tau_{0,j}'$ is generally nonzero, which is why the general form keeps $g_d$. The open-source edition has no standard interface for torque rate: compute the coefficients from the formula above and add them through the low-level third-order constraint interface.

### Why third-order constraints need special treatment { #third-order-nonconvex }

In third-order constraints, $\sqrt{a}$ multiplies $a$, $b$ and $c$, so the constraint is nonconvex and cannot be passed directly to a convex solver as first- and second-order constraints can. COPP first linearizes it around a reference profile and then solves; see [Linearization of third-order constraints](solver-guarantees.md#linearization).

## Constraints and interfaces { #interfaces }

| Constraint                              | Order  | How to add                                     |
| --------------------------------------- | ------ | ---------------------------------------------- |
| Axis velocity                           | First  | Standard interface                             |
| Composite velocity, normal acceleration | First  | Low-level first-order constraint interface     |
| Axis acceleration                       | Second | Standard interface                             |
| Torque                                  | Second | Standard interface; needs the inverse dynamics |
| Tangential acceleration                 | Second | Low-level second-order constraint interface    |
| Axis jerk                               | Third  | Standard interface                             |
| Torque rate                             | Third  | Low-level third-order constraint interface     |

For the names and parameters of each interface in the five languages, see [Set constraints](../guide/constraints.md).
