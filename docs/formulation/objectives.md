# Objectives

This page describes the objectives COPP supports, what they mean and how to use them. Only COPP2-SOCP and COPP3-SOCP accept general objectives; TOPP2-RA, TOPP3-LP and TOPP3-SOCP always minimize time, and they take no objective. For usage, see [General convex objectives](../guide/convex-objective.md); for the notation, see [Notation and Conventions](notation.md).

## Available objectives { #terms }

| Objective              | Name in code           | Parameters                    | Continuous form                                                                                    |
| ---------------------- | ---------------------- | ----------------------------- | -------------------------------------------------------------------------------------------------- |
| Time                   | `Time`                 | `weight`                      | $\displaystyle\int_0^{t_\text{f}}\mathrm{d}t=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a}}$  |
| Thermal energy         | `ThermalEnergy`        | `weight`, `normalize`         | $\displaystyle\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j\bigr)^2\mathrm{d}t$                        |
| Torque total variation | `TotalVariationTorque` | `weight`, `normalize`         | $\displaystyle\int_0^{t_\text{f}}\sum_j\nu_j\bigl\lvert\dot{\tau}_j\bigr\rvert\,\mathrm{d}t$        |
| Linear                 | `Linear`               | `weight`, `alpha`, `beta`     | $\displaystyle\int_{s_0}^{s_\text{f}}\bigl(\alpha\,a+\beta\,b\bigr)\,\mathrm{d}s$                   |

The total objective is the weighted sum of the terms:

$$
J=\sum w\,J_\text{term},\qquad w\ge 0 .
$$

Each term is convex in $a$ and $b$, so a nonnegative weighted sum is still convex. This is why COPP accepts only these kinds of objectives and requires nonnegative weights: a second-order problem is then a convex optimization problem whose global optimum can be found, and a third-order problem is a convex optimization problem after each linearization; see [Solver Formulations and Guarantees](solver-guarantees.md).

## Time { #time }

$$
t_\text{f}=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a(s)}} .
$$

The larger $a=\dot{s}^2$, the less time it takes to traverse the path. Time is the most common objective, and the term that the other objectives are usually combined with.

## Thermal energy { #thermal-energy }

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j(t)\bigr)^2\,\mathrm{d}t
=\int_{s_0}^{s_\text{f}}\sum_j\bigl(\nu_j\tau_j(s)\bigr)^2\frac{\mathrm{d}s}{\sqrt{a(s)}} .
$$

The heat generated in the motor windings is proportional to the square of the current, and torque is roughly proportional to current, so $J_\text{th}$ measures how much the motors heat up during the motion.

- $\nu_j$ (`normalize`) balances the magnitudes of the torques of the axes; it is usually the reciprocal of the rated torque of axis $j$.
- The torque $\tau_j$ is computed by inverse dynamics; see [Constraints: torque](constraints.md#torque). When no inverse dynamics is provided, COPP uses the point-mass model $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$. $J_\text{th}$ is then the integral of the squared acceleration, which can also be used to make the trajectory gentler.

## Torque total variation { #total-variation-torque }

$$
J_\text{tv}=\int_0^{t_\text{f}}\sum_j\nu_j\bigl|\dot{\tau}_j(t)\bigr|\,\mathrm{d}t
=\sum_j\nu_j\int_{s_0}^{s_\text{f}}\left|\frac{\mathrm{d}\tau_j}{\mathrm{d}s}\right|\mathrm{d}s .
$$

$J_\text{tv}$ is the total amount by which the torque curves of the axes rise and fall: the more the torque swings back and forth, the larger it is. Use it to suppress torque oscillation. $\nu_j$ has the same meaning as for thermal energy.

## Linear objective { #linear }

$$
J_\text{lin}=\int_{s_0}^{s_\text{f}}\bigl(\alpha(s)\,a(s)+\beta(s)\,b(s)\bigr)\,\mathrm{d}s .
$$

$\alpha$ and $\beta$ are given by the user: `alpha` has one value at each station; `beta` has one value per interval in second-order problems ($N$ in all) and one value per station in third-order problems ($N+1$ in all). The objective is minimized, so a negative $\alpha$ encourages a larger $a$, that is, faster motion, and a positive $\alpha$ encourages slower motion.

## Combining objectives { #combination }

Neither thermal energy nor torque total variation penalizes time directly. Used alone, they usually get smaller the slower the motion, and the resulting trajectory may be very slow. In practice they are combined with time, for example

$$
J=t_\text{f}+\lambda J_\text{th},
$$

where a larger $\lambda$ gives a gentler trajectory and a longer time. [Experiments show](https://arxiv.org/abs/2605.19089) that a small increase in terminal time makes the trajectory markedly smoother. A suitable $\lambda$ depends on how $\nu_j$ is chosen and on the path length; start with a small value and adjust it according to how much the terminal time grows.
