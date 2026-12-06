# Verify Results

After the solver returns a result, two checks are recommended. First, check the constraints at the stations with `exceed_topp2` or `exceed_topp3`, to confirm that the solver returned a feasible solution. Then sample the trajectory at the control period and check, in the time domain, the sequence that is sent to the controller; this step also finds excesses between stations. The code on this page reuses the variables of the second-order part of the [Quickstart](../get-started/quickstart.md).

## Checks at the stations { #exceed }

`exceed_topp2` and `exceed_topp3` check the constraints stored in the `Robot` at every station, with the same discretization as the solvers, and return the maximum excess of the constraints of each order. Second-order results (TOPP2-RA, COPP2-SOCP) contain only $a$ and are checked with `exceed_topp2`; third-order results (TOPP3-SOCP, TOPP3-LP, COPP3-SOCP) contain $a$, $b$ and the numbers of stationary intervals, and are checked with `exceed_topp3`. For how to call them, see the [second-order](../get-started/quickstart.md#topp2-step-7) and [third-order](../get-started/quickstart.md#topp3-step-6) parts of the quickstart.

### What is checked { #exceed-what }

| Return value | Constraints checked | How $b$ and $c$ are obtained |
| ------------ | ------------------- | ---------------------------- |
| First order | $0\le a_k\le a_{\max,k}$. Velocity limits have already been converted into upper bounds on $a$; see [Kinds of constraints](constraints.md#kinds) | — |
| Second order | Every row $f_a a+f_b b\le f_{\max}$, including acceleration limits, torque limits and second-order constraints added through the low-level interface | `exceed_topp2` computes $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$ for each interval from the $a$ at its two ends, and checks once at each end of the interval; `exceed_topp3` uses the $b_k$ of the result at each station |
| Third order | The original nonlinear constraint $\sqrt a\,(g_a a+g_b b+g_c c+g_d)\le g_{\max}$, not the linearized one; only `exceed_topp3` checks it | $c_k=(b_{k+1}-b_k)/\Delta s_k$ is computed for each interval from the $b$ at its two ends and checked once at each end of the interval; the stationary intervals at both ends follow a different motion rule and are not checked |

$b$ and $c$ are obtained in the same way as in the solvers' discretization; see [Discretization](../formulation/discretization.md). When using these functions, note the following:

- **Use `exceed_topp2` for second-order results and `exceed_topp3` for third-order results.** The two obtain $b$ differently. Given the $a$ of the quickstart's third-order result, `exceed_topp2` recomputes $b$ the second-order way and reports a second-order excess of 0.0118, while `exceed_topp3` uses the $b$ in the result, and all three values are 0.
- **They check the constraints in the `Robot` at the time of the call**, including constraints added through the low-level interface. After the upper bound on $a$ has been replaced with `amax_substitute` (see [Third-Order Workflow](third-order.md#amax-substitute)), first-order constraints are checked against the replaced upper bound, and the original upper bound from the velocity limits no longer takes part in the check.
- **To check only part of the stations**, pass the global index of the result's first station as `idx_s_start`; see [Station buffer](grid.md#station-buffer).
- **Verify the result you actually use.** If you modify $a$ or $b$, check after the modification. When you plan in segments, checking each segment separately cannot find jumps between segments (see [Joining segments](boundary.md#junction)); check the whole joined trajectory in the time domain.

### Return values and tolerance { #exceed-tolerance }

- **A value of 0 or less means satisfied; a positive value is the excess.** Each value is the largest excess among all constraint rows of that order, in the units of that row; for first-order constraints the unit is that of $a$, not that of velocity. One order can contain rows in different units (acceleration and torque limits, for example, are both second-order constraints), so this number only tells whether there is an excess and cannot be converted directly into a percentage. To find which axis exceeds its limit and where, check each axis in the [time domain](#time-domain).
- **Very small positive values come from numerical error.** TOPP2-RA and the Clarabel-based solvers satisfy the constraints within a numerical tolerance, by default on the order of $10^{-8}$. In the quickstart example (limits between 1 and 10), the second-order excess is $2\times10^{-8}$ for TOPP2-RA, on the order of $10^{-9}$ for COPP2-SOCP, and 0 for the third-order solvers. Leave some margin when judging, in proportion to the magnitude of the limits; for the quickstart example, $10^{-6}$ works.
- **`AlmostSolved` results are slightly less accurate.** When Clarabel ends with `AlmostSolved`, only relaxed accuracy requirements are met (by default the feasibility tolerance is relaxed from $10^{-8}$ to $10^{-4}$), and the excess may be larger. Whether such results are accepted is set by the `allow_almost_solved` option; see [Trade-offs among the open-source algorithms](choose-solver.md#tradeoffs). The exit status appears in the Summary log; see [Log levels](diagnostics.md#levels).
- **NaN means the check could not be done**: $a$ and $b$ differ in length or have fewer than 2 points, the stations are not in the `Robot`, or the result contains NaN or infinity. Every comparison with NaN is false, so write the condition as "fail unless $e\le$ tolerance", not as "fail only if $e>$ tolerance".

=== "Rust"

    ```rust
    let tol = 1e-6; // in the units of the constraints
    let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
    if !(e1 <= tol && e2 <= tol) {
        // NaN also fails here
        eprintln!("constraint check failed: exceed = ({e1}, {e2})");
    }
    ```

=== "Python"

    ```python
    tol = 1e-6  # in the units of the constraints
    e1, e2 = robot.constraints.exceed_topp2(a_ra)
    if not (e1 <= tol and e2 <= tol):  # NaN also fails here
        raise RuntimeError(f"constraint check failed: exceed = ({e1}, {e2})")
    ```

=== "Matlab"

    When $a$ contains NaN or infinity, `exceed_topp2` raises an error instead of returning NaN.

    ```matlab
    tol = 1e-6;  % in the units of the constraints
    [e1, e2] = robot.exceed_topp2(a_ra);
    if ~(e1 <= tol && e2 <= tol)  % NaN also fails here
        error("constraint check failed: exceed = (%g, %g)", e1, e2);
    end
    ```

=== "C++"

    ```cpp
    const double tol = 1e-6;  // in the units of the constraints
    const auto [e1, e2] = robot.constraints().exceed_topp2(a_ra);
    if (!(e1 <= tol && e2 <= tol))  // NaN also fails here
    {
        std::fprintf(stderr, "constraint check failed: exceed = (%g, %g)\n", e1, e2);
    }
    ```

=== "C"

    `e1` and `e2` are the variables declared in step 7 of the quickstart. When the check cannot be done, the function still returns `COPP_STATUS_OK` and only writes NaN.

    ```c
    const double tol = 1e-6; /* in the units of the constraints */
    CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
    if (!(e1 <= tol && e2 <= tol)) /* NaN also fails here */
    {
        fprintf(stderr, "constraint check failed: exceed = (%g, %g)\n", e1, e2);
    }
    ```

## Time-domain verification { #time-domain }

`exceed_topp2` and `exceed_topp3` check only the stations. The controller executes a sequence sampled at the control period, and the constraints may be slightly exceeded between stations (see [the next section](#discrete-vs-continuous)), so also check this sequence axis by axis:

1. Sample on a uniform time grid $t_i=iT$ and compute the position of each axis $q_i=q(s(t_i))$, in the same way as in [step 6](../get-started/quickstart.md#topp2-step-6) of the quickstart. Here the end point is not appended, so that all samples are equally spaced.
2. Obtain velocity and acceleration by finite differences:

    $$
    \dot q_i\approx\frac{q_{i+1}-q_i}{T},\qquad
    \ddot q_i\approx\frac{q_{i+1}-2q_i+q_{i-1}}{T^2}.
    $$

    For third-order trajectories, also check the jerk with $\dddot q_i\approx(q_{i+2}-3q_{i+1}+3q_i-q_{i-1})/T^3$.

3. Compare with the limits of each axis. The limits in the quickstart are symmetric, so the code below compares absolute values; when the limits are asymmetric, compare the positive and negative directions separately.

=== "Rust"

    ```rust
    // equally spaced samples: no extra sample at t_f
    let s_u = t_to_s_topp2(&s, &a_ra, &t_s, InterpolationMode::UniformTimeGrid(0.0, dt, false))?;
    let q_u = path.evaluate_q(&s_u)?.q; // shape (DIM, s_u.len())
    for j in 0..q_u.nrows() {
        let q = |i: usize| q_u[(j, i)];
        let mut vel_ratio: f64 = 0.0;
        let mut acc_ratio: f64 = 0.0;
        for i in 1..q_u.ncols() {
            vel_ratio = vel_ratio.max(((q(i) - q(i - 1)) / dt).abs() / vel_max[j]);
        }
        for i in 1..q_u.ncols() - 1 {
            let acc = (q(i + 1) - 2.0 * q(i) + q(i - 1)) / (dt * dt);
            acc_ratio = acc_ratio.max(acc.abs() / acc_max[j]);
        }
        println!("axis {}: velocity / limit = {vel_ratio:.6}, acceleration / limit = {acc_ratio:.6}", j + 1);
    }
    ```

=== "Python"

    ```python
    # equally spaced samples: no extra sample at t_f
    s_u = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s, dt, t0=0.0, include_final=False)
    q_u = path.evaluate_q(s_u).q              # shape (len(s_u), dim)
    vel = np.diff(q_u, axis=0) / dt           # (q[i+1] - q[i]) / T
    acc = np.diff(q_u, n=2, axis=0) / dt**2   # (q[i+1] - 2 q[i] + q[i-1]) / T^2
    print("velocity / limit:", np.max(np.abs(vel), axis=0) / vel_max)
    print("acceleration / limit:", np.max(np.abs(acc), axis=0) / acc_max)
    ```

=== "Matlab"

    ```matlab
    % equally spaced samples: no extra sample at t_f
    s_u = copp.interpolation.t_to_s_topp2(s, a_ra, t_s, dt=dt, include_final=false);
    q_u = path.evaluate_q(s_u);                % dim x numel(s_u)
    vel = diff(q_u, 1, 2) / dt;                % (q(i+1) - q(i)) / T
    acc = diff(q_u, 2, 2) / dt^2;              % (q(i+1) - 2 q(i) + q(i-1)) / T^2
    disp(max(abs(vel), [], 2) ./ vel_max);     % velocity / limit, one row per axis
    disp(max(abs(acc), [], 2) ./ acc_max);     % acceleration / limit
    ```

=== "C++"

    `std::max` and `std::abs` need `#include <algorithm>` and `#include <cmath>`.

    ```cpp
    // equally spaced samples: no extra sample at t_f
    auto s_u = copp::interpolation::t_to_s_topp2_uniform(
        s, a_ra, time.t_s, dt, copp::interpolation::TimeGridOptions{0.0, false});
    auto q_u = path.evaluate_q(s_u).q; // dim x s_u.size()
    for (std::size_t j = 0; j < q_u.rows(); ++j)
    {
        double vel_ratio = 0.0, acc_ratio = 0.0;
        for (std::size_t i = 1; i < q_u.cols(); ++i)
        {
            vel_ratio = std::max(vel_ratio, std::abs(q_u(j, i) - q_u(j, i - 1)) / dt / vel_max[j]);
        }
        for (std::size_t i = 1; i + 1 < q_u.cols(); ++i)
        {
            const double acc = (q_u(j, i + 1) - 2.0 * q_u(j, i) + q_u(j, i - 1)) / (dt * dt);
            acc_ratio = std::max(acc_ratio, std::abs(acc) / acc_max[j]);
        }
        std::printf("axis %zu: velocity / limit = %.6f, acceleration / limit = %.6f\n", j + 1, vel_ratio, acc_ratio);
    }
    ```

=== "C"

    `fmax` and `fabs` need `#include <math.h>`.

    ```c
    /* equally spaced samples: no extra sample at t_f */
    struct CoppVecF64 s_u = {0};
    struct CoppMatrixF64 q_u = {0}, dq_u = {0}, ddq_u = {0};
    CHECK(copp_t_to_s_uniform_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  (struct CoppSliceF64){t_s.data, t_s.len},
                                  0.0,
                                  dt,
                                  false,
                                  &s_u));
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_u.data, s_u.len}, &q_u, &dq_u, &ddq_u));
    for (size_t j = 0; j < q_u.rows; ++j)
    {
        const double *q = q_u.data + j; /* axis j of sample i is q[i * q_u.rows] */
        const size_t m = q_u.rows;
        double vel_ratio = 0.0, acc_ratio = 0.0;
        for (size_t i = 1; i < q_u.cols; ++i)
        {
            vel_ratio = fmax(vel_ratio, fabs(q[i * m] - q[(i - 1) * m]) / dt / vel_max[j]);
        }
        for (size_t i = 1; i + 1 < q_u.cols; ++i)
        {
            const double acc = (q[(i + 1) * m] - 2.0 * q[i * m] + q[(i - 1) * m]) / (dt * dt);
            acc_ratio = fmax(acc_ratio, fabs(acc) / acc_max[j]);
        }
        printf("axis %zu: velocity / limit = %.6f, acceleration / limit = %.6f\n", j + 1, vel_ratio, acc_ratio);
    }
    copp_matrix_f64_free(ddq_u);
    copp_matrix_f64_free(dq_u);
    copp_matrix_f64_free(q_u);
    copp_vec_f64_free(s_u);
    ```

In the quickstart example, the maximum velocities of the two axes are 92.9% and 91.2% of their limits, and the maximum accelerations are 1.000009 and 1.000019 times their limits, an excess of 0.002%, which occurs between stations in the middle of the path. The third-order result is checked in the same way (for the sampling, see [step 5](../get-started/quickstart.md#topp3-step-5) of the quickstart's third-order part): the maximum velocity is 76.2% of the limit, the acceleration 1.00015 times and the jerk 0.9998 times.

- **Finite differences give the average over one period**, which is the velocity and acceleration the controller actually executes when it receives only position commands. Excesses that last much less than one period are averaged out: in the example above, the acceleration exceeds its limit by about 2% between stations near both ends of the path, but only for about 0.7 ms (see [Constraints between stations](grid.md#between-stations)), which 1 ms differences do not show.
- **When you send velocity and acceleration feedforward, check the feedforward values themselves.** Feedforward values are instantaneous values at the sampling instants, computed from the path derivatives (see [Output at the Control Period](output-sampling.md)), and are not averaged. In the example above, the acceleration at the sampling instants exceeds its limit by at most 0.17%, near the end of the path.
- **Torque limits can be checked the same way**: compute the torque at each sampling instant from the position, velocity and acceleration, then compare it with the limits.

## Discrete and continuous constraints { #discrete-vs-continuous }

The solvers apply constraints only at the stations. Inside an interval, $a$ and $b$ change according to the rules in [Discretization](../formulation/discretization.md), while the path derivatives $\boldsymbol q'$, $\boldsymbol q''$ and $\boldsymbol q'''$ keep changing, so the constraints may be slightly exceeded between stations. The excess is roughly proportional to the square of the interval length; see [Constraints between stations](../formulation/discretization.md#between-grid). Larger excesses usually occur at:

- **Sharp corners.** Where the curvature is high, the path derivatives change quickly, and with too few stations the excess can reach tens of percent; see the corner example in [Discrete Grid](grid.md#between-stations).
- **The ends of the path.** When the interpolating spline has zero derivatives at the ends, the excess near the ends does not shrink with refinement, but its duration does.
- **Constraints that change inside an interval.** For example, when the start or end of a speed-limit zone does not fall on a station. Put the breakpoints of the constraints at stations; see [Grid](../formulation/discretization.md#grid).

When the time-domain check finds an excess, you can refine the stations or tighten the limits slightly. The table below gives the results for the quickstart's second-order problem (TOPP2-RA), checked with 1 ms differences:

| Approach | Stations | $t_\text{f}$ (s) | Max acceleration / limit |
| -------- | -------: | ---------------: | -----------------------: |
| Uniform grid | 101 | 2.4032 | 1.0162 |
| Uniform grid, refined to $\Delta s=0.001$ within 5% of each end | 192 | 2.3522 | 1.0023 |
| Uniform grid | 1001 | 2.3369 | 1.00002 |
| Uniform grid, limits multiplied by 0.98 | 101 | 2.4276 | 0.9959 |

- **Refine the stations.** With 101 stations, the largest excess is near the end of the path ($s\approx0.965$, axis 1). Refining only at the ends reduces the excess of axis 1 from 1.6% to 0.08%; the remaining 0.23% is axis 2 in the middle of the path. Refining uniformly to 1001 stations reduces the excess to 0.002%. For local refinement, see [Uniform and nonuniform grids](grid.md#nonuniform).
- **Tighten the limits.** Multiply the limits by a factor slightly below 1, leaving more margin than the excess: with 101 stations, a factor of 0.98 gives a maximum acceleration of 0.996 times the original limit, while 0.985 still exceeds it by 0.1%. The cost is a longer terminal time, here 1.0% longer.
- **Prefer refinement when you can.** In the example above, the terminal time with 1001 stations and no tightening (2.3369 s) is 3.7% shorter than with 101 stations and tightened limits (2.4276 s). The computation time of the third-order solvers grows quickly with the number of stations, so the number of stations is often limited by computation time; tightening the limits is then more practical.
