# Boundary Conditions

To solve a problem, you give the state at the first and last stations of the solve interval. These are the boundary conditions. Second-order algorithms (TOPP2-RA, COPP2-SOCP) take only $a=\dot{s}^2$; third-order algorithms (TOPP3-SOCP, TOPP3-LP, COPP3-SOCP) also take $b=\ddot{s}$. This page explains what the boundary values mean and what limits they must respect, how to start from rest and come to rest, and how to join two segments when you solve a path in segments.

## What the *a* and *b* boundaries mean { #meaning }

Joint velocity and acceleration are related to $a$ and $b$ by

$$
\dot{\boldsymbol{q}}=\boldsymbol{q}'(s)\sqrt{a},\qquad
\ddot{\boldsymbol{q}}=\boldsymbol{q}''(s)\,a+\boldsymbol{q}'(s)\,b .
$$

- **$a$ sets the magnitude of the velocity.** The velocity points along the path tangent $\boldsymbol{q}'(s)$, so the path fixes its direction and $a$ sets only its magnitude. To make axis $j$ pass at velocity $v_j$, set $a=(v_j/q_j')^2$. For example, the Quickstart path has $\boldsymbol{q}'=(0.520,\,-1.283)$ at $s=0.5$. For axis 2 to pass there at its velocity limit of 1, $a=1/1.283^2=0.607$; axis 1 then moves at $0.520\sqrt{0.607}=0.405$.
- **$b$ and $a$ together set the acceleration.** The term $\boldsymbol{q}''a$ is fixed by the path and the velocity; $b$ changes only the part along the tangent.
- **Second-order algorithms have no $b$ boundary.** In a second-order problem, $b$ is constant within each interval and is computed from the $a$ at its two ends (see [Discretization](../formulation/discretization.md#second-order)), so you cannot set it separately. If you need to set the acceleration at an endpoint, use a third-order algorithm.
- **Paths with $\boldsymbol{q}'=0$ at the endpoints.** An interpolating spline built with the default settings has $\boldsymbol{q}'=\boldsymbol{q}''=0$ at both ends (see [Endpoint derivatives](path.md#endpoint-derivatives)). Whatever values $a$ and $b$ take, the joint velocity and acceleration at both ends are 0. For such a path, just use $a=0$ at both ends as usual (and also $b=0$ for third order).

### Limits on boundary values { #limits }

- **$a\ge 0$.** A negative value is an error.
- **$a$ must not exceed the upper bound at that station.** First-order constraints (such as velocity limits) give an upper bound on $a$ at each station; at $s=0.5$ above, the bound is 0.607. If you exceed it, the solver reports an error, for example:

    ```text
    The initial state a_start = 0.6133… cannot be greater than the maximum feasible state a_max[0] = 0.6072… at idx_s_start = 500
    ```

- **The two end states must be connectable within the constraints.** If the start $a$ is too large to slow down in time, the solver reports an empty reachable set in the forward pass. If the end $a$ is too large to accelerate to in time, it reports an empty reachable set in the backward pass. For example, start from $s=0.5$ with $a=0.395$. This is below the upper bound 0.607 at that point, but from this speed, even braking at the maximum deceleration right away cannot satisfy the constraints further on:

    ```text
    The reachable set is empty at index 501 during the forward pass where a_max = 0.39437…, a_min = 0.39456…
    ```

- **In third-order algorithms, an end with $a=0$ restricts the sign of $b$.** With $a=0$ at the start, $b\ge 0$ is required; with $a=0$ at the end, $b\le 0$. Otherwise the motion cannot start from rest or come to rest, and the solver reports an error, for example:

    ```text
    The initial a = 0 is zero, so the initial b = -0.1 must be non-negative.
    ```

## Starting from rest and coming to rest { #rest }

At rest at the start or the end means $\dot{s}=0$, which corresponds to $a=0$. A third-order problem also requires zero acceleration, that is, $a=b=0$. This is the most common boundary condition. In Python, Matlab and C++ it is the default when you omit the boundary arguments; in Rust and C you must write it out (see [Quickstart](../get-started/quickstart.md#topp2-step-4)).

### Stationary intervals in third-order problems { #stationary }

On ordinary intervals, a third-order problem takes $c=\dddot{s}/\dot{s}$ as constant, and starting from rest this way would take infinite time. So at an end with $a=b=0$, the third-order algorithms treat the few intervals next to the endpoint separately: within them $\dddot{s}$ is constant. These are the stationary intervals (for the derivation, see [Stationary boundary](../formulation/discretization.md#stationary)). Stationary intervals are used only at an end with $a=b=0$. Their maximum number is set by `num_stationary_max`, 1 per end by default; the number actually used is recorded in `num_stationary` of the result. Time reconstruction needs this number, so you pass the whole result to the third-order time-reconstruction functions.

All constraints within the stationary intervals reduce to constraints on a single variable, so the more intervals, the more conservative the result. In the third-order example of the Quickstart (2 linearizations):

| `num_stationary_max` | `num_stationary` in the result | $t_\text{f}$ (s) |
| -------------------: | -----------------------------: | ---------------: |
|                    0 |                              — |      Solve fails |
|          1 (default) |                         (1, 1) |            2.669 |
|                    2 |                         (2, 2) |    2.708 (+1.5%) |
|                    5 |                         (5, 5) |    2.792 (+4.6%) |

With 0, the intervals near the endpoints are treated as ordinary intervals. This is numerically very hard to solve; in this example Clarabel returns `InsufficientProgress`. Keep the default of 1. If you need to change it: in Python and Matlab, use the `num_stationary_max` argument, which takes either one number or separate values for the start and the end; in Rust, use `with_num_stationary_max` or `with_num_stationary_max_pair`; in C++, it is the 5th argument of the `Problem` constructor; in C, it is the `num_stationary_max_start` and `num_stationary_max_end` fields.

In a third-order problem, each end of the solve interval takes up at least 1 interval (`num_stationary` intervals when there are stationary intervals), and at least 1 more interval must lie between them. So with the default settings, the solve interval must contain at least 3 intervals; otherwise the solver reports an error:

```text
2 station intervals must exceed num_stationary.0.max(1) + num_stationary.1.max(1) = 2 (num_stationary = (1, 1))
```

### Stopping midway { #stop-midway }

To stop somewhere in the middle of the path (for example, to dwell at waypoint $P_2$), split the path into two segments there and set both the end of the first segment and the start of the second to rest. Each segment is then an ordinary rest-to-rest problem; solve them separately. For how to write the solve intervals, see the code in the next section. In a third-order problem, use each segment's own TOPP2-RA result as its reference profile. Stopping the Quickstart path at $P_2$ ($s=0.5$) gives:

| Algorithm                     | No stop | Stop at $s=0.5$ | First + second segment |
| ----------------------------- | ------: | --------------: | ---------------------- |
| TOPP2-RA                      | 2.337 s |         2.638 s | 1.339 s + 1.299 s      |
| TOPP3-SOCP (2 linearizations) | 2.669 s |         3.226 s | 1.639 s + 1.587 s      |

The times in the table do not include the dwell time. Insert the dwell between the two segments when you output the trajectory.

## Joining segments { #junction }

Two segments join at a shared station $m$: the solve interval of the first segment is $[0,m]$, that of the second is $[m,N]$, and station $m$ belongs to both. The state on both sides of the junction must be the same: the same $a$ for second order, the same $a$ and $b$ for third order. In time, the second segment continues from the end time of the first: in time reconstruction, set the start time `t0` to the end time of the first segment.

The $a$ at the junction can come from the result of the first segment (this is what the [receding window](grid.md#receding-window) does). You can also set it from process requirements (converted as described [above](#meaning)). Setting it to 0 stops the motion there.

### Second-order algorithms { #junction-2nd }

The code below splits the Quickstart problem at $s=0.5$ (index 500) and solves the two segments separately. The $a$ at the junction is taken from the full-path result `a_ra` at that point. The code continues from the variables in the Quickstart.

=== "Rust"

    ```rust
    let m = 500; // junction station, s = 0.5
    let a_m = a_ra[m]; // a at the junction (0.0 to stop there)
    let ra_options = ReachSet2OptionsBuilder::new().build()?;
    let a1 = {
        let problem = Topp2ProblemBuilder::new(&robot, (0, m), (0.0, a_m)).build()?;
        topp2_ra(&problem, &ra_options)?
    };
    let a2 = {
        let problem = Topp2ProblemBuilder::new(&robot, (m, n - 1), (a_m, 0.0)).build()?;
        topp2_ra(&problem, &ra_options)?
    };
    let (t1, t_s1) = s_to_t_topp2(&s[..=m], &a1, 0.0)?;
    let (t2, t_s2) = s_to_t_topp2(&s[m..], &a2, t1)?; // the second segment starts at t1
    ```

=== "Python"

    ```python
    ra = copp.solver.topp2_ra
    m = 500                   # junction station, s = 0.5
    a_m = a_ra[m]             # a at the junction (0.0 to stop there)
    problem1 = ra.Problem(robot.constraints, idx_s_interval=(0, m), a_boundary=(0.0, a_m))
    problem2 = ra.Problem(robot.constraints, idx_s_interval=(m, n - 1), a_boundary=(a_m, 0.0))
    a1 = ra.solve(problem1, ra.Options())
    a2 = ra.solve(problem2, ra.Options())
    t1, t_s1 = copp.interpolation.s_to_t_topp2(s[: m + 1], a1, 0.0)
    t2, t_s2 = copp.interpolation.s_to_t_topp2(s[m:], a2, t1)  # the second segment starts at t1
    ```

=== "Matlab"

    In Matlab, station indices start at 1, so $s=0.5$ is station 501.

    ```matlab
    m = 501;                % junction station (1-based), s = 0.5
    a_m = a_ra(m);          % a at the junction (0 to stop there)
    options = copp.solver.topp2_ra.Options();
    problem1 = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, m], a_boundary=[0, a_m]);
    problem2 = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[m, n], a_boundary=[a_m, 0]);
    a1 = copp.solver.topp2_ra.solve(problem1, options);
    a2 = copp.solver.topp2_ra.solve(problem2, options);
    [t1, t_s1] = copp.interpolation.s_to_t_topp2(s(1:m), a1);
    [t2, t_s2] = copp.interpolation.s_to_t_topp2(s(m:end), a2, t0=t1);  % the second segment starts at t1
    ```

=== "C++"

    ```cpp
    namespace topp2 = copp::solver::topp2_ra;
    const std::size_t m = 500;   // junction station, s = 0.5
    const double a_m = a_ra[m];  // a at the junction (0.0 to stop there)
    topp2::Problem problem1{robot.constraints(), copp::IndexInterval{0, m}, copp::Boundary2{0.0, a_m}};
    topp2::Problem problem2{robot.constraints(), copp::IndexInterval{m, n - 1}, copp::Boundary2{a_m, 0.0}};
    const auto a1 = topp2::solve(problem1);
    const auto a2 = topp2::solve(problem2);
    const auto time1 = copp::interpolation::s_to_t_topp2(copp::Span<const double>(s.data(), m + 1), a1, 0.0);
    const auto time2 = copp::interpolation::s_to_t_topp2(
        copp::Span<const double>(s.data() + m, n - m), a2, time1.t_final);  // starts at time1.t_final
    ```

=== "C"

    Free the results when you are done with them.

    ```c
    const size_t m = 500;            /* junction station, s = 0.5 */
    const double a_m = a_ra.data[m]; /* a at the junction (0.0 to stop there) */
    struct CoppVecF64 a1 = {0}, a2 = {0}, t_s1 = {0}, t_s2 = {0};
    double t1 = 0.0, t2 = 0.0;
    struct Topp2Problem problem1 = {robot, 0, m, 0.0, a_m};
    struct Topp2Problem problem2 = {robot, m, NUM_S - 1, a_m, 0.0};
    CHECK(topp2_ra(problem1, ra_options, &a1));
    CHECK(topp2_ra(problem2, ra_options, &a2));
    CHECK(copp_s_to_t_2nd(
        (struct CoppSliceF64){s, m + 1}, (struct CoppSliceF64){a1.data, a1.len}, 0.0, &t1, &t_s1));
    CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s + m, NUM_S - m},
                          (struct CoppSliceF64){a2.data, a2.len},
                          t1, /* the second segment starts at t1 */
                          &t2,
                          &t_s2));
    copp_vec_f64_free(t_s2);
    copp_vec_f64_free(t_s1);
    copp_vec_f64_free(a2);
    copp_vec_f64_free(a1);
    ```

The two segments end at 1.218 s and 2.337 s, the same as the full-path solve, and the $a$ of both segments differs from `a_ra` by less than $10^{-10}$. Any piece of a time-optimal solution is still the optimal solution on that piece under the same boundary conditions. So splitting at the states of the optimal solution costs no time. The receding window relies on exactly this.

If the $a$ at the junction departs from the optimal solution, one of the two segments always suffers. For example, raise it to 1.2 times its value. The second segment can still be solved, and its time drops from 1.119 s to 1.112 s. But the first segment starts from rest and cannot accelerate to this value by $s=0.5$, so the solver reports an empty reachable set in the backward pass. At this point, the full-path optimal solution has already reached the largest value you can accelerate to from the start.

### Third-order algorithms { #junction-3rd }

Junctions in third-order problems need two more things:

- **$b$ must match too.** If the two segments have different $b$ at the junction, $\ddot{s}$ jumps, and so does the joint acceleration $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$. This defeats the purpose of third-order planning. The jump happens between the segments, so a constraint check on each segment alone (`exceed_topp3`) cannot catch it. Take $(a,b)$ at the junction from a third-order result. The $b$ in a second-order result is defined per interval and discretized differently, so you cannot use it.
- **The reference profile must be compatible with the junction state.** When it starts from a state that is not at rest, the third-order solve is fairly sensitive to the reference profile used for linearization. The example below starts from $s=0.5$ of the third-order result for the whole path and solves the second half again. With the second half of the full-path result ($a$ and $b$) as the reference profile, the solve succeeds. With a TOPP2-RA result that starts from the same $a$ as the reference, the solve fails: Clarabel returns `AlmostPrimalInfeasible` or `InsufficientProgress`.

The code continues from the variables of the third-order part of the Quickstart: `profile` is the result after 2 linearizations, `t_s3` (`time3.t_s` in C++) holds the time of each station, and `options` holds the Clarabel options.

=== "Rust"

    ```rust
    let m = 500; // junction station, s = 0.5
    let (a_m, b_m) = (profile.a[m], profile.b[m]); // state of the third-order result at the junction
    let profile2 = {
        let problem = Topp3ProblemBuilder::new(&mut robot, m, &profile.a[m..], (a_m, 0.0), (b_m, 0.0))
            .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b[m..]))
            .build_with_linearization()?;
        topp3_socp(&problem, &options)?
    };
    let (t_final2, t_s2) = s_to_t_topp3(&s[m..], profile2.as_parts(), t_s3[m])?; // starts at t_s3[m]
    ```

=== "Python"

    ```python
    m = 500                                 # junction station, s = 0.5
    a_m, b_m = profile.a[m], profile.b[m]   # state of the third-order result at the junction
    problem2 = copp.solver.topp3_socp.Problem(
        robot.constraints,
        profile.a[m:],                      # linearize around the same result
        idx_s_start=m,
        a_boundary=(a_m, 0.0),
        b_boundary=(b_m, 0.0),
        b_linearization=profile.b[m:],
    )
    profile2 = copp.solver.topp3_socp.solve(problem2, options)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp3(s[m:], profile2, t_s3[m])  # starts at t_s3[m]
    ```

=== "Matlab"

    ```matlab
    m = 501;                                 % junction station (1-based), s = 0.5
    a_m = profile.a(m); b_m = profile.b(m);  % state of the third-order result at the junction
    problem2 = copp.solver.topp3_socp.Problem(robot, profile.a(m:end), ...
        idx_s_start=m, a_boundary=[a_m, 0], b_boundary=[b_m, 0], ...
        b_linearization=profile.b(m:end));
    profile2 = copp.solver.topp3_socp.solve(problem2, options);
    [t_final2, t_s2] = copp.interpolation.s_to_t_topp3(s(m:end), profile2, t0=t_s3(m));
    ```

=== "C++"

    ```cpp
    const std::size_t m = 500;                            // junction station, s = 0.5
    const double a_m = profile.a[m], b_m = profile.b[m];  // state of the third-order result at the junction
    const copp::Span<const double> a_ref(profile.a.data() + m, n - m);
    const copp::Span<const double> b_ref(profile.b.data() + m, n - m);
    copp::solver::topp3::Problem problem2{
        robot.constraints(), a_ref, m, copp::Boundary3{a_m, 0.0, b_m, 0.0}, 1, 1.0e-10, b_ref};
    auto profile2 = copp::solver::topp3_socp::solve(problem2, options);
    auto time2 = copp::interpolation::s_to_t_topp3(
        copp::Span<const double>(s.data() + m, n - m), profile2, time3.t_s[m]);  // starts at time3.t_s[m]
    ```

=== "C"

    Free the results when you are done with them.

    ```c
    const size_t m = 500; /* junction station, s = 0.5 */
    struct CoppProfile3rd profile2 = {0};
    struct CoppVecF64 t_s2 = {0};
    double t_final2 = 0.0;
    struct Topp3Problem problem2 = {
        robot,
        m,
        (struct CoppSliceF64){profile.a.data + m, profile.a.len - m}, /* linearize around the same result */
        profile.a.data[m], 0.0, /* a_start, a_final */
        profile.b.data[m], 0.0, /* b_start, b_final */
        1, 1,                   /* num_stationary_max_start, num_stationary_max_end */
        1e-10,                  /* a_linearization_floor */
        (struct CoppSliceF64){profile.b.data + m, profile.b.len - m}, /* b_linearization */
    };
    CHECK(topp3_socp(problem2, options, &profile2));
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s + m, NUM_S - m},
                          (struct CoppSliceF64){profile2.a.data, profile2.a.len},
                          (struct CoppSliceF64){profile2.b.data, profile2.b.len},
                          profile2.num_stationary_start,
                          profile2.num_stationary_end,
                          t_s3.data[m], /* starts at the time of station m */
                          &t_final2,
                          &t_s2));
    copp_vec_f64_free(t_s2);
    copp_profile_3rd_free(profile2);
    ```

At the junction, $a=0.185$ and $b=0.120$. The second segment starts at 1.369 s and ends at 2.656 s, slightly earlier than the 2.669 s of the full-path result. The reason is that the second segment is linearized once more, around the full-path result, which amounts to a 3rd linearization (see [number of linearizations vs. terminal time](../get-started/quickstart.md#topp3-step-4)).

!!! warning "Receding window for third-order problems"
    In a [receding window](grid.md#receding-window), the part of a new window beyond the previous window has no third-order result to use as the reference profile. Usually you can only use the TOPP2-RA result there, and then a solution is not guaranteed for every window. Tested on the example of this page, with 2 linearizations per window: with $W=400$ and $C=200$, all 4 windows solve and $t_\text{f}=2.670\ \text{s}$; with $W=500$ and $C=250$, the 2nd window fails. If you must split the path and also need a guaranteed solution, split it where the motion is at rest (see [Stopping midway](#stop-midway)), at the cost of a longer time.
