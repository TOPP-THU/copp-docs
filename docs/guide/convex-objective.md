# General Convex Objectives

A time-optimal trajectory takes the least time. The price is that acceleration, torque and similar quantities often run along the constraint bounds, jumping or switching back and forth between the upper and lower limits. The objective of COPP2-SOCP (second order) and COPP3-SOCP (third order) is a weighted sum of terms. Adding thermal energy dissipation, torque total variation or a linear objective to time trades a little time for a gentler trajectory. This page shows how to write each objective, how to use the two solvers and how to choose the weights, and how the results differ from time-optimal trajectories. For the mathematical definitions of the objectives, see [Objectives](../formulation/objectives.md).

## Available objectives { #terms }

| Objective                  | Name in code           | Parameters                         | Effect                                                                                     |
| -------------------------- | ---------------------- | ---------------------------------- | ------------------------------------------------------------------------------------------ |
| Time                       | `Time`                 | Weight                             | Terminal time $t_\text{f}$; almost always included                                         |
| Thermal energy dissipation | `ThermalEnergy`        | Weight, normalization factor $\nu$ | Integral of the squared torque over time; makes the torque smaller overall                 |
| Torque total variation     | `TotalVariationTorque` | Weight, normalization factor $\nu$ | Total rise and fall of the torque along the path; suppresses back-and-forth torque changes |
| Linear                     | `Linear`               | Weight, $\alpha$, $\beta$          | Weighted sum of $a$ and $b$; makes chosen segments slower                                  |

- **The total objective is the weighted sum of the terms**, and the weights must not be negative. Every term is convex: COPP2-SOCP finds the optimal solution of the discretized problem; COPP3-SOCP, like TOPP3-SOCP, solves one convex problem after each linearization. See [Solver Formulations and Guarantees](../formulation/solver-guarantees.md).
- **Thermal energy dissipation and torque total variation are computed from joint torques.** The torques come from the inverse dynamics set on `Robot`; see [Torque constraints](constraints.md#torque). Without inverse dynamics, COPP uses $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$. The two terms are then the integral of the squared acceleration and the total rise and fall of the acceleration, and they still make the trajectory gentler.
- **The normalization factor $\nu$ has one value per joint.** It brings the joints to a common scale. Usually it is the reciprocal of the torque limit; with $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$, use the reciprocal of the acceleration limit. Then $\nu_j\tau_j$ is the torque as a fraction of its limit, so each joint is measured against its own capacity.

## Using COPP2-SOCP { #copp2 }

COPP2-SOCP takes the same solve interval and boundary conditions as TOPP2-RA, plus a list of objectives. It solves the problem with the conic solver Clarabel and takes the same options as the third-order solvers. Like TOPP2-RA, it returns $a$ at each station, so time reconstruction, output at the control period and verification use the second-order functions.

The code below solves "time + 0.1 × thermal energy dissipation" on the Quickstart example. The example sets no inverse dynamics, so $\nu$ is the reciprocal of the acceleration limit. The code continues from the variables in the Quickstart.

=== "Rust"

    The objectives are an array of `CoppObjective`; `ThermalEnergy` borrows a slice of `nu`. The Quickstart already imports `ClarabelOptionsBuilder` from `topp3_socp`: the `ClarabelOptionsBuilder` and `CoppObjective` exported by the solver modules are the same types, and each name can be imported only once per file.

    ```rust
    use copp::solver::copp2_socp::{Copp2ProblemBuilder, CoppObjective, copp2_socp};

    let nu: Vec<f64> = acc_max.iter().map(|v| 1.0 / v).collect(); // without inverse dynamics, torque = ddq
    let objectives = [CoppObjective::Time(1.0), CoppObjective::ThermalEnergy(0.1, &nu)];
    let a_th = {
        let problem = Copp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0), &objectives).build()?;
        copp2_socp(&problem, &ClarabelOptionsBuilder::new().build()?)?
    };
    let (t_final_th, t_s_th) = s_to_t_topp2(&s, &a_th, 0.0)?;
    ```

=== "Python"

    Unlike TOPP2-RA, you pass `robot` itself, not `robot.constraints`: the torque-based objectives need its dynamics model.

    ```python
    nu = 1.0 / acc_max  # without inverse dynamics, torque = ddq
    objectives = [copp.objective.Time(1.0), copp.objective.ThermalEnergy(0.1, nu)]
    problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
    a_th = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())
    t_final_th, t_s_th = copp.interpolation.s_to_t_topp2(s, a_th, 0.0)
    ```

=== "Matlab"

    The objectives go in a cell array. In Matlab, objective names are lowercase with underscores: `copp.objective.time`, `thermal_energy`, `total_variation_torque` and `linear`.

    ```matlab
    nu = 1 ./ acc_max;  % without inverse dynamics, torque = ddq
    objectives = {copp.objective.time(1.0), copp.objective.thermal_energy(0.1, nu)};
    problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_th = copp.solver.copp2_socp.solve(problem);
    [t_final_th, t_s_th] = copp.interpolation.s_to_t_topp2(s, a_th);
    ```

=== "C++"

    Unlike TOPP2-RA, you pass `robot` itself, not `robot.constraints()`: the torque-based objectives need its dynamics model. If you call `solve` without options, it uses the default options.

    ```cpp
    std::vector<double> nu(dim);
    for (std::size_t j = 0; j < dim; ++j)
    {
        nu[j] = 1.0 / acc_max[j];  // without inverse dynamics, torque = ddq
    }
    const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                     copp::objective::ThermalEnergy(0.1, nu)};
    copp::solver::copp2_socp::Problem copp2_problem{robot, objectives, copp::IndexInterval{0, n - 1},
                                                    copp::Boundary2{0.0, 0.0}};
    const auto a_th = copp::solver::copp2_socp::solve(copp2_problem);
    const auto time_th = copp::interpolation::s_to_t_topp2(s, a_th, 0.0);  // time_th.t_final, time_th.t_s
    ```

=== "C"

    The objectives are an array of `struct CoppObjective`. Its fields are, in order: the kind, the weight, `alpha`, `beta` and `normalize`. Fill unused fields with an empty slice. The kinds are `COPP_OBJECTIVE_KIND_TIME`, `COPP_OBJECTIVE_KIND_THERMAL_ENERGY`, `COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE` and `COPP_OBJECTIVE_KIND_LINEAR`. Free the results when you are done with them.

    ```c
    double nu[DIM];
    for (size_t j = 0; j < DIM; ++j)
    {
        nu[j] = 1.0 / acc_max[j]; /* without inverse dynamics, torque = ddq */
    }
    const struct CoppSliceF64 empty = {NULL, 0};
    const struct CoppObjective objectives[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, 0.1, empty, empty, (struct CoppSliceF64){nu, DIM}},
    };
    struct CoppClarabelOptions copp2_options;
    CHECK(copp_clarabel_default_options(&copp2_options));
    struct Copp2Problem copp2_problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives, 2};
    struct CoppVecF64 a_th = {0}, t_s_th = {0};
    double t_final_th = 0.0;
    CHECK(copp2_socp(copp2_problem, copp2_options, &a_th));
    CHECK(copp_s_to_t_2nd(
        (struct CoppSliceF64){s, NUM_S}, (struct CoppSliceF64){a_th.data, a_th.len}, 0.0, &t_final_th, &t_s_th));
    copp_vec_f64_free(t_s_th);
    copp_vec_f64_free(a_th);
    ```

One solve of this example takes about 0.1 s (Python, ordinary desktop computer); TOPP2-RA needs only 0.2 ms. The table below shows the results for different thermal energy weights $w$. Thermal energy dissipation is computed with $\nu_j=1/A$:

| Objective                     | $t_\text{f}$ (s) | Thermal energy dissipation $J_\text{th}$ |
| ----------------------------- | ---------------: | ---------------------------------------: |
| Time only (TOPP2-RA)          |            2.337 |                                     2.97 |
| Time + 0.01 × thermal energy  |   2.337 (+0.01%) |                               2.94 (−1%) |
| Time + 0.1 × thermal energy   |    2.356 (+0.8%) |                              2.58 (−13%) |
| Time + 1 × thermal energy     |     3.062 (+31%) |                              1.02 (−66%) |
| Time + 10 × thermal energy    |    5.443 (+133%) |                              0.18 (−94%) |

- **A small weight adds almost no time.** With weight 0.1, the acceleration jumps have already turned into ramps, and the motion takes only 0.8% longer; see the figure in [Comparison with time-optimal trajectories](#vs-time-optimal). The larger the weight, the farther the acceleration stays from the constraint bounds, and the longer the motion takes.
- **With thermal energy but no time, the trajectory is very slow.** Without `Time`, the terminal time of this example is about 3950 s: with $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$, the slower the motion, the smaller the thermal energy. When something such as gravity requires a sustained effort, optimizing thermal energy alone does give a finite time (see [Why optimizing thermal energy alone is not infinitely slow](../examples/torque-thermal.md#gravity)), but the motion is still slow. So thermal energy dissipation and torque total variation are normally used together with time.

!!! warning "Do not use torque total variation with COPP2-SOCP yet"
    In v0.2.3, COPP2-SOCP computes the `TotalVariationTorque` objective incorrectly, and it slows the trajectory down markedly: adding just one torque total variation term with weight $10^{-5}$ raises the terminal time of this example from 2.337 s to 3.233 s. When a second-order problem needs a gentler trajectory, use thermal energy dissipation. When you need torque total variation, use COPP3-SOCP instead.

## Using COPP3-SOCP { #copp3 }

COPP3-SOCP follows the same workflow as TOPP3-SOCP (see [Third-Order Workflow](third-order.md)): linearize with the TOPP2-RA result as the reference profile and solve, then linearize again with $a$ and $b$ of the previous result as the reference profile, and repeat a few times. The only difference is that the problem also has a list of objectives. The result is again a profile that contains $a$ and $b$, and time reconstruction and output use the third-order functions.

The code below solves "time + 0.01 × torque total variation" with 2 linearizations. It continues from the variables of the third-order part of the Quickstart (`a_ra` is the TOPP2-RA result, `options` holds the Clarabel options) and from the normalization factor `nu` of the previous section.

=== "Rust"

    If the same file already imports `CoppObjective` from `copp2_socp`, do not import it again here: they are the same type.

    ```rust
    use copp::solver::copp3_socp::{Copp3ProblemBuilder, CoppObjective, copp3_socp};

    let objectives_tv = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.01, &nu)];
    // 1st linearization: at the TOPP2-RA result
    let mut profile_tv = {
        let problem = Copp3ProblemBuilder::new(&mut robot, &objectives_tv, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    // 2nd linearization: at the previous result, a and b
    profile_tv = {
        let problem =
            Copp3ProblemBuilder::new(&mut robot, &objectives_tv, 0, &profile_tv.a, (0.0, 0.0), (0.0, 0.0))
                .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile_tv.b))
                .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    let (t_final_tv, t_s_tv) = s_to_t_topp3(&s, profile_tv.as_parts(), 0.0)?;
    ```

=== "Python"

    ```python
    objectives_tv = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.01, nu)]
    a_lin, b_lin = a_ra, None  # the 1st linearization is at the TOPP2-RA result
    for _ in range(2):
        problem = copp.solver.copp3_socp.Problem(
            robot,
            objectives_tv,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile_tv = copp.solver.copp3_socp.solve(problem, options)
        a_lin, b_lin = profile_tv.a, profile_tv.b
    t_final_tv, t_s_tv = copp.interpolation.s_to_t_topp3(s, profile_tv, 0.0)
    ```

=== "Matlab"

    ```matlab
    objectives_tv = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.01, nu)};
    a_lin = a_ra;  % the 1st linearization is at the TOPP2-RA result
    b_lin = [];
    for k = 1:2
        problem = copp.solver.copp3_socp.Problem(robot, objectives_tv, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile_tv = copp.solver.copp3_socp.solve(problem, options);
        a_lin = profile_tv.a;
        b_lin = profile_tv.b;
    end
    [t_final_tv, t_s_tv] = copp.interpolation.s_to_t_topp3(s, profile_tv);
    ```

=== "C++"

    The constructor arguments are, in order: the `Robot`, the list of objectives, the reference profile for $a$, the start station, the boundary, the maximum number of stationary intervals at the start and end, the safeguard floor for $a$, and the reference profile for $b$ (when it is empty, direct linearization is used). `boundary` is the variable from the Quickstart, at rest at both ends.

    ```cpp
    const std::vector<copp::Objective> objectives_tv = {copp::objective::Time(1.0),
                                                        copp::objective::TotalVariationTorque(0.01, nu)};
    std::vector<double> a_lin = a_ra, b_lin;  // the 1st linearization is at the TOPP2-RA result
    copp::Profile3rd profile_tv;
    for (int k = 0; k < 2; ++k)
    {
        copp::solver::copp3_socp::Problem copp3_problem{
            robot, objectives_tv, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile_tv = copp::solver::copp3_socp::solve(copp3_problem, options);
        a_lin = profile_tv.a;
        b_lin = profile_tv.b;
    }
    const auto time_tv = copp::interpolation::s_to_t_topp3(s, profile_tv, 0.0);
    ```

=== "C"

    `empty` is the empty slice from the previous section, and `next` is the variable from the Quickstart.

    ```c
    const struct CoppObjective objectives_tv[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.01, empty, empty, (struct CoppSliceF64){nu, DIM}},
    };
    struct Copp3Problem copp3_problem = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len}, /* the 1st linearization is at the TOPP2-RA result */
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
        objectives_tv,
        2,
    };
    struct CoppProfile3rd profile_tv = {0};
    for (int k = 0; k < 2; ++k)
    {
        CHECK(copp3_socp(copp3_problem, options, &next));
        copp_profile_3rd_free(profile_tv);
        profile_tv = next;
        next = (struct CoppProfile3rd){0};
        copp3_problem.a_linearization = (struct CoppSliceF64){profile_tv.a.data, profile_tv.a.len};
        copp3_problem.b_linearization = (struct CoppSliceF64){profile_tv.b.data, profile_tv.b.len};
    }
    double t_final_tv = 0.0;
    struct CoppVecF64 t_s_tv = {0};
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){profile_tv.a.data, profile_tv.a.len},
                          (struct CoppSliceF64){profile_tv.b.data, profile_tv.b.len},
                          profile_tv.num_stationary_start,
                          profile_tv.num_stationary_end,
                          0.0,
                          &t_final_tv,
                          &t_s_tv));
    copp_vec_f64_free(t_s_tv);
    copp_profile_3rd_free(profile_tv);
    ```

With 2 linearizations, TOPP3-SOCP gives a terminal time of 2.6688 s. With torque total variation added, it is 2.6693 s, only 0.02% longer, and the jerk no longer switches back and forth; see the figure in [Comparison with time-optimal trajectories](#vs-time-optimal). COPP3-SOCP takes about 0.15 s per linearization, close to the roughly 0.11 s of TOPP3-SOCP.

## Choosing the weights { #weights }

- **Set the time weight to 1 and tune only the other terms.** Multiplying all weights by the same positive number does not change the optimal solution; only their ratios matter.
- **Fix the normalization factors first, then tune the weights.** With the choice above, $\nu_j\tau_j$ is the torque as a fraction of its limit, and thermal energy dissipation is measured in seconds (the time spent at the limit torque continuously), so you can compare it directly with the terminal time. To convert it to joules from the motor parameters, see [How to choose the weights and normalization factors](../examples/torque-thermal.md#weights).
- **Try a few weights a factor of 10 apart.** For example, solve once each with 0.01, 0.1, 1 and 10. Check how much the terminal time grows and how much the quantities you care about (thermal energy, peak torque, jerk switching) improve, then take the smallest weight that meets your requirements. In the thermal energy example above, raising the weight from 0.1 to 1 raises the extra time from 0.8% to 31%.
- **A weight that is too small may have no effect at all**, especially in third-order problems. With COPP3-SOCP in this example, a thermal energy weight of 0.1 or less gives the same result as TOPP3-SOCP; a weight of 0.5 takes 7% longer; a weight of 1 takes 23% longer and uses 54% less thermal energy. If you see no change, keep increasing the weight.
- **Try again after you change the path, the constraints or the normalization factors.** The size of each term depends on the path length and the machine model, so weights that work for one path may not suit another.

## Linear objective { #linear }

In the linear objective $\int(\alpha a+\beta b)\,\mathrm{d}s$, $\alpha$ and $\beta$ are given point by point. They express a preference for the speed on certain segments. The objective is minimized, so on segments with $\alpha>0$ the solver tends to make $a$ smaller, that is, to move more slowly.

- **Lengths.** `alpha` has one value per station. `beta` has one value per interval in COPP2-SOCP ($N$ in all) and one value per station in COPP3-SOCP ($N+1$ in all). A wrong length gives an error.
- **After discretization, it is a sum over stations, not multiplied by the interval length**, that is, $\sum_k\alpha_k a_k+\sum_k\beta_k b_k$. To approximate the integral above, set $\alpha_k=\alpha(s_k)\,\Delta s$ (where $\Delta s$ is the interval length; likewise for $\beta$). Otherwise, the denser the stations, the stronger this term: with $\alpha_k=1$ on the segment of the example below, the terminal time is 4.52 s with 1001 stations and 5.20 s with 2001 stations.
- **`beta` is usually 0.** Since $\mathrm{d}a/\mathrm{d}s=2b$, the integral of a constant $\beta$ over a segment depends only on the difference of $a$ between its two ends, so it is rarely needed.

The code below slows down the Quickstart trajectory on $s\in[0.4,0.6]$: on this segment it sets $\alpha_k=c\,\Delta s$ with $c=10$, and 0 elsewhere. The code style and imports are the same as in [Using COPP2-SOCP](#copp2).

=== "Rust"

    ```rust
    let c = 10.0; // penalty per unit of a and of s
    let ds = s[1] - s[0]; // uniform grid
    let alpha: Vec<f64> = s.iter().map(|&sk| if (0.4..=0.6).contains(&sk) { c * ds } else { 0.0 }).collect();
    let beta = vec![0.0; n - 1]; // COPP2: one value per interval
    let objectives_slow = [CoppObjective::Time(1.0), CoppObjective::Linear(1.0, &alpha, &beta)];
    let a_slow = {
        let problem = Copp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0), &objectives_slow).build()?;
        copp2_socp(&problem, &ClarabelOptionsBuilder::new().build()?)?
    };
    ```

=== "Python"

    ```python
    c = 10.0                                            # penalty per unit of a and of s
    slow = (s >= 0.4) & (s <= 0.6)                      # the region to slow down in
    alpha = np.where(slow, c * (s[1] - s[0]), 0.0)      # one value per station, times the interval length
    beta = np.zeros(n - 1)                              # COPP2: one value per interval
    objectives_slow = [copp.objective.Time(1.0), copp.objective.Linear(1.0, alpha, beta)]
    problem = copp.solver.copp2_socp.Problem(
        robot, objectives_slow, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
    )
    a_slow = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())
    ```

=== "Matlab"

    ```matlab
    c = 10;                                     % penalty per unit of a and of s
    slow = s >= 0.4 & s <= 0.6;                 % the region to slow down in
    alpha = c * (s(2) - s(1)) * double(slow);   % one value per station, times the interval length
    beta = zeros(n - 1, 1);                     % COPP2: one value per interval
    objectives_slow = {copp.objective.time(1.0), copp.objective.linear(1.0, alpha, beta)};
    problem = copp.solver.copp2_socp.Problem(robot, objectives_slow, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_slow = copp.solver.copp2_socp.solve(problem);
    ```

=== "C++"

    ```cpp
    const double c = 10.0;              // penalty per unit of a and of s
    std::vector<double> alpha(n, 0.0);  // one value per station
    for (std::size_t k = 0; k < n; ++k)
    {
        if (s[k] >= 0.4 && s[k] <= 0.6)
        {
            alpha[k] = c * (s[1] - s[0]);  // times the interval length
        }
    }
    const std::vector<double> beta(n - 1, 0.0);  // COPP2: one value per interval
    copp::solver::copp2_socp::Problem slow_problem{
        robot,
        {copp::objective::Time(1.0), copp::objective::Linear(1.0, alpha, beta)},
        copp::IndexInterval{0, n - 1},
        copp::Boundary2{0.0, 0.0}};
    const auto a_slow = copp::solver::copp2_socp::solve(slow_problem);
    ```

=== "C"

    `empty` and `copp2_options` are the variables from [Using COPP2-SOCP](#copp2).

    ```c
    const double c = 10.0;                     /* penalty per unit of a and of s */
    double alpha[NUM_S] = {0}, beta[NUM_S - 1] = {0}; /* COPP2: alpha per station, beta per interval */
    for (size_t k = 0; k < NUM_S; ++k)
    {
        if (s[k] >= 0.4 && s[k] <= 0.6)
        {
            alpha[k] = c * (s[1] - s[0]); /* times the interval length */
        }
    }
    const struct CoppObjective objectives_slow[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_LINEAR,
         1.0,
         (struct CoppSliceF64){alpha, NUM_S},
         (struct CoppSliceF64){beta, NUM_S - 1},
         empty},
    };
    struct Copp2Problem slow_problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives_slow, 2};
    struct CoppVecF64 a_slow = {0};
    CHECK(copp2_socp(slow_problem, copp2_options, &a_slow));
    copp_vec_f64_free(a_slow);
    ```

The terminal time grows from 2.337 s to 2.427 s (+3.8%). On this segment, $a$ was 0.14 to 0.30 and is now mostly around 0.14. Where no constraint is active, $t_\text{f}+c\int a\,\mathrm{d}s$ is smallest at $a=(2c)^{-2/3}$, which is 0.136 for $c=10$. This matches the result.

- **Choose $c$ from the target speed.** For $\dot{s}$ of about $v$ on this segment (for the conversion to joint velocities, see [Boundary Conditions](boundary.md#meaning)), set $c=1/(2v^3)$. With $c=100$, $a$ drops to about 0.03 and the motion takes 32% longer. With $c=1$, $(2c)^{-2/3}=0.63$, which is larger than $a$ of the time-optimal solution on this segment, so the result does not change.
- **A linear objective is only a preference.** It makes this segment tend to be slower, but it does not guarantee that the speed stays below a given value. If you must limit the speed, add a velocity constraint on this segment only (see [Asymmetric and piecewise constraints](constraints.md#asymmetric-piecewise)) and solve with TOPP2-RA.

## Comparison with time-optimal trajectories { #vs-time-optimal }

The figure below shows the acceleration (second order) and the jerk (third order) of axis 2 in the Quickstart example. The dashed lines are the constraints.

<figure markdown="span">
  ![Top: acceleration of axis 2, second-order time-optimal and with thermal energy added; bottom: jerk of axis 2, third-order time-optimal and with torque total variation added](../assets/images/guide/convex-compare.svg)
</figure>

- **Time-optimal trajectories run along the constraints.** The acceleration of the second-order time-optimal trajectory (TOPP2-RA) jumps directly between the upper and lower limits. The acceleration of the third-order time-optimal trajectory (TOPP3-SOCP) is continuous, but the jerk switches rapidly back and forth on some segments (for example, 0.8 to 1.3 s).
- **A very small term is enough to help.** In second order, adding thermal energy with weight 0.1 turns the jumps into ramps, and the motion takes 0.8% longer. In third order, adding torque total variation with weight 0.01 removes the back-and-forth switching, and the motion takes only 0.02% longer. With larger weights, the whole trajectory moves away from the constraint bounds and becomes gentler, but it also takes noticeably longer: with a thermal energy weight of 1, it takes 31% longer.
- **Computation is slower.** One COPP2-SOCP solve takes about 0.1 s, hundreds of times longer than TOPP2-RA. COPP3-SOCP takes about as long per linearization as TOPP3-SOCP. Use TOPP2-RA for online planning; when you need a general convex objective, you usually solve offline. For the trade-offs among the solvers, see [Choose a Solver](choose-solver.md#objective).
- **Verification is the same.** The results satisfy the same constraints at the stations as those of the time-optimal solvers. Check them as described in [Verify Results](verify.md).

More examples: [Torque Constraints and the Thermal Objective](../examples/torque-thermal.md) adds thermal energy dissipation on a two-link arm with inverse dynamics; [Second Order vs. Third Order](../examples/second-vs-third.md#step-5) uses torque total variation to suppress the back-and-forth switching of jerk on a seven-axis arm.
