# Third-Order Workflow

The third-order constraints of third-order problems (TOPP3-SOCP, TOPP3-LP, COPP3-SOCP) are nonconvex. The solver first linearizes them around a reference profile and solves a convex problem; the result then becomes the new reference profile, and repeating this a few times improves the result step by step. This page gives the complete workflow and explains how to choose the first reference profile, what `amax_substitute` does, how the two linearization modes differ, and how many times to iterate. For the principle of the linearization, see [Linearization of third-order constraints](../formulation/solver-guarantees.md#linearization).

## Complete workflow { #workflow }

1. **Second-order solve.** Solve TOPP2-RA under the same first-order and second-order constraints and boundary conditions to get `a_ra`.
2. **(Optional) Replace the upper bound on *a*.** Replace the upper bound given by the first-order constraints with `a_ra`; see [below](#amax-substitute).
3. **First linearization.** Use `a_ra` as the reference profile, linearize directly, and solve.
4. **Re-linearize.** Use $a$ and $b$ of the previous result as the reference profile, linearize adaptively, and solve again.
5. **Check convergence.** Stop when the terminal time improves by less than a set amount or the iteration limit is reached; otherwise go back to step 4.

Every result satisfies all constraints, so you can stop after any iteration. The code below solves the third-order problem of the quickstart with this workflow, replacing [steps 3 and 4](../get-started/quickstart.md#topp3-step-3) of the quickstart's third-order part: it stops when the terminal time improves by less than 1%, after at most 5 linearizations.

=== "Rust"

    Direct linearization is the default; `with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&b))` switches to adaptive linearization.

    ```rust
    let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
    let max_iterations = 5;
    let rel_tol = 0.01; // stop when t_f improves by less than 1 %
    // 1st linearization: direct, at the TOPP2-RA result
    let mut profile = {
        let problem = Topp3ProblemBuilder::new(&mut robot, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        topp3_socp(&problem, &options)?
    };
    let mut t_prev = s_to_t_topp3(&s, profile.as_parts(), 0.0)?.0;
    println!("linearization 1: t_f = {t_prev:.4} s");
    for k in 2..=max_iterations {
        // later ones: adaptive, at the previous result (a and b)
        profile = {
            let problem = Topp3ProblemBuilder::new(&mut robot, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                .build_with_linearization()?;
            topp3_socp(&problem, &options)?
        };
        let t_final = s_to_t_topp3(&s, profile.as_parts(), 0.0)?.0;
        println!("linearization {k}: t_f = {t_final:.4} s");
        if t_prev - t_final < rel_tol * t_final {
            break;
        }
        t_prev = t_final;
    }
    ```

=== "Python"

    Passing `b_linearization` gives adaptive linearization; omitting it or passing `None` gives direct linearization.

    ```python
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    max_iterations = 5
    rel_tol = 0.01               # stop when t_f improves by less than 1 %
    a_lin, b_lin = a_ra, None    # 1st linearization: direct, at the TOPP2-RA result
    for k in range(1, max_iterations + 1):
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
        t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        print(f"linearization {k}: t_f = {t_final3:.4f} s")
        if k > 1 and t_prev - t_final3 < rel_tol * t_final3:
            break
        a_lin, b_lin = profile.a, profile.b    # later ones: adaptive, at the previous result
        t_prev = t_final3
    ```

=== "Matlab"

    Passing `b_linearization` gives adaptive linearization; omitting it or passing `[]` gives direct linearization.

    ```matlab
    options = copp.solver.topp3_socp.Options();
    max_iterations = 5;
    rel_tol = 0.01;   % stop when t_f improves by less than 1 %
    a_lin = a_ra;     % 1st linearization: direct, at the TOPP2-RA result
    b_lin = [];
    for k = 1:max_iterations
        problem = copp.solver.topp3_socp.Problem(robot, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile = copp.solver.topp3_socp.solve(problem, options);
        [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
        fprintf("linearization %d: t_f = %.4f s\n", k, t_final3);
        if k > 1 && t_prev - t_final3 < rel_tol * t_final3
            break
        end
        a_lin = profile.a;   % later ones: adaptive, at the previous result
        b_lin = profile.b;
        t_prev = t_final3;
    end
    ```

=== "C++"

    The last argument of the constructor is the $b$ reference profile: nonempty gives adaptive linearization, empty gives direct linearization.

    ```cpp
    copp::clarabel::Options options;
    options.allow_almost_solved = true;
    const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
    const int max_iterations = 5;
    const double rel_tol = 0.01;              // stop when t_f improves by less than 1 %
    std::vector<double> a_lin = a_ra, b_lin;  // 1st linearization: direct, at the TOPP2-RA result
    copp::Profile3rd profile;
    double t_prev = 0.0;
    for (int k = 1; k <= max_iterations; ++k)
    {
        copp::solver::topp3::Problem problem3{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile = copp::solver::topp3_socp::solve(problem3, options);
        const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
        std::printf("linearization %d: t_f = %.4f s\n", k, t_final);
        if (k > 1 && t_prev - t_final < rel_tol * t_final)
        {
            break;
        }
        a_lin = profile.a;  // later ones: adaptive, at the previous result
        b_lin = profile.b;
        t_prev = t_final;
    }
    ```

=== "C"

    A nonempty `b_linearization` field gives adaptive linearization; an empty slice gives direct linearization. `profile` and `next` are the variables from the quickstart.

    ```c
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.allow_almost_solved = true;
    const int max_iterations = 5;
    const double rel_tol = 0.01; /* stop when t_f improves by less than 1 % */
    struct Topp3Problem problem3 = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len}, /* 1st linearization: direct, at the TOPP2-RA result */
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
    };
    double t_prev = 0.0;
    for (int k = 1; k <= max_iterations; ++k)
    {
        CHECK(topp3_socp(problem3, options, &next));
        copp_profile_3rd_free(profile);
        profile = next;
        next = (struct CoppProfile3rd){0};
        double t_final = 0.0;
        struct CoppVecF64 t_s_k = {0};
        CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                              (struct CoppSliceF64){profile.a.data, profile.a.len},
                              (struct CoppSliceF64){profile.b.data, profile.b.len},
                              profile.num_stationary_start,
                              profile.num_stationary_end,
                              0.0,
                              &t_final,
                              &t_s_k));
        copp_vec_f64_free(t_s_k);
        printf("linearization %d: t_f = %.4f s\n", k, t_final);
        if (k > 1 && t_prev - t_final < rel_tol * t_final)
        {
            break;
        }
        /* later ones: adaptive, at the previous result */
        problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
        problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        t_prev = t_final;
    }
    ```

In this example the iteration stops after 3 linearizations; the third is only 0.026 s shorter than the second, less than 1%:

```text
linearization 1: t_f = 2.9074 s
linearization 2: t_f = 2.6688 s
linearization 3: t_f = 2.6433 s
```

COPP3-SOCP follows the same workflow; its problem only has an additional list of objectives. See [General Convex Objectives](convex-objective.md#copp3).

## The first reference profile { #reference }

The reference profile $a_\text{lin}$ of the first linearization has one value per station; its length equals the number of stations in the solve range.

- **Usually use the TOPP2-RA result.** A third-order problem adds third-order constraints such as jerk limits, so its solution generally does not exceed the TOPP2-RA result, and the cap $a\le 3a_\text{lin}$ that comes with direct linearization does not come into play. The result is already available from step 1 and needs no tuning.
- **The reference profile affects the first result, and whether the problem can be solved at all.** Whenever the solve succeeds, the result satisfies the constraints, but the farther the reference profile is from the solution, the more conservative the result. With an unsuitable reference profile, the linearized problem may also be infeasible, especially when the start or end state is not at rest (see [Iteration](../formulation/solver-guarantees.md#iteration)). The table below gives the terminal time (s) for several reference profiles in the quickstart example, with adaptive linearization from the second linearization on:

| Reference profile                     |   1st |   2nd |   3rd |   5th |
| ------------------------------------- | ----: | ----: | ----: | ----: |
| TOPP2-RA result                       | 2.907 | 2.669 | 2.643 | 2.637 |
| 0.1 × the TOPP2-RA result             | 4.462 | 2.660 | 2.638 | 2.637 |
| 10 × the TOPP2-RA result              | 4.296 | 2.745 | 2.666 | 2.638 |
| Constant: mean of the TOPP2-RA result | 2.701 | 2.639 | 2.637 | 2.637 |

- **A reference profile that is too small holds the solution down; one that is too large makes the linearization conservative.** At 0.1 times, the solution cannot exceed 3 times the reference profile anywhere, and the first terminal time is 4.462 s. At 10 times, the tangent is too far from the solution: the first terminal time is 4.296 s, and convergence is slower afterwards.
- **The differences shrink quickly with iteration**: by the fifth linearization, all reference profiles in the table give almost the same result. In this example the constant reference profile even gives a better first result than the TOPP2-RA result, but a constant holds the solution down wherever the solution would exceed 3 times the constant. The TOPP2-RA result is generally no lower than the third-order solution and has no such problem, which makes it the right default.
- **When a third-order result is already available, use it as the reference profile**, and pass its $b$ as well, so that the first linearization is already adaptive. For example, when you re-solve part of a path, use the corresponding part of the third-order result for the whole path as the reference; see [Joining segments: third-order algorithms](boundary.md#junction-3rd).

## Replace the upper bound on *a* { #amax-substitute }

`amax_substitute` replaces the upper bound on $a$ at each station, that is, the upper bound given by first-order constraints such as velocity limits, with a given profile (usually the TOPP2-RA result). The solution of a third-order problem generally does not exceed the TOPP2-RA result, so the replacement hardly changes the result; it only narrows the search range. Its main purpose is to make adaptive linearization effective:

- **Adaptive linearization needs a finite upper bound.** Constraint rows with slack are linearized at the upper bound on $a$. At a station without a first-order constraint such as a velocity limit, the upper bound is infinite, and these rows fall back to direct linearization. With the velocity limits removed from the quickstart example, the second linearization gives a terminal time of 2.719 s without the replacement, about the same as direct linearization, and 2.669 s with it.
- **When finite upper bounds already exist, the result is almost the same with or without the replacement.** The quickstart example has velocity limits; with and without the replacement, the terminal times of every linearization differ by less than 0.001 s.

=== "Rust"

    ```rust
    robot.constraints.amax_substitute(&a_ra, 0)?; // TOPP2-RA result on this robot, same boundary conditions
    ```

=== "Python"

    ```python
    robot.constraints.amax_substitute(a_ra, 0)  # TOPP2-RA result on this robot, same boundary conditions
    ```

=== "Matlab"

    Matlab has no `amax_substitute`; adding $a\le a_\text{ra}$ as a low-level first-order constraint has the same effect. A low-level first-order constraint is combined with the existing upper bound by taking the smaller value, so it never relaxes the constraints. Its upper bound must be positive, so points where `a_ra` is 0 (the end points at rest) are set to `inf`. `a_ra` is a column vector and must be transposed into a row vector; see the note in [Composite velocity](constraints.md#raw-velocity).

    ```matlab
    amax = a_ra.';         % TOPP2-RA result on this robot, same boundary conditions; 1-by-n
    amax(amax <= 0) = inf; % the bound must be positive: no extra bound at the rest end points
    robot.add_raw_constraint_1st(amax);
    ```

=== "C++"

    ```cpp
    robot.constraints().amax_substitute(a_ra, 0);  // TOPP2-RA result on this robot, same boundary conditions
    ```

=== "C"

    ```c
    /* TOPP2-RA result on this robot, same boundary conditions */
    CHECK(copp_robot_amax_substitute(robot, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0));
    ```

When using it, note the following:

- **It replaces the bound; it does not take the smaller value.** If the profile you pass is larger than the original upper bound, the first-order constraints are in effect relaxed, and `exceed_topp2` and `exceed_topp3` check against the replaced upper bound, so they cannot detect it. For example, change the velocity limit of the quickstart to 0.3 m/s, solve TOPP2-RA, call `amax_substitute` with twice the result, and solve TOPP2-RA again: the axis velocity reaches 0.424 m/s, 41% above the limit, while `exceed_topp2` reports no violation. So pass only a TOPP2-RA result solved on the same `Robot` under the same constraints. To rule out misuse, you can also add $a\le a_\text{ra}$ as a low-level first-order constraint, as in Matlab (for each language, see [Composite velocity](constraints.md#raw-velocity)); it takes the smaller value with the existing upper bound and never relaxes the constraints.
- **Use the same boundary conditions.** When the start or end state of the third-order problem is not at rest, solve TOPP2-RA with the same $a$ boundary too. A TOPP2-RA result solved from rest is low near the start and end, and using it to replace the upper bound may cut off part of the third-order problem's solutions.
- **It replaces the constraints stored in the `Robot`**, so every later solve on this `Robot` uses the replaced upper bound.

## Direct and adaptive linearization { #modes }

|                     | Direct linearization                                    | Adaptive linearization                                                                                  |
| ------------------- | ------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| Reference           | $a_\text{lin}$                                          | $a$ and $b$ of the previous third-order result                                                          |
| Linearization point | All constraint rows at a station at $a_{\text{lin},k}$  | Chosen row by row: rows with slack are linearized higher, rows close to their limit stay near the reference |
| Cap                 | $a_k\le 3a_{\text{lin},k}$                              | No such cap                                                                                             |
| Typical use         | First linearization                                     | From the second on                                                                                      |

With either mode, the previous result stays feasible in the new linearized problem, so re-linearizing around it never makes the objective value worse. In the quickstart example, the terminal times (s) of each linearization with the two modes are:

| Linearization            |     1 |     2 |     3 |     4 |     5 |
| ------------------------ | ----: | ----: | ----: | ----: | ----: |
| Adaptive from the 2nd on | 2.907 | 2.669 | 2.643 | 2.638 | 2.637 |
| Always direct            | 2.907 | 2.719 | 2.652 | 2.638 | 2.637 |

- **Adaptive linearization converges faster**, and both end up at the same value. In a problem that starts and ends at rest, $a$ is close to 0 near the start and the end, and that is where the cap $a\le 3a_\text{lin}$ of direct linearization bites most. When $a$ stays far from 0, the two give very similar results.
- **Both take about the same time per linearization**, about 0.1 s each in this example.
- **The $b$ reference profile must come from a third-order result**: the same result as the $a$ reference profile, with the same length (a different length raises an error). The $b$ of a TOPP2-RA result is defined per interval and does not satisfy the third-order discrete relations, so it cannot be used instead. In this example, adaptive linearization with a $b$ obtained by differencing the TOPP2-RA result changed the first terminal time from 2.907 s to 4.584 s.
- **Adaptive linearization needs a finite upper bound on *a***; see [Replace the upper bound on *a*](#amax-substitute).

## Number of iterations and convergence { #iterations }

- **Usually linearize 2 to 3 times.** The second linearization usually recovers most of the gap: in the quickstart example, the first result is 10.2% above the converged value, the second 1.2% and the third 0.23% (see [Quickstart, step 4](../get-started/quickstart.md#topp3-step-4)). The tighter the jerk limits, the more conservative the first result, and the more worthwhile one or two extra iterations are; see [Second Order vs. Third Order](../examples/second-vs-third.md#results).
- **Judge convergence by the improvement between consecutive linearizations.** For TOPP3-SOCP, look at the terminal time, as in the code above. The objective of COPP3-SOCP is not only time, so look at the improvement of the objective value: the expert solve functions (`solve_expert`; `copp3_socp_expert` in Rust and C) return the objective value in the result.
- **Computation time is proportional to the number of linearizations**, about 0.1 s each in this example. When computation time is limited, a fixed number of linearizations (for example 2) makes it easier to predict.
- **Every result can be used directly.** If a later solve fails, use the result of the previous one.
- **TOPP3-LP iterates the same way.** In this example its terminal time equals that of TOPP3-SOCP at every linearization, at about 0.07 s each. It only guarantees that $\int a\,\mathrm{d}s$ does not get worse; see [Iteration](../formulation/solver-guarantees.md#iteration).
