# Second Order vs. Third Order

On one 7-joint path, this example first computes a second-order trajectory with TOPP2-RA, then adds jerk constraints to compute third-order trajectories, tightening the jerk limit step by step from loose to tight. The page answers four questions:

- How much longer does the motion take once jerk constraints are added?
- How many linearizations does a third-order problem need?
- How do you choose between TOPP3-SOCP and TOPP3-LP?
- How do you suppress the back-and-forth switching of jerk in a time-optimal third-order trajectory?

Why third-order problems are linearized and how the iteration works is explained in [Third-order trajectory](../get-started/quickstart.md#third-order) in the Quickstart and is not repeated here. For the complete program, see [Full code](#full-code).

## Problem setup { #setup }

A 7-joint arm starts at rest, moves through 10 joint-space waypoints and stops. So that all five languages generate the same path, the waypoints are given by a formula:

$$
q_{k,j}=0.5\sin\left(1.9k+2.7j+0.37kj\right),\qquad k=0,\dots,9,\quad j=0,\dots,6,
$$

where $k$ is the waypoint index and $j$ is the joint index (both starting from 0), in rad. All joint angles lie within $\pm 0.5\ \text{rad}$ and look nearly random.

All joints have the same constraints, with symmetric upper and lower limits:

| Constraint             | Limit                                 |
| ---------------------- | ------------------------------------- |
| Velocity               | 2 rad/s                               |
| Acceleration $A$       | 10 rad/s²                             |
| Jerk $J$ (third order) | 1000, 100, 10 rad/s³ (three settings) |

A jerk limit is easier to grasp when converted into a time: the acceleration changes at a rate of at most $J$, so rising from 0 to its limit $A$ takes at least $A/J$. For the three settings above, this is 10 ms, 0.1 s and 1 s. The acceleration of a second-order trajectory can jump, which amounts to $J=\infty$. Estimated by 1 ms finite differences, the peak jerk of the second-order trajectory in this example exceeds 4000 rad/s³.

## Step 1: Generate the waypoints from the formula { #step-1 }

=== "Rust"

    `DMatrix::from_fn` fills the entries one by one by (row, column), that is (joint, waypoint), so each column is a waypoint. Add `nalgebra = "0.35"` to `Cargo.toml`.

    ```rust
    // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    let waypoints = DMatrix::from_fn(DIM, NUM_WAYPOINTS, |j, k| {
        let (j, k) = (j as f64, k as f64); // joint index, waypoint index
        0.5 * (1.9 * k + 2.7 * j + 0.37 * k * j).sin()
    }); // one waypoint per column
    let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;
    ```

=== "Python"

    Each row of `waypoints` is a waypoint.

    ```python
    # Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    dim, num_waypoints = 7, 10
    k = np.arange(num_waypoints)[:, None]  # waypoint index
    j = np.arange(dim)[None, :]  # joint index
    waypoints = 0.5 * np.sin(1.9 * k + 2.7 * j + 0.37 * k * j)  # one waypoint per row
    path = copp.Path.from_waypoints_interpolating(waypoints)
    ```

=== "Matlab"

    `ndgrid` builds the grid of joint indices and waypoint indices; each column of `waypoints` is a waypoint.

    ```matlab
    % Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    dim = 7;
    num_waypoints = 10;
    [j, k] = ndgrid(0:dim-1, 0:num_waypoints-1);   % joint index, waypoint index
    waypoints = 0.5 * sin(1.9 * k + 2.7 * j + 0.37 * k .* j);   % one waypoint per column
    path = copp.Path.from_waypoints_interpolating(waypoints);
    ```

=== "C++"

    ```cpp
    // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    std::vector<double> waypoints(dim * num_waypoints); // column-major, one waypoint per column
    for (std::size_t k = 0; k < num_waypoints; ++k)     // waypoint index
    {
        for (std::size_t j = 0; j < dim; ++j) // joint index
        {
            const double kd = static_cast<double>(k), jd = static_cast<double>(j);
            waypoints[j + k * dim] = 0.5 * std::sin(1.9 * kd + 2.7 * jd + 0.37 * kd * jd);
        }
    }
    auto path = copp::Path::from_waypoints_interpolating(
        copp::MatrixView::column_major(waypoints.data(), dim, num_waypoints));
    ```

=== "C"

    ```c
    /* Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path */
    double waypoints[DIM * NUM_WAYPOINTS]; /* column-major, one waypoint per column */
    for (size_t k = 0; k < NUM_WAYPOINTS; ++k) /* waypoint index */
    {
        for (size_t j = 0; j < DIM; ++j) /* joint index */
        {
            waypoints[j + k * DIM] = 0.5 * sin(1.9 * (double)k + 2.7 * (double)j + 0.37 * (double)(k * j));
        }
    }
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));
    ```

## Step 2: Build the Robot and solve TOPP2-RA { #step-2 }

The later steps build `Robot` again and again with different jerk limits, so this is written as a function: it always adds the velocity and acceleration constraints, and adds jerk constraints only when a jerk limit is given. Then, without jerk constraints, solve TOPP2-RA to get the second-order trajectory; its $a(s)$ is used again in step 3 as the reference profile for linearization.

=== "Rust"

    When `jerk` is `None`, no jerk constraints are added.

    ```rust
    // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    fn build_robot(path: &Path, s: &[f64], jerk: Option<f64>) -> Result<Robot<usize>, CoppError> {
        let mut robot = Robot::with_capacity(DIM, N);
        robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
        robot
            .with_axial_velocity((&[VEL_MAX; DIM][..], N), (&[-VEL_MAX; DIM][..], N), 0)?
            .with_axial_acceleration((&[ACC_MAX; DIM][..], N), (&[-ACC_MAX; DIM][..], N), 0)?;
        if let Some(jerk) = jerk {
            robot.with_axial_jerk((&[jerk; DIM][..], N), (&[-jerk; DIM][..], N), 0)?;
        }
        Ok(robot)
    }

    let robot2 = build_robot(&path, &s, None)?;
    let problem2 = Topp2ProblemBuilder::new(&robot2, (0, N - 1), (0.0, 0.0)).build()?;
    let a_ra = topp2_ra(&problem2, &ReachSet2OptionsBuilder::new().build()?)?;
    let (t_final2, _) = s_to_t_topp2(&s, &a_ra, 0.0)?;
    println!("TOPP2-RA: t_f = {t_final2:.3} s");
    ```

=== "Python"

    When `jerk` is `None`, no jerk constraints are added.

    ```python
    # Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    def build_robot(jerk=None):
        robot = copp.Robot(dim, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
        if jerk is not None:
            jerk_max = np.full(dim, jerk)
            robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
        return robot


    robot2 = build_robot()
    problem2 = copp.solver.topp2_ra.Problem(
        robot2.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
    )
    a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options())
    t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    print(f"TOPP2-RA: t_f = {t_final2:.3f} s")
    ```

=== "Matlab"

    When `jerk` is `[]`, no jerk constraints are added. The function is defined at the end of the script.

    ```matlab
    robot2 = build_robot(path, s, vel_max, acc_max, []);
    problem2 = copp.solver.topp2_ra.Problem(robot2, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options());
    t_final2 = copp.interpolation.s_to_t_topp2(s, a_ra);
    fprintf("TOPP2-RA: t_f = %.3f s\n", t_final2);

    % Step 2: velocity and acceleration limits; jerk limits only when jerk is not empty
    function robot = build_robot(path, s, vel, acc, jerk)
        robot = copp.Robot(numel(vel), Capacity=numel(s));
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        robot.add_velocity_limits(vel, -vel);
        robot.add_acceleration_limits(acc, -acc);
        if ~isempty(jerk)
            jerk_max = jerk * ones(numel(vel), 1);
            robot.add_jerk_limits(jerk_max, -jerk_max);
        end
    end
    ```

=== "C++"

    When `jerk` is `std::nullopt`, no jerk constraints are added.

    ```cpp
    // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s, std::optional<double> jerk)
    {
        copp::Robot robot(dim, n);
        robot.append_s(s).set_q_from_path_3rd(path, 0, n);
        robot.add_velocity_limits(std::vector<double>(dim, vel_max), std::vector<double>(dim, -vel_max), 0, n)
            .add_acceleration_limits(std::vector<double>(dim, acc_max), std::vector<double>(dim, -acc_max), 0, n);
        if (jerk)
        {
            robot.add_jerk_limits(std::vector<double>(dim, *jerk), std::vector<double>(dim, -*jerk), 0, n);
        }
        return robot;
    }

    copp::Robot robot2 = build_robot(path, s, std::nullopt);
    copp::solver::topp2_ra::Problem problem2{robot2.constraints(), copp::IndexInterval{0, n - 1},
                                             copp::Boundary2{0.0, 0.0}};
    auto a_ra = copp::solver::topp2_ra::solve(problem2);
    const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0).t_final;
    std::printf("TOPP2-RA: t_f = %.3f s\n", t_final2);
    ```

=== "C"

    When `jerk` is not greater than 0, no jerk constraints are added.

    ```c
    /* Step 2: velocity and acceleration limits; jerk limits only when jerk > 0 */
    static void fill_limits(double value, double upper[DIM], double lower[DIM])
    {
        for (size_t j = 0; j < DIM; ++j)
        {
            upper[j] = value;
            lower[j] = -value;
        }
    }

    static enum CoppStatus build_robot(const struct CoppPath *path, const double *s, double jerk,
                                       struct CoppRobot **out)
    {
        double upper[DIM], lower[DIM];
        struct CoppRobot *robot = NULL;
        enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
        if (status == COPP_STATUS_OK)
            status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
        if (status == COPP_STATUS_OK)
            status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
        fill_limits(VEL_MAX, upper, lower);
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        fill_limits(ACC_MAX, upper, lower);
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        if (jerk > 0.0)
        {
            fill_limits(jerk, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_jerk_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        }
        if (status != COPP_STATUS_OK)
        {
            copp_robot_free(robot);
            return status;
        }
        *out = robot;
        return COPP_STATUS_OK;
    }

    CHECK(build_robot(path, s, 0.0, &robot2));
    struct Topp2RaOptions options2;
    CHECK(topp2_ra_default_options(&options2));
    struct Topp2Problem problem2 = {robot2, 0, NUM_S - 1, 0.0, 0.0};
    CHECK(topp2_ra(problem2, options2, &a_ra));
    double t_final2 = 0.0;
    CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){a_ra.data, a_ra.len},
                          0.0,
                          &t_final2,
                          &t_s2));
    printf("TOPP2-RA: t_f = %.3f s\n", t_final2);
    ```

The second-order trajectory takes $t_\text{f}=6.049\ \text{s}$. One TOPP2-RA solve takes about 0.5 ms.

## Step 3: Wrap the third-order solve in a function { #step-3 }

The "linearize, solve, linearize again, solve again" procedure from the Quickstart is written as a function that takes the solver as a parameter and records the terminal time after each solve:

- the first solve uses direct linearization, with the $a(s)$ of TOPP2-RA as the reference profile;
- from the second solve on, it passes in the $a$ and $b$ of the previous solution and uses adaptive linearization.

TOPP3-SOCP and TOPP3-LP take the same problem description (`Problem`) and differ only in the solve function, so the same function can call either solver.

=== "Rust"

    The solver has the function-pointer type `Topp3Solver`; both `topp3_socp` and `topp3_lp` can be passed in.

    ```rust
    // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    type Topp3Solver = fn(&Topp3Problem, &ClarabelOptions) -> Result<Topp3Profile, CoppError>;

    fn solve_topp3(
        robot: &mut Robot<usize>,
        s: &[f64],
        a_ra: &[f64],
        solver: Topp3Solver,
        num_iterations: usize,
    ) -> Result<Vec<f64>, CoppError> {
        let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
        let mut t_finals = Vec::with_capacity(num_iterations);
        let mut previous: Option<Topp3Profile> = None;
        for _ in 0..num_iterations {
            let profile = {
                // Direct linearization on the first solve, adaptive from the second
                let (a_lin, mode) = match &previous {
                    None => (a_ra, LinearizationModeTopp3::Direct),
                    Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                };
                let problem = Topp3ProblemBuilder::new(robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(mode)
                    .build_with_linearization()?;
                solver(&problem, &options)?
            };
            t_finals.push(s_to_t_topp3(s, profile.as_parts(), 0.0)?.0);
            previous = Some(profile);
        }
        Ok(t_finals)
    }
    ```

=== "Python"

    `solver` is the module `copp.solver.topp3_socp` or `copp.solver.topp3_lp`; both provide `Options`, `Problem` and `solve`. `b_linearization=None` means direct linearization.

    ```python
    # Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    def solve_topp3(robot, solver, num_iterations):
        options = solver.Options(allow_almost_solved=True)
        a_lin, b_lin, t_finals = a_ra, None, []
        for _ in range(num_iterations):
            problem = solver.Problem(
                robot.constraints,
                a_lin,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=b_lin,  # None on the first solve, adaptive from the second
            )
            profile = solver.solve(problem, options)
            t_finals.append(copp.interpolation.s_to_t_topp3(s, profile, 0.0)[0])
            a_lin, b_lin = profile.a, profile.b
        return t_finals
    ```

=== "Matlab"

    `solve` is the function handle `@copp.solver.topp3_socp.solve` or `@copp.solver.topp3_lp.solve`. `copp.solver.topp3.Problem` is the problem description shared by both solvers; `b_linearization=[]` means direct linearization.

    ```matlab
    % Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    function t_finals = solve_topp3(robot, s, a_ra, solve, num_iterations)
        a_lin = a_ra;
        b_lin = [];   % empty: direct linearization on the first solve
        t_finals = zeros(1, num_iterations);
        for i = 1:num_iterations
            problem = copp.solver.topp3.Problem(robot, a_lin, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
            profile = solve(problem);   % default options; allow_almost_solved is true
            t_finals(i) = copp.interpolation.s_to_t_topp3(s, profile);
            a_lin = profile.a;
            b_lin = profile.b;   % adaptive linearization from the second solve
        end
    end
    ```

=== "C++"

    The solver has the function-pointer type `Topp3Solver`; when it receives `topp3_socp::solve` or `topp3_lp::solve`, the matching overload is selected automatically. An empty `b_lin` means direct linearization.

    ```cpp
    // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    using Topp3Solver = copp::Profile3rd (*)(const copp::solver::topp3::Problem &, const copp::clarabel::Options &);

    std::vector<double> solve_topp3(copp::Robot &robot, const std::vector<double> &s,
                                    const std::vector<double> &a_ra, Topp3Solver solver, int num_iterations)
    {
        copp::clarabel::Options options;
        options.allow_almost_solved = true;
        const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
        std::vector<double> a_lin = a_ra, b_lin; // empty b_lin: direct linearization on the first solve
        std::vector<double> t_finals;
        for (int i = 0; i < num_iterations; ++i)
        {
            copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
            auto profile = solver(problem, options);
            t_finals.push_back(copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final);
            a_lin = profile.a;
            b_lin = profile.b; // adaptive linearization from the second solve
        }
        return t_finals;
    }
    ```

=== "C"

    The solver has the function-pointer type `Topp3Solver`; both `topp3_socp` and `topp3_lp` can be passed in. An empty `b_linearization` means direct linearization.

    ```c
    /* Step 3: linearize num_iterations times with the given solver, write t_f after each solve */
    typedef enum CoppStatus (*Topp3Solver)(struct Topp3Problem, struct CoppClarabelOptions,
                                           struct CoppProfile3rd *);

    static enum CoppStatus solve_topp3(struct CoppRobot *robot, const double *s, struct CoppVecF64 a_ra,
                                       Topp3Solver solver, size_t num_iterations, double *t_finals)
    {
        struct CoppClarabelOptions options;
        struct CoppProfile3rd profile = {0}, next = {0};
        struct CoppVecF64 t_s = {0};
        enum CoppStatus status = copp_clarabel_default_options(&options);
        options.allow_almost_solved = true;
        struct Topp3Problem problem = {
            robot,
            0,
            (struct CoppSliceF64){a_ra.data, a_ra.len},
            0.0, 0.0, /* a_start, a_final */
            0.0, 0.0, /* b_start, b_final */
            1, 1,     /* num_stationary_max_start, num_stationary_max_end */
            1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
        };
        for (size_t i = 0; i < num_iterations && status == COPP_STATUS_OK; ++i)
        {
            status = solver(problem, options, &next);
            if (status != COPP_STATUS_OK)
                break;
            copp_profile_3rd_free(profile);
            profile = next;
            next = (struct CoppProfile3rd){0};
            copp_vec_f64_free(t_s);
            t_s = (struct CoppVecF64){0};
            status = copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                     (struct CoppSliceF64){profile.a.data, profile.a.len},
                                     (struct CoppSliceF64){profile.b.data, profile.b.len},
                                     profile.num_stationary_start,
                                     profile.num_stationary_end,
                                     0.0,
                                     &t_finals[i],
                                     &t_s);
            /* adaptive linearization from the second solve */
            problem.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
            problem.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        }
        copp_vec_f64_free(t_s);
        copp_profile_3rd_free(profile);
        return status;
    }
    ```

## Step 4: Tighten the jerk limit and compare the two solvers { #step-4 }

For each of the three jerk limits 1000, 100 and 10 rad/s³, linearize 3 times with TOPP3-SOCP and 3 times with TOPP3-LP, and record the terminal times and the computation time.

=== "Rust"

    ```rust
    // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    let solvers: [(&str, Topp3Solver); 2] = [("TOPP3-SOCP", topp3_socp), ("TOPP3-LP", topp3_lp)];
    for jerk in [1000.0, 100.0, 10.0] {
        let mut robot = build_robot(&path, &s, Some(jerk))?;
        for (name, solver) in solvers {
            let start = Instant::now();
            let t_finals = solve_topp3(&mut robot, &s, &a_ra, solver, 3)?;
            let elapsed_ms = 1e3 * start.elapsed().as_secs_f64();
            let increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            let t_text: Vec<String> = t_finals.iter().map(|t| format!("{t:.3}")).collect();
            println!(
                "jerk_max = {jerk:4.0}: {name:<10} t_f = {} s ({increase:+.1} %), {elapsed_ms:.0} ms",
                t_text.join(" / ")
            );
        }
    }
    ```

=== "Python"

    ```python
    # Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    solvers = [("TOPP3-SOCP", copp.solver.topp3_socp), ("TOPP3-LP", copp.solver.topp3_lp)]
    for jerk in [1000.0, 100.0, 10.0]:
        robot = build_robot(jerk)
        for name, solver in solvers:
            start = time.perf_counter()
            t_finals = solve_topp3(robot, solver, 3)
            elapsed_ms = 1e3 * (time.perf_counter() - start)
            increase = 100.0 * (t_finals[-1] / t_final2 - 1.0)
            print(
                f"jerk_max = {jerk:4.0f}: {name:<10} t_f = "
                + " / ".join(f"{t:.3f}" for t in t_finals)
                + f" s ({increase:+.1f} %), {elapsed_ms:.0f} ms"
            )
    ```

=== "Matlab"

    ```matlab
    % Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    solvers = {"TOPP3-SOCP", @copp.solver.topp3_socp.solve; "TOPP3-LP", @copp.solver.topp3_lp.solve};
    for jerk = [1000, 100, 10]
        robot = build_robot(path, s, vel_max, acc_max, jerk);
        for m = 1:size(solvers, 1)
            tic;
            t_finals = solve_topp3(robot, s, a_ra, solvers{m, 2}, 3);
            elapsed_ms = 1e3 * toc;
            increase = 100 * (t_finals(end) / t_final2 - 1);
            fprintf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", ...
                jerk, solvers{m, 1}, t_finals, increase, elapsed_ms);
        end
    end
    ```

=== "C++"

    ```cpp
    // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    const struct
    {
        const char *name;
        Topp3Solver solve;
    } solvers[] = {{"TOPP3-SOCP", copp::solver::topp3_socp::solve}, {"TOPP3-LP", copp::solver::topp3_lp::solve}};
    for (double jerk : {1000.0, 100.0, 10.0})
    {
        copp::Robot robot = build_robot(path, s, jerk);
        for (const auto &solver : solvers)
        {
            const auto start = std::chrono::steady_clock::now();
            auto t_finals = solve_topp3(robot, s, a_ra, solver.solve, 3);
            const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
            const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            std::printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerk,
                        solver.name, t_finals[0], t_finals[1], t_finals[2], increase, elapsed.count());
        }
    }
    ```

=== "C"

    ```c
    /* Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each */
    const char *names[2] = {"TOPP3-SOCP", "TOPP3-LP"};
    const Topp3Solver solvers[2] = {topp3_socp, topp3_lp};
    const double jerks[3] = {1000.0, 100.0, 10.0};
    for (size_t i = 0; i < 3; ++i)
    {
        CHECK(build_robot(path, s, jerks[i], &robot));
        for (size_t m = 0; m < 2; ++m)
        {
            double t_finals[3];
            const double start = wall_ms();
            CHECK(solve_topp3(robot, s, a_ra, solvers[m], 3, t_finals));
            const double elapsed_ms = wall_ms() - start;
            const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerks[i],
                   names[m], t_finals[0], t_finals[1], t_finals[2], increase, elapsed_ms);
        }
        copp_robot_free(robot);
        robot = NULL;
    }
    ```

The terminal times from the two solvers are identical to three decimal places:

| Jerk limit $J$ (rad/s³) | $A/J$ | 1 linearization | 2 linearizations | 3 linearizations | Extra time vs. second order |
| ----------------------: | ----: | --------------: | ---------------: | ---------------: | --------------------------: |
|                    1000 | 10 ms |         6.082 s |          6.071 s |          6.069 s |                        0.3% |
|                     100 | 0.1 s |         6.347 s |          6.230 s |          6.211 s |                        2.7% |
|                      10 |   1 s |        11.526 s |          9.971 s |          9.851 s |                       62.9% |

## Step 5: Suppress the back-and-forth switching of jerk { #step-5 }

In the third-order trajectories from step 4, the jerk switches rapidly back and forth between positive and negative values over some intervals (see the figures in [Results](#results)); this is common in time-optimal solutions. Switching to COPP3-SOCP and adding a very small `TotalVariationTorque` objective on top of the time suppresses it:

$$
\min\quad t_\text{f}+w\sum_{j}\nu_j\sum_{k}\bigl|\tau_j(s_{k+1})-\tau_j(s_k)\bigr|.
$$

This example sets no inverse dynamics, so COPP computes the torque as $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$, and the second term is simply the total variation of each joint's acceleration along the path: every back-and-forth switch of the jerk adds one more rise and fall of the acceleration, and this term grows accordingly. Here $\nu_j=1/A$ and $w=0.001$, and the jerk limit is $J=100$. Compared with TOPP3, the COPP3-SOCP problem description has an extra list of objectives, and it takes the `Robot` itself rather than its constraints, because torque-type objectives need the dynamics model of the `Robot`; the linearization and iteration are written the same way as in step 3.

=== "Rust"

    The objectives are an array of `CoppObjective`.

    ```rust
    // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    let mut robot = build_robot(&path, &s, Some(100.0))?;
    let normalize = [1.0 / ACC_MAX; DIM];
    let objectives = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.001, &normalize)];
    let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
    let mut profile = {
        let problem = Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    for _ in 1..3 {
        profile = {
            let problem =
                Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                    .build_with_linearization()?;
            copp3_socp(&problem, &options)?
        };
    }
    let (t_final, _) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
    let increase = 100.0 * (t_final / t_final2 - 1.0);
    println!("jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3} s ({increase:+.1} %)");
    ```

=== "Python"

    ```python
    # Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    robot = build_robot(100.0)
    objectives = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.001, 1.0 / acc_max)]
    options = copp.solver.copp3_socp.Options(allow_almost_solved=True)
    a_lin, b_lin = a_ra, None
    for _ in range(3):
        problem = copp.solver.copp3_socp.Problem(
            robot,
            objectives,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile = copp.solver.copp3_socp.solve(problem, options)
        a_lin, b_lin = profile.a, profile.b
    t_final, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
    increase = 100.0 * (t_final / t_final2 - 1.0)
    print(f"jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3f} s ({increase:+.1f} %)")
    ```

=== "Matlab"

    The objectives go in a cell array.

    ```matlab
    % Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    robot = build_robot(path, s, vel_max, acc_max, 100);
    objectives = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.001, 1 ./ acc_max)};
    a_lin = a_ra;
    b_lin = [];
    for i = 1:3
        problem = copp.solver.copp3_socp.Problem(robot, objectives, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile = copp.solver.copp3_socp.solve(problem);
        a_lin = profile.a;
        b_lin = profile.b;
    end
    t_final = copp.interpolation.s_to_t_topp3(s, profile);
    fprintf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", ...
        t_final, 100 * (t_final / t_final2 - 1));
    ```

=== "C++"

    ```cpp
    // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    copp::Robot robot = build_robot(path, s, 100.0);
    const std::vector<double> normalize(dim, 1.0 / acc_max);
    const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                     copp::objective::TotalVariationTorque(0.001, normalize)};
    copp::clarabel::Options options;
    options.allow_almost_solved = true;
    const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
    std::vector<double> a_lin = a_ra, b_lin;
    copp::Profile3rd profile;
    for (int i = 0; i < 3; ++i)
    {
        copp::solver::copp3_socp::Problem problem{robot, objectives, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile = copp::solver::copp3_socp::solve(problem, options);
        a_lin = profile.a;
        b_lin = profile.b;
    }
    const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
    std::printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                100.0 * (t_final / t_final2 - 1.0));
    ```

=== "C"

    The objectives are an array of `struct CoppObjective`; fields that are not needed are filled with empty slices.

    ```c
    /* Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq) */
    CHECK(build_robot(path, s, 100.0, &robot));
    double normalize[DIM];
    for (size_t j = 0; j < DIM; ++j)
    {
        normalize[j] = 1.0 / ACC_MAX;
    }
    const struct CoppSliceF64 empty = {NULL, 0};
    const struct CoppObjective objectives[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.001, empty, empty, (struct CoppSliceF64){normalize, DIM}},
    };
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.allow_almost_solved = true;
    struct Copp3Problem problem3 = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len},
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
        objectives,
        2,
    };
    for (size_t i = 0; i < 3; ++i)
    {
        CHECK(copp3_socp(problem3, options, &next));
        copp_profile_3rd_free(profile);
        profile = next;
        next = (struct CoppProfile3rd){0};
        problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
        problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
    }
    double t_final = 0.0;
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                          profile.num_stationary_start,
                          profile.num_stationary_end,
                          0.0,
                          &t_final,
                          &t_s3));
    printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
           100.0 * (t_final / t_final2 - 1.0));
    ```

The motion takes 6.212 s, only 0.02% longer than the 6.211 s of TOPP3-SOCP in step 4.

## Results { #results }

To draw complete curves, the figure below uses the same program to sweep the jerk limit from 3 rad/s³ to 1000 rad/s³, linearizing 8 times at each setting and taking the 8th result as the converged value (the terminal times of the last two differ by less than $10^{-6}$ s).

<figure markdown="span">
  ![Left: extra time vs. second order as a function of the jerk limit; right: extra time vs. the converged value after 1, 2 and 3 linearizations](../assets/images/examples/second-vs-third/tradeoff.svg)
</figure>

- **When $A/J$ is at most 0.1 s, third order takes only about 3% longer than second order.** Each time the acceleration changes from one value to another, the third-order trajectory spends extra time on the order of $A/J$ ramping; when $A/J$ is much shorter than the whole motion, the cost is small.
- **When $A/J$ approaches 1 s, the cost rises sharply**: 63% extra time at $J=10$ and 144% at $J=3$. The acceleration then has to start falling before it reaches its limit: at $J=10$, no joint's acceleration exceeds 5.2 rad/s², and the acceleration limit is no longer active.
- **The tighter the jerk constraints, the more conservative the first linearization.** At $J=1000$, the first result is only 0.2% above the converged value; at $J=10$, it is 17% above. The first linearization uses the $a(s)$ of TOPP2-RA as the reference profile; the tighter the constraints, the farther the third-order solution lies from the second-order one, and the more conservative it is to linearize at the second-order solution.
- **The second linearization recovers most of the gap**: over the whole sweep, the second result is within 3% of the converged value and the third within 0.6%. With loose constraints ($J\ge 300$), 2 iterations are enough, with a gap below 0.12%; with very tight constraints, one or two extra iterations are well worth it.

The figure below shows the acceleration and jerk of joint 4 over the first 2.5 s, obtained by differencing the sequence interpolated at 1 ms. In the second-order trajectory, this is the joint whose acceleration stays at its limit the longest.

<figure markdown="span">
  ![Acceleration and jerk of joint 4: second-order TOPP2-RA, third-order J=100 and J=10](../assets/images/examples/second-vs-third/acceleration.svg)
</figure>

- The acceleration of the second-order trajectory jumps directly between $\pm 10\ \text{rad/s}^2$. The third-order trajectory with $J=100$ ramps at a slope of 100 rad/s³, reaching the limit in about 0.1 s, and otherwise closely follows the second-order trajectory. The third-order trajectory with $J=10$ is much slower overall, and its acceleration never reaches the limit.
- The jerk of both third-order trajectories stays within the limit. At $J=100$, the jerk switches rapidly back and forth between positive and negative values over some intervals (for example 0.3 to 0.45 s).

The figure below shows the effect of step 5: the jerk of joint 4 over the whole trajectory, again with $J=100$.

<figure markdown="span">
  ![Jerk of joint 4: TOPP3-SOCP and COPP3-SOCP with TotalVariationTorque added](../assets/images/examples/second-vs-third/smoothing.svg)
</figure>

- **With TotalVariationTorque added, the jerk no longer switches back and forth**; it moves between the upper limit, the lower limit and 0 in whole stretches. Counting jerk values above 20% of the limit in the sequences interpolated at 1 ms for all 7 joints, the number of sign switches drops from 710 to 100.
- **The cost is small**: the motion takes only 0.02% longer. A larger weight gives a smoother trajectory but a longer motion time: in this example, a weight of 0.01 makes the motion 1.3% longer, and 0.03 makes it 7% longer. Use the smallest weight that removes the back-and-forth switching.

## How to choose { #choose }

**Second or third order.** One TOPP2-RA solve takes less than 1 ms, which suits online planning, or solving many times for screening as in [Six-Axis Joint Path](six-axis.md#step-5). But the acceleration of a second-order trajectory jumps; only filtering in the drives or the controller can smooth it, and it easily excites vibration. When you need continuous acceleration and limited shock, use third order. Third order has two costs:

- longer motion time: in this example, within about 3% when $A/J$ is at most 0.1 s;
- computation time: in this example, each TOPP3-SOCP solve takes about 0.3 to 0.4 s (Python, ordinary desktop PC), multiplied by the number of iterations.

**How many linearizations.** Usually 2 are enough; when the jerk limit is very tight ($A/J$ comparable to the duration of the individual parts of the motion), the first result is clearly conservative, and 3 iterations are worthwhile.

**TOPP3-SOCP or TOPP3-LP.** In this example, both give exactly the same terminal times. The tighter the jerk constraints, the faster TOPP3-LP is in comparison: at $J=10$, its computation time is about 60% of TOPP3-SOCP's, and at $J=1000$ about 90%. However, TOPP3-LP maximizes $\int a\,\mathrm{d}s$ rather than minimizing the motion time directly, so on other paths it may be slightly worse than TOPP3-SOCP; see [Open Source vs. PRO](../reference/oss-vs-pro.md#algorithm-selection). If you plan to use TOPP3-LP, first compare it with TOPP3-SOCP on a few representative paths.

**COPP3-SOCP.** With only the time objective, COPP3-SOCP solves the same problem as TOPP3-SOCP: in this example at $J=100$, both give 6.347 s, 6.230 s and 6.211 s for the 3 linearizations. Its purpose is to add other objectives on top of time, such as the very small TotalVariationTorque term in step 5 that suppresses the back-and-forth switching of jerk; for thermal energy and other torque-type objectives, see [Torque Constraints and the Thermal Objective](torque-thermal.md).

## Parameters you can adjust { #parameters }

| Parameter                              | Value in this example | Notes                                                                                                   |
| -------------------------------------- | --------------------- | ------------------------------------------------------------------------------------------------------- |
| Jerk limit                             | 1000, 100, 10 rad/s³  | The list in step 4; the limit can also differ per joint, see [Set Constraints](../guide/constraints.md) |
| Number of linearizations               | 3                     | The last argument of `solve_topp3` in step 4                                                            |
| Solver                                 | TOPP3-SOCP, TOPP3-LP  | `solvers` in step 4                                                                                     |
| Weight $w$ of the total variation term | 0.001                 | Step 5; a larger weight gives a smoother trajectory but a longer motion time                            |
| Number of stations $N+1$               | 1001                  | More stations give finer results but take longer to compute                                             |

## Full code { #full-code }

??? example "Full code"

    === "Rust"

        `Cargo.toml` needs:

        ```toml
        [dependencies]
        copp = "0.2.3"
        nalgebra = "0.35"
        ```

        ```rust
        use copp::diag::CoppError;
        use copp::path::{Path, SplineConfig};
        use copp::robot::Robot;
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, topp2_ra};
        use copp::solver::topp3_socp::{
            ClarabelOptions, ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3Problem,
            Topp3ProblemBuilder, Topp3Profile, s_to_t_topp3,
        };
        use copp::solver::copp3_socp::{Copp3ProblemBuilder, CoppObjective, copp3_socp};
        use copp::solver::{topp3_lp::topp3_lp, topp3_socp::topp3_socp};
        use nalgebra::DMatrix;
        use std::time::Instant;

        const DIM: usize = 7;
        const NUM_WAYPOINTS: usize = 10;
        const N: usize = 1001;
        const VEL_MAX: f64 = 2.0; // rad/s
        const ACC_MAX: f64 = 10.0; // rad/s^2

        // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        fn build_robot(path: &Path, s: &[f64], jerk: Option<f64>) -> Result<Robot<usize>, CoppError> {
            let mut robot = Robot::with_capacity(DIM, N);
            robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
            robot
                .with_axial_velocity((&[VEL_MAX; DIM][..], N), (&[-VEL_MAX; DIM][..], N), 0)?
                .with_axial_acceleration((&[ACC_MAX; DIM][..], N), (&[-ACC_MAX; DIM][..], N), 0)?;
            if let Some(jerk) = jerk {
                robot.with_axial_jerk((&[jerk; DIM][..], N), (&[-jerk; DIM][..], N), 0)?;
            }
            Ok(robot)
        }

        // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        type Topp3Solver = fn(&Topp3Problem, &ClarabelOptions) -> Result<Topp3Profile, CoppError>;

        fn solve_topp3(
            robot: &mut Robot<usize>,
            s: &[f64],
            a_ra: &[f64],
            solver: Topp3Solver,
            num_iterations: usize,
        ) -> Result<Vec<f64>, CoppError> {
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut t_finals = Vec::with_capacity(num_iterations);
            let mut previous: Option<Topp3Profile> = None;
            for _ in 0..num_iterations {
                let profile = {
                    // Direct linearization on the first solve, adaptive from the second
                    let (a_lin, mode) = match &previous {
                        None => (a_ra, LinearizationModeTopp3::Direct),
                        Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                    };
                    let problem = Topp3ProblemBuilder::new(robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                        .with_linearization_mode(mode)
                        .build_with_linearization()?;
                    solver(&problem, &options)?
                };
                t_finals.push(s_to_t_topp3(s, profile.as_parts(), 0.0)?.0);
                previous = Some(profile);
            }
            Ok(t_finals)
        }

        fn main() -> Result<(), CoppError> {
            // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
            let waypoints = DMatrix::from_fn(DIM, NUM_WAYPOINTS, |j, k| {
                let (j, k) = (j as f64, k as f64); // joint index, waypoint index
                0.5 * (1.9 * k + 2.7 * j + 0.37 * k * j).sin()
            }); // one waypoint per column
            let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;

            let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
            let robot2 = build_robot(&path, &s, None)?;
            let problem2 = Topp2ProblemBuilder::new(&robot2, (0, N - 1), (0.0, 0.0)).build()?;
            let a_ra = topp2_ra(&problem2, &ReachSet2OptionsBuilder::new().build()?)?;
            let (t_final2, _) = s_to_t_topp2(&s, &a_ra, 0.0)?;
            println!("TOPP2-RA: t_f = {t_final2:.3} s");

            // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
            let solvers: [(&str, Topp3Solver); 2] = [("TOPP3-SOCP", topp3_socp), ("TOPP3-LP", topp3_lp)];
            for jerk in [1000.0, 100.0, 10.0] {
                let mut robot = build_robot(&path, &s, Some(jerk))?;
                for (name, solver) in solvers {
                    let start = Instant::now();
                    let t_finals = solve_topp3(&mut robot, &s, &a_ra, solver, 3)?;
                    let elapsed_ms = 1e3 * start.elapsed().as_secs_f64();
                    let increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    let t_text: Vec<String> = t_finals.iter().map(|t| format!("{t:.3}")).collect();
                    println!(
                        "jerk_max = {jerk:4.0}: {name:<10} t_f = {} s ({increase:+.1} %), {elapsed_ms:.0} ms",
                        t_text.join(" / ")
                    );
                }
            }

            // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
            let mut robot = build_robot(&path, &s, Some(100.0))?;
            let normalize = [1.0 / ACC_MAX; DIM];
            let objectives = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.001, &normalize)];
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut profile = {
                let problem = Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
                    .build_with_linearization()?;
                copp3_socp(&problem, &options)?
            };
            for _ in 1..3 {
                profile = {
                    let problem =
                        Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                            .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                            .build_with_linearization()?;
                    copp3_socp(&problem, &options)?
                };
            }
            let (t_final, _) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
            let increase = 100.0 * (t_final / t_final2 - 1.0);
            println!("jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3} s ({increase:+.1} %)");
            Ok(())
        }
        ```

    === "Python"

        ```python
        import time

        import numpy as np
        import copp_py as copp

        # Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
        dim, num_waypoints = 7, 10
        k = np.arange(num_waypoints)[:, None]  # waypoint index
        j = np.arange(dim)[None, :]  # joint index
        waypoints = 0.5 * np.sin(1.9 * k + 2.7 * j + 0.37 * k * j)  # one waypoint per row
        path = copp.Path.from_waypoints_interpolating(waypoints)

        n = 1001
        s = np.linspace(0.0, 1.0, n)
        vel_max = np.full(dim, 2.0)  # rad/s
        acc_max = np.full(dim, 10.0)  # rad/s^2


        # Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        def build_robot(jerk=None):
            robot = copp.Robot(dim, capacity=n)
            robot.append_s(s)
            robot.set_q_from_path_3rd(path, 0, n)
            robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
            robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
            if jerk is not None:
                jerk_max = np.full(dim, jerk)
                robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
            return robot


        robot2 = build_robot()
        problem2 = copp.solver.topp2_ra.Problem(
            robot2.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
        )
        a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options())
        t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
        print(f"TOPP2-RA: t_f = {t_final2:.3f} s")


        # Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        def solve_topp3(robot, solver, num_iterations):
            options = solver.Options(allow_almost_solved=True)
            a_lin, b_lin, t_finals = a_ra, None, []
            for _ in range(num_iterations):
                problem = solver.Problem(
                    robot.constraints,
                    a_lin,
                    idx_s_start=0,
                    a_boundary=(0.0, 0.0),
                    b_boundary=(0.0, 0.0),
                    b_linearization=b_lin,  # None on the first solve, adaptive from the second
                )
                profile = solver.solve(problem, options)
                t_finals.append(copp.interpolation.s_to_t_topp3(s, profile, 0.0)[0])
                a_lin, b_lin = profile.a, profile.b
            return t_finals


        # Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
        solvers = [("TOPP3-SOCP", copp.solver.topp3_socp), ("TOPP3-LP", copp.solver.topp3_lp)]
        for jerk in [1000.0, 100.0, 10.0]:
            robot = build_robot(jerk)
            for name, solver in solvers:
                start = time.perf_counter()
                t_finals = solve_topp3(robot, solver, 3)
                elapsed_ms = 1e3 * (time.perf_counter() - start)
                increase = 100.0 * (t_finals[-1] / t_final2 - 1.0)
                print(
                    f"jerk_max = {jerk:4.0f}: {name:<10} t_f = "
                    + " / ".join(f"{t:.3f}" for t in t_finals)
                    + f" s ({increase:+.1f} %), {elapsed_ms:.0f} ms"
                )

        # Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
        robot = build_robot(100.0)
        objectives = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.001, 1.0 / acc_max)]
        options = copp.solver.copp3_socp.Options(allow_almost_solved=True)
        a_lin, b_lin = a_ra, None
        for _ in range(3):
            problem = copp.solver.copp3_socp.Problem(
                robot,
                objectives,
                a_lin,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=b_lin,
            )
            profile = copp.solver.copp3_socp.solve(problem, options)
            a_lin, b_lin = profile.a, profile.b
        t_final, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        increase = 100.0 * (t_final / t_final2 - 1.0)
        print(f"jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3f} s ({increase:+.1f} %)")
        ```

    === "Matlab"

        ```matlab
        % Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
        dim = 7;
        num_waypoints = 10;
        [j, k] = ndgrid(0:dim-1, 0:num_waypoints-1);   % joint index, waypoint index
        waypoints = 0.5 * sin(1.9 * k + 2.7 * j + 0.37 * k .* j);   % one waypoint per column
        path = copp.Path.from_waypoints_interpolating(waypoints);

        n = 1001;
        s = linspace(0, 1, n).';
        vel_max = 2.0 * ones(dim, 1);    % rad/s
        acc_max = 10.0 * ones(dim, 1);   % rad/s^2
        robot2 = build_robot(path, s, vel_max, acc_max, []);
        problem2 = copp.solver.topp2_ra.Problem(robot2, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options());
        t_final2 = copp.interpolation.s_to_t_topp2(s, a_ra);
        fprintf("TOPP2-RA: t_f = %.3f s\n", t_final2);

        % Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
        solvers = {"TOPP3-SOCP", @copp.solver.topp3_socp.solve; "TOPP3-LP", @copp.solver.topp3_lp.solve};
        for jerk = [1000, 100, 10]
            robot = build_robot(path, s, vel_max, acc_max, jerk);
            for m = 1:size(solvers, 1)
                tic;
                t_finals = solve_topp3(robot, s, a_ra, solvers{m, 2}, 3);
                elapsed_ms = 1e3 * toc;
                increase = 100 * (t_finals(end) / t_final2 - 1);
                fprintf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", ...
                    jerk, solvers{m, 1}, t_finals, increase, elapsed_ms);
            end
        end

        % Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
        robot = build_robot(path, s, vel_max, acc_max, 100);
        objectives = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.001, 1 ./ acc_max)};
        a_lin = a_ra;
        b_lin = [];
        for i = 1:3
            problem = copp.solver.copp3_socp.Problem(robot, objectives, a_lin, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
            profile = copp.solver.copp3_socp.solve(problem);
            a_lin = profile.a;
            b_lin = profile.b;
        end
        t_final = copp.interpolation.s_to_t_topp3(s, profile);
        fprintf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", ...
            t_final, 100 * (t_final / t_final2 - 1));

        % Step 2: velocity and acceleration limits; jerk limits only when jerk is not empty
        function robot = build_robot(path, s, vel, acc, jerk)
            robot = copp.Robot(numel(vel), Capacity=numel(s));
            robot.append_s(s);
            robot.set_q_from_path_3rd(path);
            robot.add_velocity_limits(vel, -vel);
            robot.add_acceleration_limits(acc, -acc);
            if ~isempty(jerk)
                jerk_max = jerk * ones(numel(vel), 1);
                robot.add_jerk_limits(jerk_max, -jerk_max);
            end
        end

        % Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        function t_finals = solve_topp3(robot, s, a_ra, solve, num_iterations)
            a_lin = a_ra;
            b_lin = [];   % empty: direct linearization on the first solve
            t_finals = zeros(1, num_iterations);
            for i = 1:num_iterations
                problem = copp.solver.topp3.Problem(robot, a_lin, ...
                    idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
                profile = solve(problem);   % default options; allow_almost_solved is true
                t_finals(i) = copp.interpolation.s_to_t_topp3(s, profile);
                a_lin = profile.a;
                b_lin = profile.b;   % adaptive linearization from the second solve
            end
        end
        ```

    === "C++"

        ```cpp
        #include <chrono>
        #include <cmath>
        #include <cstdio>
        #include <optional>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr std::size_t dim = 7;
        constexpr std::size_t num_waypoints = 10;
        constexpr std::size_t n = 1001;
        constexpr double vel_max = 2.0;  // rad/s
        constexpr double acc_max = 10.0; // rad/s^2

        // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s, std::optional<double> jerk)
        {
            copp::Robot robot(dim, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            robot.add_velocity_limits(std::vector<double>(dim, vel_max), std::vector<double>(dim, -vel_max), 0, n)
                .add_acceleration_limits(std::vector<double>(dim, acc_max), std::vector<double>(dim, -acc_max), 0, n);
            if (jerk)
            {
                robot.add_jerk_limits(std::vector<double>(dim, *jerk), std::vector<double>(dim, -*jerk), 0, n);
            }
            return robot;
        }

        // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        using Topp3Solver = copp::Profile3rd (*)(const copp::solver::topp3::Problem &, const copp::clarabel::Options &);

        std::vector<double> solve_topp3(copp::Robot &robot, const std::vector<double> &s,
                                        const std::vector<double> &a_ra, Topp3Solver solver, int num_iterations)
        {
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            std::vector<double> a_lin = a_ra, b_lin; // empty b_lin: direct linearization on the first solve
            std::vector<double> t_finals;
            for (int i = 0; i < num_iterations; ++i)
            {
                copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
                auto profile = solver(problem, options);
                t_finals.push_back(copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final);
                a_lin = profile.a;
                b_lin = profile.b; // adaptive linearization from the second solve
            }
            return t_finals;
        }

        int main()
        {
            // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
            std::vector<double> waypoints(dim * num_waypoints); // column-major, one waypoint per column
            for (std::size_t k = 0; k < num_waypoints; ++k)     // waypoint index
            {
                for (std::size_t j = 0; j < dim; ++j) // joint index
                {
                    const double kd = static_cast<double>(k), jd = static_cast<double>(j);
                    waypoints[j + k * dim] = 0.5 * std::sin(1.9 * kd + 2.7 * jd + 0.37 * kd * jd);
                }
            }
            auto path = copp::Path::from_waypoints_interpolating(
                copp::MatrixView::column_major(waypoints.data(), dim, num_waypoints));

            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            copp::Robot robot2 = build_robot(path, s, std::nullopt);
            copp::solver::topp2_ra::Problem problem2{robot2.constraints(), copp::IndexInterval{0, n - 1},
                                                     copp::Boundary2{0.0, 0.0}};
            auto a_ra = copp::solver::topp2_ra::solve(problem2);
            const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0).t_final;
            std::printf("TOPP2-RA: t_f = %.3f s\n", t_final2);

            // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
            const struct
            {
                const char *name;
                Topp3Solver solve;
            } solvers[] = {{"TOPP3-SOCP", copp::solver::topp3_socp::solve}, {"TOPP3-LP", copp::solver::topp3_lp::solve}};
            for (double jerk : {1000.0, 100.0, 10.0})
            {
                copp::Robot robot = build_robot(path, s, jerk);
                for (const auto &solver : solvers)
                {
                    const auto start = std::chrono::steady_clock::now();
                    auto t_finals = solve_topp3(robot, s, a_ra, solver.solve, 3);
                    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
                    const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    std::printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerk,
                                solver.name, t_finals[0], t_finals[1], t_finals[2], increase, elapsed.count());
                }
            }

            // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
            copp::Robot robot = build_robot(path, s, 100.0);
            const std::vector<double> normalize(dim, 1.0 / acc_max);
            const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                             copp::objective::TotalVariationTorque(0.001, normalize)};
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            std::vector<double> a_lin = a_ra, b_lin;
            copp::Profile3rd profile;
            for (int i = 0; i < 3; ++i)
            {
                copp::solver::copp3_socp::Problem problem{robot, objectives, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
                profile = copp::solver::copp3_socp::solve(problem, options);
                a_lin = profile.a;
                b_lin = profile.b;
            }
            const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
            std::printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                        100.0 * (t_final / t_final2 - 1.0));
            return 0;
        }
        ```

    === "C"

        ```c
        #include <math.h>
        #include <stdbool.h>
        #include <stdio.h>
        #include <time.h>

        #include "copp/copp.h"

        #define CHECK(call)                                                            \
            do                                                                         \
            {                                                                          \
                enum CoppStatus status_ = (call);                                      \
                if (status_ != COPP_STATUS_OK)                                         \
                {                                                                      \
                    fprintf(stderr, "%s failed: %s\n", #call,                          \
                            copp_status_message(status_));                             \
                    goto cleanup;                                                      \
                }                                                                      \
            } while (0)

        enum
        {
            DIM = 7,
            NUM_WAYPOINTS = 10,
            NUM_S = 1001
        };

        static const double VEL_MAX = 2.0;  /* rad/s */
        static const double ACC_MAX = 10.0; /* rad/s^2 */

        static double wall_ms(void)
        {
            struct timespec ts;
            timespec_get(&ts, TIME_UTC);
            return 1e3 * (double)ts.tv_sec + 1e-6 * (double)ts.tv_nsec;
        }

        /* Step 2: velocity and acceleration limits; jerk limits only when jerk > 0 */
        static void fill_limits(double value, double upper[DIM], double lower[DIM])
        {
            for (size_t j = 0; j < DIM; ++j)
            {
                upper[j] = value;
                lower[j] = -value;
            }
        }

        static enum CoppStatus build_robot(const struct CoppPath *path, const double *s, double jerk,
                                           struct CoppRobot **out)
        {
            double upper[DIM], lower[DIM];
            struct CoppRobot *robot = NULL;
            enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
            if (status == COPP_STATUS_OK)
                status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
            if (status == COPP_STATUS_OK)
                status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
            fill_limits(VEL_MAX, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_velocity_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            fill_limits(ACC_MAX, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_acceleration_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            if (jerk > 0.0)
            {
                fill_limits(jerk, upper, lower);
                if (status == COPP_STATUS_OK)
                    status = copp_add_axial_jerk_limits(
                        robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            }
            if (status != COPP_STATUS_OK)
            {
                copp_robot_free(robot);
                return status;
            }
            *out = robot;
            return COPP_STATUS_OK;
        }

        /* Step 3: linearize num_iterations times with the given solver, write t_f after each solve */
        typedef enum CoppStatus (*Topp3Solver)(struct Topp3Problem, struct CoppClarabelOptions,
                                               struct CoppProfile3rd *);

        static enum CoppStatus solve_topp3(struct CoppRobot *robot, const double *s, struct CoppVecF64 a_ra,
                                           Topp3Solver solver, size_t num_iterations, double *t_finals)
        {
            struct CoppClarabelOptions options;
            struct CoppProfile3rd profile = {0}, next = {0};
            struct CoppVecF64 t_s = {0};
            enum CoppStatus status = copp_clarabel_default_options(&options);
            options.allow_almost_solved = true;
            struct Topp3Problem problem = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
            };
            for (size_t i = 0; i < num_iterations && status == COPP_STATUS_OK; ++i)
            {
                status = solver(problem, options, &next);
                if (status != COPP_STATUS_OK)
                    break;
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
                copp_vec_f64_free(t_s);
                t_s = (struct CoppVecF64){0};
                status = copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                         (struct CoppSliceF64){profile.a.data, profile.a.len},
                                         (struct CoppSliceF64){profile.b.data, profile.b.len},
                                         profile.num_stationary_start,
                                         profile.num_stationary_end,
                                         0.0,
                                         &t_finals[i],
                                         &t_s);
                /* adaptive linearization from the second solve */
                problem.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            }
            copp_vec_f64_free(t_s);
            copp_profile_3rd_free(profile);
            return status;
        }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot2 = NULL, *robot = NULL;
            struct CoppVecF64 a_ra = {0}, t_s2 = {0}, t_s3 = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            double s[NUM_S];

            /* Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path */
            double waypoints[DIM * NUM_WAYPOINTS]; /* column-major, one waypoint per column */
            for (size_t k = 0; k < NUM_WAYPOINTS; ++k) /* waypoint index */
            {
                for (size_t j = 0; j < DIM; ++j) /* joint index */
                {
                    waypoints[j + k * DIM] = 0.5 * sin(1.9 * (double)k + 2.7 * (double)j + 0.37 * (double)(k * j));
                }
            }
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));

            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            CHECK(build_robot(path, s, 0.0, &robot2));
            struct Topp2RaOptions options2;
            CHECK(topp2_ra_default_options(&options2));
            struct Topp2Problem problem2 = {robot2, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(problem2, options2, &a_ra));
            double t_final2 = 0.0;
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  0.0,
                                  &t_final2,
                                  &t_s2));
            printf("TOPP2-RA: t_f = %.3f s\n", t_final2);

            /* Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each */
            const char *names[2] = {"TOPP3-SOCP", "TOPP3-LP"};
            const Topp3Solver solvers[2] = {topp3_socp, topp3_lp};
            const double jerks[3] = {1000.0, 100.0, 10.0};
            for (size_t i = 0; i < 3; ++i)
            {
                CHECK(build_robot(path, s, jerks[i], &robot));
                for (size_t m = 0; m < 2; ++m)
                {
                    double t_finals[3];
                    const double start = wall_ms();
                    CHECK(solve_topp3(robot, s, a_ra, solvers[m], 3, t_finals));
                    const double elapsed_ms = wall_ms() - start;
                    const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerks[i],
                           names[m], t_finals[0], t_finals[1], t_finals[2], increase, elapsed_ms);
                }
                copp_robot_free(robot);
                robot = NULL;
            }

            /* Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq) */
            CHECK(build_robot(path, s, 100.0, &robot));
            double normalize[DIM];
            for (size_t j = 0; j < DIM; ++j)
            {
                normalize[j] = 1.0 / ACC_MAX;
            }
            const struct CoppSliceF64 empty = {NULL, 0};
            const struct CoppObjective objectives[2] = {
                {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
                {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.001, empty, empty, (struct CoppSliceF64){normalize, DIM}},
            };
            struct CoppClarabelOptions options;
            CHECK(copp_clarabel_default_options(&options));
            options.allow_almost_solved = true;
            struct Copp3Problem problem3 = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor */
                objectives,
                2,
            };
            for (size_t i = 0; i < 3; ++i)
            {
                CHECK(copp3_socp(problem3, options, &next));
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
                problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            }
            double t_final = 0.0;
            CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  0.0,
                                  &t_final,
                                  &t_s3));
            printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                   100.0 * (t_final / t_final2 - 1.0));
            rc = 0;

        cleanup:
            copp_vec_f64_free(t_s3);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_vec_f64_free(t_s2);
            copp_vec_f64_free(a_ra);
            copp_robot_free(robot);
            copp_robot_free(robot2);
            copp_path_free(path);
            return rc;
        }
        ```

The output is shown below. Measured in all five languages, the terminal times are identical; computation times vary with the machine and the language, and the ones shown are from Python on an ordinary desktop PC.

```text
TOPP2-RA: t_f = 6.049 s
jerk_max = 1000: TOPP3-SOCP t_f = 6.082 / 6.071 / 6.069 s (+0.3 %), 1076 ms
jerk_max = 1000: TOPP3-LP   t_f = 6.082 / 6.071 / 6.069 s (+0.3 %), 962 ms
jerk_max =  100: TOPP3-SOCP t_f = 6.347 / 6.230 / 6.211 s (+2.7 %), 1044 ms
jerk_max =  100: TOPP3-LP   t_f = 6.347 / 6.230 / 6.211 s (+2.7 %), 834 ms
jerk_max =   10: TOPP3-SOCP t_f = 11.526 / 9.971 / 9.851 s (+62.9 %), 901 ms
jerk_max =   10: TOPP3-LP   t_f = 11.526 / 9.971 / 9.851 s (+62.9 %), 559 ms
jerk_max =  100: COPP3-SOCP + total variation t_f = 6.212 s (+2.7 %)
```

## Related pages { #related }

- [Quickstart: third-order trajectory](../get-started/quickstart.md#third-order): how linearization works and how to write the iteration.
- [Third-Order Workflow](../guide/third-order.md): the complete steps for a third-order problem.
- [Choose a Solver](../guide/choose-solver.md): trade-offs between the open-source solvers.
- [Open Source vs. PRO](../reference/oss-vs-pro.md#benchmark): benchmark on 100 random 7-axis paths.
